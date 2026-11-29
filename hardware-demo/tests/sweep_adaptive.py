"""Host-only gain sweep. Compiles temporary copies; never edits firmware or flashes."""
from pathlib import Path
import subprocess, tempfile, itertools, re, csv, math
ROOT=Path(__file__).resolve().parents[1]
FW=ROOT/'firmware'; CONTROL=ROOT.parent/'shared'
SETUP=Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
source=(FW/'demo_core.c').read_text()
test=(ROOT/'tests'/'test_feedback.c').read_text()
# Run only the independent motor surrogate, without early assertion on settling.
test=test.replace('if(!friction){if(abs(angle)<=5)assert(settled);','if(!friction){if(abs(angle)<=5){(void)settled;}')
test=test.replace('else if(!settled){assert(s.mode==5 && s.fault==25);}','else {(void)settled;}')
test=test.replace('int main(void) {','int full_regression_main(void) {',1)
test+='\nint main(void){motor_surrogate(false);motor_surrogate(true);return 0;}\n'
assert 'int full_regression_main(void)' in test
pattern=r'Five-second settling: (PASS|FAIL) lean_deg=([\d.]+) rate_deg_s=([\d.]+) position_m=([\d.]+) speed_m_s=([\d.]+)'
motor=r'Motor surrogate friction=([01]) battery=([\d.]+) angle=(-?\d+) elapsed_ms=(\d+) mode=(\d+) fault=(\d+) observed_deg=[-\d.]+ target_deg=[-\d.]+ peak_A=([\d.]+)'
rows=[]
with tempfile.TemporaryDirectory(prefix='rover_sweep_') as tmp:
    d=Path(tmp); (d/'test_feedback.c').write_text(test)
    shared=['rover_control','rover_encoder','rover_odometry','rover_motor','rover_trajectory','rover_time_warp','rover_yaw','rover_dynamics']
    for gain,rate,decay in itertools.product((0.,.45,.75),(4.,12.),(2.,8.)):
        if gain==0 and (rate!=4 or decay!=2): continue
        c=source
        # Reuse the existing bounded PI state as adaptive voltage assistance.
        # Its existing anti-windup rejects integration into output saturation.
        # Increase adaptation only when commanded motion is not being followed.
        helper=f"""
static float adaptive_integral(float old,float target,float measured,float dt){{
    float error=target-measured;
    float stationary=1.f-fminf(1.f,fabsf(measured)/.025f);
    float demand=fminf(1.f,fabsf(target)/.015f);
    float aligned=(target*error>0)?1.f:0.f;
    float limit=.5f+{gain}f*stationary;
    float growth=(.3f+{rate}f*stationary*demand*aligned)*error;
    float leak=.5f+{decay}f*(1.f-aligned*demand);
    return fmaxf(-limit,fminf(limit,old+dt*(growth-leak*old)));
}}
"""
        if gain!=0:
            c=c.replace('static RoverStatus emulation_output(',helper+'static RoverStatus emulation_output(',1)
            for old,new in [('fmaxf(-.5f,fminf(.5f,s->side_integral[j]+dt*(.3f*ev-.5f*s->side_integral[j])))','adaptive_integral(s->side_integral[j],target,s->odometry.velocity[j],dt)'),('fmaxf(-0.5f,fminf(0.5f,s->tracking_integral+dt*(.3f*speed_error-.5f*s->tracking_integral)))','adaptive_integral(s->tracking_integral,target,physical_v,dt)')]:
                assert old in c,old
                c=c.replace(old,new)
        (d/'demo_core.c').write_text(c)
        exe=d/'sweep.exe'
        args=' '.join(f'"{CONTROL / (n+".c")}"' for n in shared)
        script=d/'compile.cmd'
        script.write_text(f'@echo off\ncall "{SETUP}" >nul\nif errorlevel 1 exit /b 1\ncl /nologo /std:c11 /O2 /D_CRT_SECURE_NO_WARNINGS /DSTM32G431xx /DDEMO_MOTOR_ALLOWED=1 /DDEMO_SCOPE_TEST=0 /I"{FW}" /I"{CONTROL}" "{d/"demo_core.c"}" {args} "{d/"test_feedback.c"}" /Fe:"{exe}"\n')
        build=subprocess.run(['cmd','/d','/c',str(script)],cwd=d,capture_output=True,text=True)
        if build.returncode: raise RuntimeError(build.stdout+build.stderr)
        run=subprocess.run([str(exe)],cwd=d,capture_output=True,text=True,check=True)
        m=re.findall(motor,run.stdout); s=re.findall(pattern,run.stdout)
        if len(m)!=28 or len(s)!=28:
            (ROOT/'build').mkdir(exist_ok=True)
            (ROOT/'build'/'adaptive_sweep_parse_error.txt').write_text(run.stdout)
            raise RuntimeError(f'Expected 28 cases, parsed {len(m)} motor and {len(s)} settling rows; see build/friction_sweep_parse_error.txt')
        settled=balanced=ideal=0; score=0.; peak=0.
        for (friction,battery,angle,elapsed,mode,fault,current),(status,lean,omega,pos,speed) in zip(m,s):
            peak=max(peak,float(current))
            ok=int(elapsed)>=30000 and mode=='7' and fault=='0'
            if friction=='0':
                ideal+=ok and status=='PASS'
                continue
            balanced+=ok and float(lean)<.5
            settled+=ok and status=='PASS' and float(current)<=1.375
            score+=max(float(lean)/.5,float(omega)/2,float(pos)/.02,float(speed)/.03) if ok else 100+(30000-int(elapsed))/30000
        row=dict(extra_integral_limit_V=gain,adaptation_gain=rate,decay_rate=decay,ideal_settled=ideal,settled=settled,balanced=balanced,peak_A=peak,score=score)
        rows.append(row);print(row,flush=True)
rows.sort(key=lambda r:(r['peak_A']>1.375,r['ideal_settled']<10,-r['settled'],-r['balanced'],r['score']))
out=ROOT/'build'/'adaptive_sweep.csv';out.parent.mkdir(exist_ok=True)
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print('Best candidates:',*rows[:5],sep='\n');print(out)
