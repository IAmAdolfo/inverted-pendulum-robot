"""Host-only gain sweep. Compiles temporary copies; never edits firmware or flashes."""
from pathlib import Path
import subprocess, tempfile, itertools, re, csv, math
ROOT=Path(__file__).resolve().parents[1]
FW=ROOT/'firmware'; CONTROL=ROOT.parent/'shared'
SETUP=Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
source=(FW/'demo_core.c').read_text()
test=(ROOT/'tests'/'test_feedback.c').read_text()
# Run only the independent motor surrogate, without early assertion on settling.
test=test.replace('if(angle>=-1 && angle<=1)assert(settled);','')
test=test.replace('int main(void) {','int full_regression_main(void) {',1)
test+='\nint main(void){motor_surrogate();return 0;}\n'
assert 'int full_regression_main(void)' in test
pattern=r'Five-second settling: (PASS|FAIL) lean_deg=([\d.]+) rate_deg_s=([\d.]+) position_m=([\d.]+) speed_m_s=([\d.]+)'
motor=r'Motor surrogate battery=([\d.]+) angle=(-?\d+) elapsed_ms=(\d+) mode=(\d+) fault=(\d+) observed_deg=[-\d.]+ target_deg=[-\d.]+ peak_A=([\d.]+)'
rows=[]
with tempfile.TemporaryDirectory(prefix='rover_sweep_') as tmp:
    d=Path(tmp); (d/'test_feedback.c').write_text(test)
    shared=['rover_control','rover_encoder','rover_odometry','rover_motor','rover_trajectory','rover_time_warp','rover_yaw','rover_dynamics']
    for p,v,pitch,rate,kp in itertools.product((.25,.5,.728),(1.4,1.869,2.3),(27.41,),(7.0,8.45),(1.5,2.0)):
        c=source
        for old,new in [('27.41f*pitch_error',f'{pitch}f*pitch_error'),('8.45f*rate_error',f'{rate}f*rate_error'),('.5f*position_error',f'{p}f*position_error'),('1.869f*velocity_error',f'{v}f*velocity_error'),('2.0f*motor_ev',f'{kp}f*motor_ev'),('2.0f*(target-s->enc.velocity_m_s)',f'{kp}f*(target-s->enc.velocity_m_s)')]:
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
        if len(m)!=14 or len(s)!=14: raise RuntimeError(run.stdout)
        settled=balanced=0; score=0.; peak=0.
        for (battery,angle,elapsed,mode,fault,current),(status,lean,omega,pos,speed) in zip(m,s):
            peak=max(peak,float(current))
            ok=int(elapsed)>=30000 and mode=='7' and fault=='0'
            balanced+=ok and float(lean)<.5
            settled+=ok and status=='PASS' and float(current)<=1.375
            score+=max(float(lean)/.5,float(omega)/2,float(pos)/.02,float(speed)/.03) if ok else 100+(30000-int(elapsed))/30000
        row=dict(position=p,velocity=v,pitch=pitch,rate=rate,motor_kp=kp,settled=settled,balanced=balanced,peak_A=peak,score=score)
        rows.append(row);print(row,flush=True)
rows.sort(key=lambda r:(r['peak_A']>1.375,-r['settled'],-r['balanced'],r['score']))
out=ROOT/'build'/'gain_sweep.csv';out.parent.mkdir(exist_ok=True)
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print('Best candidates:',*rows[:5],sep='\n');print(out)
