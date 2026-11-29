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
    for blend,kp,weight in [(0.,2.,0.)]+list(itertools.product((.015,.05,.12),(2.,5.,9.),(.5,1.))):
        c=source
        helper=f"""
static float identified_voltage(unsigned side,float target,float measured,float accel){{
    const float gain[2][2]={{{{.137f,.119f}},{{.110f,.153f}}}};
    const float tau[2][2]={{{{.090f,.070f}},{{.100f,.170f}}}};
    const float running[2][2]={{{{.580f,.574f}},{{.602f,.613f}}}};
    const float start[2][2]={{{{.888f,.777f}},{{.888f,.999f}}}};
    unsigned dir=target<0;
    unsigned motion=fabsf(measured)>.02f ? (measured<0) : dir;
    float k=(DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A)/DEMO_CONFIG.radius_m;
    float nominal=k*target+DEMO_CONFIG.ke_V_s_rad*.08f*accel/DEMO_CONFIG.radius_m;
    float moving=fminf(1.f,fabsf(measured)/.025f);
    float friction=running[side][motion]*moving+start[side][dir]*(1.f-moving);
    float direction=target/({max(blend,.001)}f+fabsf(target));
    float inverse=(target+tau[side][motion]*accel)/gain[side][motion]+friction*direction;
    return nominal+{weight}f*(inverse-nominal);
}}
"""
        if weight:
            c=c.replace('static RoverStatus emulation_output(',helper+'static RoverStatus emulation_output(',1)
            old='(DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A)*target/DEMO_CONFIG.radius_m+acceleration_ff+2.0f*motor_ev+integral'
            assert old in c
            c=c.replace(old,f'identified_voltage(j,target,s->odometry.velocity[j],s->target_dynamics.acceleration+correction_accel)+{kp}f*motor_ev+integral')
            old='(DEMO_CONFIG.ke_V_s_rad+DEMO_CONFIG.resistance_ohm*DEMO_CONFIG.viscous_Nm_s_rad/DEMO_CONFIG.kt_Nm_A)*target/DEMO_CONFIG.radius_m\n                   +DEMO_CONFIG.ke_V_s_rad*.08f*(s->target_dynamics.acceleration+correction_accel)/DEMO_CONFIG.radius_m\n                   +2.0f*(target-(.5f*s->enc.velocity_m_s+.5f*physical_v))+integral'
            assert old in c
            c=c.replace(old,f'identified_voltage(0,target,physical_v,s->target_dynamics.acceleration+correction_accel)+{kp}f*(target-(.5f*s->enc.velocity_m_s+.5f*physical_v))+integral')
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
            (ROOT/'build'/'identified_sweep_parse_error.txt').write_text(run.stdout)
            raise RuntimeError(f'Expected 28 cases, parsed {len(m)} motor and {len(s)} settling rows; see build/identified_sweep_parse_error.txt')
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
        row=dict(blend_m_s=blend,velocity_kp=kp,model_weight=weight,ideal_settled=ideal,settled=settled,balanced=balanced,peak_A=peak,score=score)
        rows.append(row);print(row,flush=True)
rows.sort(key=lambda r:(r['peak_A']>1.375,r['ideal_settled']<10,-r['settled'],-r['balanced'],r['score']))
out=ROOT/'build'/'identified_sweep.csv';out.parent.mkdir(exist_ok=True)
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print('Best candidates:',*rows[:5],sep='\n');print(out)
