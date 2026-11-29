"""Host-only gain sweep. Compiles temporary copies; never edits firmware or flashes."""
from pathlib import Path
import subprocess, tempfile, itertools, re, csv, math
ROOT=Path(__file__).resolve().parents[1]
FW=ROOT/'firmware'; CONTROL=ROOT.parent/'shared'
SETUP=Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
source=(FW/'demo_core.c').read_text()
test=(ROOT/'tests'/'test_feedback.c').read_text()
# Isolate balance and independent course tests; preserve safety assertions.
header=(FW/'demo_core.h').read_text()
def replace(s,old,new):
    if old not in s: raise RuntimeError('Source mismatch: '+old)
    return s.replace(old,new)
test=replace(test,'if(!friction){if(abs(angle)<=5)assert(settled);','if(!friction){if(abs(angle)<=5){(void)settled;}')
test=replace(test,'else if(!settled){assert(s.mode==5 && s.fault==25);}','else {(void)settled;}')
test=replace(test,'if(!friction)assert(completed);','(void)completed;')
marker='    /* Independent motor plant course diagnostic'
course=test[test.index(marker):test.index('    puts("Shared yaw voltage allocation',test.index(marker))]
test=test[:test.index('int main(void) {')]+'''
int main(void){
    DemoCore s; DemoFrame t,c; RoverOdometry od;
    frozen_encoder_regression();
    motor_surrogate(false); motor_surrogate(true);
'''+course+'\nreturn 0;\n}\n'
helper=r"""
static float experimental_voltage(DemoCore *s,unsigned side,float target,float speed,float error,float nominal,float integral){
    const float start[2][2]={{.888f,.777f},{.888f,.999f}};
    const float running[2][2]={{.580f,.574f},{.602f,.613f}};
    const float gain[2][2]={{.137f,.119f},{.110f,.153f}};
    unsigned dir=target<0;
    if(fabsf(speed)>.003f){s->exp_moving[side]=1;s->exp_quiet[side]=0;}
    else if(fabsf(speed)<.001f){if(s->exp_quiet[side]<3)s->exp_quiet[side]++;if(s->exp_quiet[side]>=3)s->exp_moving[side]=0;}
    else s->exp_quiet[side]=0;
    if(fabsf(target)<.001f)return 0;
    float ff=target/gain[side][dir];
    float kp=2.f;
    if(!(target*speed<0 && fabsf(speed)>.001f)){
        ff+=copysignf(s->exp_moving[side]?running[side][dir]:start[side][dir],target);
        kp=EXP_KP;
    }
    float candidate=ff+kp*error+integral;
    float weight=EXP_WEIGHT;
    if(EXP_FADE>0.f)weight*=fmaxf(0.f,1.f-fabsf(speed)/EXP_FADE);
    return nominal+weight*(candidate-nominal);
}
"""
pattern=r'Five-second settling: (PASS|FAIL) lean_deg=([\d.]+) rate_deg_s=([\d.]+) position_m=([\d.]+) speed_m_s=([\d.]+)'
motor=r'Motor surrogate friction=([01]) battery=([\d.]+) angle=(-?\d+) elapsed_ms=(\d+) mode=(\d+) fault=(\d+) observed_deg=[-\d.]+ target_deg=[-\d.]+ peak_A=([\d.]+)'
course_pattern=r'Motor course acceptance: (PASS|FAIL) elapsed_ms=(\d+) stage=(\d+) fault=(\d+) measured_p=([-\d.]+) measured_heading=([-\d.]+) peak_A=([\d.]+)'
rows=[]
with tempfile.TemporaryDirectory(prefix='rover_hysteresis_') as tmp:
    d=Path(tmp); (d/'test_feedback.c').write_text(test)
    (d/'demo_core.h').write_text(replace(header,'    float side_origin[2],','    unsigned exp_moving[2], exp_quiet[2];\n    float side_origin[2],'))
    shared=['rover_control','rover_encoder','rover_odometry','rover_motor','rover_trajectory','rover_time_warp','rover_yaw','rover_dynamics']
    for kp,weight,fade in [(0.,0.,0.)]+list(itertools.product((.5,1.,1.5),(.01,.035),(.0,.05))):
        c=source
        if kp:
            helper=f"""
static float conditional_friction(unsigned side,float target,float measured,float reference_v,float position_error){{
    const float forward[2]={{.45f,.40f}}, reverse[2]={{.48f,.38f}};
    float magnitude=target>=0?forward[side]:reverse[side];
    float blend=target/({weight}f+fabsf(target));
    if(target*measured>0 && fabsf(measured)>fabsf(target))
        blend*=fabsf(target)/(fabsf(measured)+.001f);
    float motion=fminf(1.f,fabsf(reference_v)/.05f);
    float position=fminf(1.f,fabsf(position_error)/.05f);
    float gate={fade}f+(1.f-{fade}f)*fmaxf(motion,position);
    return {kp}f*magnitude*blend*gate;
}}
"""
            c=replace(c,'static RoverStatus emulation_output(',helper+'static RoverStatus emulation_output(')
            c=replace(c,'+acceleration_ff+2.0f*motor_ev+integral)/s->battery','+acceleration_ff+2.0f*motor_ev+integral+conditional_friction(j,target,s->odometry.wheel[j].velocity_m_s,v,ep))/s->battery')
            c=replace(c,'+2.0f*(target-s->enc.velocity_m_s)+integral;','+2.0f*(target-s->enc.velocity_m_s)+integral+conditional_friction(0,target,s->enc.velocity_m_s,virtual_x->v,pos_error);')
        (d/'demo_core.c').write_text(c)
        exe=d/'sweep.exe'
        args=' '.join(f'"{CONTROL / (n+".c")}"' for n in shared)
        script=d/'compile.cmd'
        script.write_text(f'@echo off\ncall "{SETUP}" >nul\nif errorlevel 1 exit /b 1\ncl /nologo /std:c11 /O2 /D_CRT_SECURE_NO_WARNINGS /DSTM32G431xx /DDEMO_MOTOR_ALLOWED=1 /DDEMO_SCOPE_TEST=0 /I"{d}" /I"{FW}" /I"{CONTROL}" "{d/"demo_core.c"}" {args} "{d/"test_feedback.c"}" /Fe:"{exe}"\n')
        build=subprocess.run(['cmd','/d','/c',str(script)],cwd=d,capture_output=True,text=True)
        if build.returncode: raise RuntimeError(build.stdout+build.stderr)
        run=subprocess.run([str(exe)],cwd=d,capture_output=True,text=True)
        out=ROOT/'build'/'conditional_friction_runs';out.mkdir(parents=True,exist_ok=True)
        (out/f'kp{kp}_weight{weight}_fade{fade}.txt').write_text(run.stdout+run.stderr)
        m=re.findall(motor,run.stdout); st=re.findall(pattern,run.stdout); courses=re.findall(course_pattern,run.stdout)
        if run.returncode or len(m)!=28 or len(st)!=28 or len(courses)!=2:
            print('Rejected or incomplete:',kp,weight,fade,run.returncode,len(m),len(st),len(courses),flush=True)
            continue
        ideal=settled=balanced=0;peak=0.;score=0.
        for (fr,battery,angle,elapsed,mode,fault,current),(status,lean,omega,pos,speed) in zip(m,st):
            peak=max(peak,float(current))
            ok=int(elapsed)>=30000 and mode=='7' and fault=='0'
            if fr=='0': ideal+=ok and status=='PASS'
            else:
                settled+=ok and status=='PASS'
                balanced+=ok and float(lean)<.5
                score+=max(float(lean)/.5,float(omega)/2,float(pos)/.02,float(speed)/.03) if ok else 100
        peak=max(peak,*(float(x[-1]) for x in courses))
        row=dict(compensation_scale=kp,smoothing_speed=weight,minimum_gate=fade,ideal_settled=ideal,friction_settled=settled,friction_balanced=balanced,ideal_course=courses[0][0],friction_course=courses[1][0],friction_stage=courses[1][2],friction_fault=courses[1][3],peak_A=peak,score=score)
        rows.append(row);print(row,flush=True)
if not rows: raise RuntimeError('No complete candidates')
rows.sort(key=lambda r:(r['peak_A']>1.375,r['ideal_settled']<10,r['ideal_course']!='PASS',r['friction_course']!='PASS',-r['friction_settled'],-int(r['friction_stage']),r['score']))
out=ROOT/'build'/'conditional_friction.csv'
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print('Best candidates:',*rows[:5],sep='\n');print(out)
