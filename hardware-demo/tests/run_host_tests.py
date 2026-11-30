"""Compile both locked/enabled C state machines on PC; never touch hardware."""
from pathlib import Path
import subprocess
from datetime import datetime, timezone
import json
import atexit
import os
import sys

# Persist every host regression result, including failed assertions.
records=[]
def recorded_run(args, *, cwd, check=True):
    chunks=[]
    log_line('Command: '+' '.join(str(a) for a in args)+'\n')
    with subprocess.Popen(args,cwd=cwd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',bufsize=1) as proc:
        for line in proc.stdout:
            chunks.append(line)
            log_line(line)
        result=subprocess.CompletedProcess(args,proc.wait(),''.join(chunks))
    log_line(f'Exit code: {result.returncode}\n')
    records.append(dict(command=[str(a) for a in args],returncode=result.returncode,output=result.stdout))
    (BUILD/'host_regression.json').write_text(json.dumps(dict(timestamp=datetime.now(timezone.utc).isoformat(),steps=records),indent=2),encoding='utf-8')
    if check: result.check_returncode()
    return result

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'build';BUILD.mkdir(exist_ok=True)
FW=ROOT/'firmware';CONTROL=ROOT.parent/'shared'
REPORT=ROOT.parent/'host_test_results.txt'
started=datetime.now(timezone.utc).isoformat()
head=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,capture_output=True,text=True).stdout.strip() or 'unknown'
completed=False

def log_line(line):
    with REPORT.open('a',encoding='utf-8') as f:
        f.write(line)
    print(line,end='',flush=True)

def save_report():
    log_line(f'\n=== Host regression completed={completed} ===\n')

REPORT.write_text('',encoding='utf-8')
log_line(f'\n=== Host regression {started} | HEAD {head} ===\n')
print(f'Writing live results to {REPORT}',flush=True)
atexit.register(save_report)
setup=Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
for enabled, scope, feedback, embedded in [(e,s,f,p) for p in (0,1) for e,s,f in ((0,0,0),(1,0,0),(1,1,0),(1,0,1),(0,0,2),(1,0,3))]:
    log_line(f'Host regression: enabled={enabled} scope={scope} feedback={feedback} embedded_precision={embedded}\n')
    precision='/DSTM32G431xx' if embedded else ''
    test_source='test_slalom.c' if feedback==3 else 'test_odometry.c' if feedback==2 else 'test_feedback.c' if feedback else 'test_scope.c' if scope else 'test_core.c'
    exe=BUILD/f'core_test_{enabled}_{scope}_{feedback}_{embedded}.exe'
    script=BUILD/'host-test.cmd'
    script.write_text(f'@echo off\ncall "{setup}" >nul\nif errorlevel 1 exit /b 1\n'
        f'cl /nologo /std:c11 /W4 /D_CRT_SECURE_NO_WARNINGS {precision} /DDEMO_MOTOR_ALLOWED={enabled} /DDEMO_SCOPE_TEST={scope} /I"{FW}" /I"{CONTROL}" '
        f'"{FW / "demo_core.c"}" "{CONTROL / "rover_control.c"}" "{CONTROL / "rover_encoder.c"}" "{CONTROL / "rover_odometry.c"}" "{CONTROL / "rover_motor.c"}" "{CONTROL / "rover_trajectory.c"}" "{CONTROL / "rover_time_warp.c"}" "{CONTROL / "rover_yaw.c"}" "{CONTROL / "rover_dynamics.c"}" "{ROOT / "tests" / test_source}" /Fe:"{exe}"\n')
    if os.name == 'nt':
        recorded_run(['cmd','/d','/c',str(script)],cwd=BUILD,check=True)
    else:
        sources=[FW/'demo_core.c',*[CONTROL/name for name in ('rover_control.c','rover_encoder.c','rover_odometry.c','rover_motor.c','rover_trajectory.c','rover_time_warp.c','rover_yaw.c','rover_dynamics.c')],ROOT/'tests'/test_source]
        recorded_run(['cc','-std=c11','-O2','-Wall','-Wextra',
            *(['-DSTM32G431xx'] if embedded else []),f'-DDEMO_MOTOR_ALLOWED={enabled}',
            f'-DDEMO_SCOPE_TEST={scope}','-I'+str(FW),'-I'+str(CONTROL),
            *map(str,sources),'-lm','-o',str(exe)],cwd=BUILD)

    recorded_run([str(exe)],cwd=BUILD,check=True)
    if feedback==3:recorded_run([sys.executable,str(ROOT/'tests'/'check_slalom_geometry.py')],cwd=BUILD)

# Link both precision implementations into one executable for direct comparison.
script=BUILD/'precision-test.cmd'
names=('rover_traction','rover_dynamics_rhs','rover_dynamics_rk4','rover_yaw_dynamics')
rename=' '.join(f'/D{n}={n}_embedded' for n in names)
source=CONTROL/'rover_dynamics.c'
test=ROOT/'tests'/'test_precision.c'
script.write_text(f'@echo off\ncall "{setup}" >nul\nif errorlevel 1 exit /b 1\n'
    f'cl /nologo /std:c11 /O2 /c /DSTM32G431xx {rename} "{source}" /Fo:embedded.obj\nif errorlevel 1 exit /b 1\n'
    f'cl /nologo /std:c11 /O2 /c "{source}" /Fo:desktop.obj\nif errorlevel 1 exit /b 1\n'
    f'cl /nologo /std:c11 /O2 /I"{CONTROL}" "{test}" desktop.obj embedded.obj /Fe:precision_test.exe\n')
if os.name == 'nt':
    recorded_run(['cmd','/d','/c',str(script)],cwd=BUILD,check=True)
else:
    recorded_run(['cc','-std=c11','-O2','-c','-DSTM32G431xx',
        *[f'-D{n}={n}_embedded' for n in names],str(source),'-o','embedded.obj'],cwd=BUILD)
    recorded_run(['cc','-std=c11','-O2','-c',str(source),'-o','desktop.obj'],cwd=BUILD)
    recorded_run(['cc','-std=c11','-O2','-I'+str(CONTROL),str(test),'desktop.obj','embedded.obj','-lm','-o','precision_test.exe'],cwd=BUILD)
recorded_run([str(BUILD/'precision_test.exe')],cwd=BUILD,check=True)

completed=True
