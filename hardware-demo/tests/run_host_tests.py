"""Compile both locked/enabled C state machines on PC; never touch hardware."""
from pathlib import Path
import subprocess
ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'build';BUILD.mkdir(exist_ok=True)
FW=ROOT/'firmware';CONTROL=ROOT.parent/'review/lqr-spi-package/firmware'
setup=Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
for enabled, scope, feedback, speed in ((0,0,0,0),(1,0,0,0),(1,1,0,0),(1,0,1,0),(1,0,0,1)):
    test_source='test_speed.c' if speed else 'test_feedback.c' if feedback else 'test_scope.c' if scope else 'test_core.c'
    exe=BUILD/f'core_test_{enabled}_{scope}_{feedback}_{speed}.exe'
    script=BUILD/'host-test.cmd'
    script.write_text(f'@echo off\ncall "{setup}" >nul\nif errorlevel 1 exit /b 1\n'
        f'cl /nologo /std:c11 /W4 /D_CRT_SECURE_NO_WARNINGS /DDEMO_MOTOR_ALLOWED={enabled} /DDEMO_SCOPE_TEST={scope} /DDEMO_SPEED_TEST={speed} /I"{FW}" /I"{CONTROL}" '
        f'"{FW / "demo_core.c"}" "{CONTROL / "rover_control.c"}" "{ROOT / "tests" / test_source}" /Fe:"{exe}"\n')
    subprocess.run(['cmd','/d','/c',str(script)],cwd=BUILD,check=True)
    subprocess.run([str(exe)],cwd=BUILD,check=True)
