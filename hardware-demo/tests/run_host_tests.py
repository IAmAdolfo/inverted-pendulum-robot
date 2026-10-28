"""Compile both locked/enabled C state machines on PC; never touch hardware."""
from pathlib import Path
import subprocess
ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'build';BUILD.mkdir(exist_ok=True)
FW=ROOT/'firmware';CONTROL=ROOT.parent/'review/lqr-spi-package/firmware'
setup=Path(r'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat')
for enabled in (0,1):
    exe=BUILD/f'core_test_{enabled}.exe'
    script=BUILD/'host-test.cmd'
    script.write_text(f'@echo off\ncall "{setup}" >nul\nif errorlevel 1 exit /b 1\n'
        f'cl /nologo /std:c11 /W4 /D_CRT_SECURE_NO_WARNINGS /DDEMO_MOTOR_ALLOWED={enabled} /I"{FW}" /I"{CONTROL}" '
        f'"{FW / "demo_core.c"}" "{CONTROL / "rover_control.c"}" "{ROOT / "tests/test_core.c"}" /Fe:"{exe}"\n')
    subprocess.run(['cmd','/d','/c',str(script)],cwd=BUILD,check=True)
    subprocess.run([str(exe)],cwd=BUILD,check=True)
