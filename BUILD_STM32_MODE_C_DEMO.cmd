@echo off
setlocal
cd /d "%~dp0"
echo =====================================================
echo NUCLEO-G431RB Mode C one-motor VIRTUAL pendulum demo
echo Build controller firmware ONLY - does NOT flash/arm!
echo =====================================================
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File ".\hardware-demo\build.ps1" -Profile controller
if errorlevel 1 (
  echo.
  echo BUILD FAILED. Do NOT flash an old/stale image.
  pause
  exit /b 1
)
echo.
echo BUILD SUCCESS.
echo Firmware ELF: hardware-demo\build\controller\encoder_demo.elf
echo Firmware BIN: hardware-demo\build\controller\encoder_demo.bin
echo.
echo Disconnect MDD20A MOTOR POWER before flashing.
echo Use STM32CubeProgrammer ST-LINK, open ELF, Download/Verify.
echo Never flash with energized motor driver. See hardware-demo\MODE_C_DEMO.md
pause
endlocal
