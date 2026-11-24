@echo off
rem Compiles only the PC self-test executable; no board is connected or flashed.
rem demo-output supplies example parameters; firmware keeps its invalid placeholder.
rem Run from a Visual Studio x64 Native Tools command prompt.
cd /d "%~dp0.."
if not exist tests\build mkdir tests\build
cl /nologo /std:c11 /W3 /Itests\native /Idemo-output /Ifirmware /Itests\stubs /Ivendor\bosch tests\native\main.c tests\rover_mex.c firmware\rover_control.c firmware\rover_stm32.c tests\stm32_adapter_test.c firmware\rover_bmi088.c firmware\rover_tilt.c tests\bmi_adapter_test.c /Fetests\build\rover_tests.exe /Fotests\build\ /link /INCREMENTAL:NO
if errorlevel 1 exit /b 1
tests\build\rover_tests.exe
