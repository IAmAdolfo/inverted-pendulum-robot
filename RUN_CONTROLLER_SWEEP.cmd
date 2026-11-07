@echo off
rem PC-only headless validation; NO STM32, UART or motor output.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0pc-sim\run_sweep.ps1" %*
if errorlevel 1 pause
