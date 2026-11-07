@echo off
rem Compare simulated controller modes only. No serial connection or motors.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0pc-sim\run_compare.ps1" %*
if errorlevel 1 pause
