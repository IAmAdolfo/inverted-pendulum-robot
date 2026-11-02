@echo off
rem Common dashboard, initially in Simulation. Hardware connection is explicit.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0pc-sim\start.ps1"
if errorlevel 1 pause
