@echo off
rem Open this file from Windows Explorer. No global execution policy is changed.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0start.ps1"
if errorlevel 1 pause
