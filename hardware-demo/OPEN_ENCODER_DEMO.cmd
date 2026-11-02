@echo off
rem Compatibility shortcut: starts in Hardware, disconnected and motor off.
rem Prefer OPEN_ROVER_DASHBOARD.cmd in the repository root, then select Hardware.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0start.ps1"
if errorlevel 1 pause
