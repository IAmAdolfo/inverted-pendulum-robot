@echo off
rem Generate a 5 m / 8 s rest-to-rest reference CSV only (no motor commands).
cd /d "%~dp0"
where py >nul 2>nul
if %errorlevel%==0 (
  py -3 pc-sim\minimum_jerk.py %*
) else (
  python pc-sim\minimum_jerk.py %*
)
if errorlevel 1 pause
