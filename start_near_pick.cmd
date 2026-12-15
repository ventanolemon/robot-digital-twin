@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo See README.md for the Python environment.
    pause
    exit /b 1
)
echo MuJoCo simulation only. No USB or real robot.
".venv\Scripts\python.exe" run_near_pick.py --preview out\near_pick\demo.jpg
if errorlevel 1 (
    pause
    exit /b 1
)
if /I not "%~1"=="--no-open" start "" "out\near_pick\demo.jpg"
