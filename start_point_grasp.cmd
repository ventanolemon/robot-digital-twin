@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Create the Python environment first. See README.md.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" run_point_grasp.py --video
if errorlevel 1 (
    pause
    exit /b 1
)
start "" "%~dp0out\point_grasp_twin\grasp.mp4"
