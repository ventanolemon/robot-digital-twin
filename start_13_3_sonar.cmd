@echo off
setlocal
cd /d "%~dp0"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=..\robot-digital-twin\.venv\Scripts\python.exe"
if not exist "%PY%" (
    echo Create a Python environment first. See README.md.
    echo python -m venv .venv
    echo .venv\Scripts\python.exe -m pip install -r requirements.txt
    pause
    exit /b 1
)
"%PY%" run_viewer.py --stack13-sonar --port 8767 --open
if errorlevel 1 pause

