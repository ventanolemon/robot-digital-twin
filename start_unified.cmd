@echo off
setlocal
cd /d "%~dp0"
powershell.exe -NoProfile -Command "try { $s = Invoke-RestMethod 'http://127.0.0.1:8769/session' -TimeoutSec 2; if ($s.profile -in 'robot','lab' -and $s.port) { exit 0 } } catch {}; exit 1"
if not errorlevel 1 (
    start "" "http://127.0.0.1:8769/"
    exit /b 0
)
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=..\robot-digital-twin\.venv\Scripts\python.exe"
if not exist "%PY%" (
    echo Create a virtual environment and install requirements.txt first.
    echo python -m venv .venv
    echo .venv\Scripts\python.exe -m pip install -r requirements.txt
    pause
    exit /b 1
)
"%PY%" -B run_unified.py --port 8769 --open
if errorlevel 1 pause
