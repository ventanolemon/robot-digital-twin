@echo off
setlocal
cd /d "%~dp0"
set "PYTHONUTF8=1"
if not exist ".venv\Scripts\python.exe" (
    echo Create .venv, install requirements.txt and a C++17 compiler. See BOARD_LAB.md.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" -B run_board_lab.py --open
if errorlevel 1 pause
