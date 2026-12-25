@echo off
setlocal
cd /d "%~dp0"
chcp 65001 >nul
set "PYTHONUTF8=1"
".venv\Scripts\python.exe" -Bu run_servo_rehearsal.py --practice
pause
