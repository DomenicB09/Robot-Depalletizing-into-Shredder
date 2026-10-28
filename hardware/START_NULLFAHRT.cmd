@echo off
cd /d "%~dp0"
"%~dp0..\.venv\Scripts\python.exe" "%~dp0go_zero.py" --execute --yes
echo.
pause
