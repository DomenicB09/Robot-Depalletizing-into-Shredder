@echo off
cd /d "%~dp0"
"%~dp0..\.venv\Scripts\python.exe" "%~dp0motor_test.py" --execute
echo.
pause
