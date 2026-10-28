@echo off
cd /d "%~dp0"
"%~dp0..\.venv\Scripts\python.exe" "%~dp0bus_diag.py" 
echo.
pause
