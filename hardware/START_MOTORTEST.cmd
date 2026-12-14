@echo off
cd /d "%~dp0"
echo PiPER Motortest - REALE BEWEGUNG aller Gelenke. Bereich frei halten.
"%~dp0.venv\Scripts\python.exe" "%~dp0motor_test.py" --execute
echo.
pause
