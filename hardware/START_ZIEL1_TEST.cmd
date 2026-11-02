@echo off
cd /d "%~dp0"
echo PiPER Ziel 1 - Testlauf 1 Wuerfel (Bahnen aus der Simulation). REALE BEWEGUNG, Bereich frei halten.
"%~dp0.venv\Scripts\python.exe" "%~dp0ziel1_hardware.py" --execute --cubes 1
echo.
pause
