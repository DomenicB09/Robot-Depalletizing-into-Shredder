@echo off
cd /d "%~dp0"
echo PiPER Ziel 1 - ALLE 10 Wuerfel (Bahnen aus der Simulation). REALE BEWEGUNG, Bereich frei halten.
echo Sauber nach dem laufenden Wuerfel anhalten: ANHALTEN_NACH_WUERFEL.cmd doppelklicken.
"%~dp0.venv\Scripts\python.exe" "%~dp0ziel1_hardware.py" --execute --cubes 10
echo.
pause
