@echo off
cd /d "%~dp0"
echo PiPER Ziel 1 - ALLE 10 Wuerfel, SCHNELL (20 Grad/s). REALE BEWEGUNG, Bereich frei halten.
echo Sauber nach dem laufenden Wuerfel anhalten: ANHALTEN_NACH_WUERFEL.cmd doppelklicken.
"%~dp0.venv\Scripts\python.exe" "%~dp0ziel1_hardware.py" --execute --cubes 10 --vel 20 --speed 50 --grip-time 0.8
echo.
pause
