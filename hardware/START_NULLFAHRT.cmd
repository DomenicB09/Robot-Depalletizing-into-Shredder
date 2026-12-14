@echo off
cd /d "%~dp0"
echo PiPER Nullfahrt - REALE BEWEGUNG. Bereich frei halten, Netzschalter in Reichweite.
"%~dp0.venv\Scripts\python.exe" "%~dp0go_zero.py" --execute --yes
echo.
pause
