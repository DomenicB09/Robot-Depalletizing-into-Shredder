@echo off
cd /d "%~dp0"
echo PiPER Ziel 1 - Rueckweg nach Abbruch (Fehler quittieren, Bahn rueckwaerts, Null). REALE BEWEGUNG.
"%~dp0.venv\Scripts\python.exe" "%~dp0ziel1_recover.py"
echo.
pause
