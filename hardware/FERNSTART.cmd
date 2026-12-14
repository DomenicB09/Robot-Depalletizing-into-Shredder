@echo off
cd /d "%~dp0"
title PiPER Fernstart
echo PiPER Fernstart - Fenster offen lassen. Schliessen beendet den Fernstart (und einen laufenden Ablauf).
"%~dp0.venv\Scripts\python.exe" "%~dp0fernstart.py"
pause
