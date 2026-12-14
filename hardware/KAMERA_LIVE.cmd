@echo off
cd /d "%~dp0"
echo Live-Kamerabild mit Marker-Erkennung. Fenster mit Q schliessen. Roboter bewegt sich nicht.
"%~dp0.venv\Scripts\python.exe" "%~dp0kamera_live.py"
echo.
pause
