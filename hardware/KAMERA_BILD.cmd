@echo off
cd /d "%~dp0"
echo RealSense-Schnappschuss (Roboter bewegt sich nicht).
"%~dp0.venv\Scripts\python.exe" "%~dp0kamera_snapshot.py"
echo.
pause
