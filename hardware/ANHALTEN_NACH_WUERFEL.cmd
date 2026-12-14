@echo off
cd /d "%~dp0"
if not exist fernstart mkdir fernstart
type nul > fernstart\anhalten
echo Ziel 1 haelt nach dem laufenden Wuerfel an, faehrt zur Ausgangspose und auf Null.
timeout /t 3 >nul
