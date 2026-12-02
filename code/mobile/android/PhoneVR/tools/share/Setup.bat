@echo off
rem Double-click: sets up the PC for Phone PCVR (SteamVR check, ALVR download + settings,
rem optional USB install of the app). See PC\Setup-PC.ps1.
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0PC\Setup-PC.ps1" -Apk "%~dp0__APK__"
pause
