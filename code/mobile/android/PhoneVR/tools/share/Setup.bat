@echo off
rem Double-click: sets up the PC for Phone PCVR (SteamVR check, ALVR download + settings,
rem optional USB install of the app). See PC\Setup-PC.ps1.
cd /d "%~dp0"
if not exist "%~dp0PC\Setup-PC.ps1" (
  echo Unzip the whole folder first: right-click the zip ^> Extract All, then run Setup.bat
  echo from the unzipped folder.
  pause
  exit /b 1
)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0PC\Setup-PC.ps1" -Apk "%~dp0__APK__"
pause
