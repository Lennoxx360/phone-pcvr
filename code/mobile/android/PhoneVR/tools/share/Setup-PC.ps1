<#
.SYNOPSIS
  One-stop setup for Phone PCVR on a Windows PC. Started by Setup.bat (double-click).

.DESCRIPTION
  1. Checks SteamVR is installed (opens Steam's install page if not).
  2. Finds ALVR Streamer v20.8.0, or downloads it to %USERPROFILE%\PhonePCVR\ALVR.
  3. Runs ALVR once so its setup wizard can register the SteamVR driver and firewall rules.
  4. Applies the Phone PCVR streaming profile (asks about your Wi-Fi) and turns ALVR's own hand
     gestures off (the phone does pinch/grip itself).
  5. Puts an "ALVR Dashboard" shortcut on the desktop.
  6. Optionally installs the app on a USB-connected phone (downloads Google's adb if needed).
  Never touches Wi-Fi, hotspot or network adapter settings.
#>
param(
    [string]$Apk = '',
    [string]$AlvrDir = ''
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'   # Invoke-WebRequest is very slow with the progress bar
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

$AlvrVersion = '20.8.0'
$AlvrUrl = "https://github.com/alvr-org/ALVR/releases/download/v$AlvrVersion/alvr_streamer_windows.zip"
$Home_ = Join-Path $env:USERPROFILE 'PhonePCVR'

function Say($text) { Write-Host "`n== $text" -ForegroundColor Cyan }
function Ask-YesNo($question, [bool]$default = $true) {
    $hint = if ($default) { '[Y/n]' } else { '[y/N]' }
    $a = Read-Host "$question $hint"
    if (-not $a) { return $default }
    return $a -match '^[yY]'
}

# --- 1. SteamVR -------------------------------------------------------------------------------
Say 'Checking SteamVR'
$steam = (Get-ItemProperty 'HKCU:\Software\Valve\Steam' -ErrorAction SilentlyContinue).SteamPath
$steamVr = $null
if ($steam) {
    $libs = @($steam)
    $vdf = Join-Path $steam 'steamapps\libraryfolders.vdf'
    if (Test-Path $vdf) {
        $libs += Select-String -Path $vdf -Pattern '"path"\s+"([^"]+)"' |
            ForEach-Object { $_.Matches[0].Groups[1].Value -replace '\\\\', '\' }
    }
    $steamVr = $libs | Where-Object { Test-Path (Join-Path $_ 'steamapps\common\SteamVR\bin\win64\vrstartup.exe') } |
        Select-Object -First 1
}
if ($steamVr) {
    Write-Host 'SteamVR found.'
} else {
    Write-Host 'SteamVR is not installed. Opening Steam to install it (free)...' -ForegroundColor Yellow
    if ($steam) { Start-Process 'steam://install/250820' } else { Start-Process 'https://store.steampowered.com/about/' }
    Read-Host 'Install Steam + SteamVR, then press Enter to continue'
}

# --- 2. ALVR streamer -------------------------------------------------------------------------
Say "Finding ALVR Streamer v$AlvrVersion"
function Test-Alvr($dir) {
    if (-not $dir) { return $false }
    $exe = Join-Path $dir 'ALVR Dashboard.exe'
    return (Test-Path $exe) -and ((Get-Item $exe).VersionInfo.ProductVersion -eq $AlvrVersion)
}
$candidates = @($AlvrDir, (Join-Path $Home_ 'ALVR'), $PSScriptRoot, (Join-Path $PSScriptRoot '..'),
    (Join-Path $env:USERPROFILE 'Downloads\alvr_streamer_windows'))
$AlvrDir = $candidates | Where-Object { Test-Alvr $_ } | Select-Object -First 1
if ($AlvrDir) {
    $AlvrDir = (Resolve-Path $AlvrDir).Path
    Write-Host "Using $AlvrDir"
} else {
    $AlvrDir = Join-Path $Home_ 'ALVR'
    Write-Host "Downloading ALVR v$AlvrVersion (about 65 MB) to $AlvrDir ..."
    New-Item -ItemType Directory -Force $Home_ | Out-Null
    $zip = Join-Path $Home_ 'alvr_streamer_windows.zip'
    Invoke-WebRequest $AlvrUrl -OutFile $zip -UseBasicParsing
    $tmp = Join-Path $Home_ 'alvr-unzip'
    if (Test-Path $tmp) { Remove-Item -Recurse -Force $tmp }
    Expand-Archive $zip $tmp
    $exe = Get-ChildItem $tmp -Recurse -Filter 'ALVR Dashboard.exe' | Select-Object -First 1
    if (-not $exe) { throw 'The ALVR download did not contain "ALVR Dashboard.exe".' }
    if (Test-Path $AlvrDir) { Remove-Item -Recurse -Force $AlvrDir }
    Move-Item $exe.DirectoryName $AlvrDir
    Remove-Item -Recurse -Force $tmp, $zip
    Write-Host 'Downloaded.'
}
$dashboard = Join-Path $AlvrDir 'ALVR Dashboard.exe'
$session = Join-Path $AlvrDir 'session.json'

# --- 3. First run (ALVR's own wizard registers the driver and firewall rules) -----------------
if (-not (Test-Path $session)) {
    Say 'First start of ALVR'
    Write-Host 'The ALVR dashboard opens now. Click through its setup wizard'
    Write-Host '(allow the firewall prompt), then come back here.'
    Start-Process $dashboard -WorkingDirectory $AlvrDir
    while (-not (Test-Path $session)) { Start-Sleep 1 }
    Read-Host 'Press Enter once the ALVR wizard is finished'
}

# --- 4. Streaming profile + hand settings ------------------------------------------------------
Say 'Streaming settings'
Write-Host 'How does your phone connect to the PC?'
Write-Host '  1) Windows "Mobile hotspot" on the PC, or a fast 5 GHz router close by  (sharper picture)'
Write-Host '  2) A normal / busy / far-away router                                 (smoother on bad Wi-Fi)'
$choice = Read-Host 'Pick 1 or 2 [2]'
$profileName = if ($choice -eq '1') { 'GoodWifiLowEndPc' } else { 'BadWifiHighEndPc' }
$gpus = (Get-CimInstance Win32_VideoController -ErrorAction SilentlyContinue | ForEach-Object Name) -join ', '
# Cards without a hardware H.264 encoder: encode on the CPU instead.
$noHwEncoder = $gpus -match 'GT 10[0-3]0|GT 7[1-3]0|GT 6[0-9]0'
Write-Host "Graphics: $gpus"
$args_ = @{ Profile = $profileName; StreamerDir = $AlvrDir }
if ($noHwEncoder) {
    Write-Host 'This graphics card has no video encoder; using the low-load profile with CPU encoding.'
    $args_.Profile = 'GoodWifiLowEndPc'; $args_.SoftwareEncoder = $true
}
& (Join-Path $PSScriptRoot 'alvr-pc-profile.ps1') @args_

# The phone sends finished pinch/grip and a ready-made controller pose; ALVR's own gestures would
# fire a second time, and its hand offsets would move the pointer.
$json = Get-Content $session -Raw | ConvertFrom-Json
$ctl = $json.session_settings.headset.controllers.content
if ($ctl) {
    $ctl.gestures.enabled = $false
    foreach ($k in 'left_hand_tracking_position_offset', 'left_hand_tracking_rotation_offset') {
        if ($ctl.$k) { $ctl.$k.content = @(0.0, 0.0, 0.0) }
    }
    [IO.File]::WriteAllText($session, ($json | ConvertTo-Json -Depth 100), (New-Object Text.UTF8Encoding $false))
    Write-Host 'ALVR hand gestures off (the phone does pinch/grip itself).'
}

# --- 5. Desktop shortcut -----------------------------------------------------------------------
$lnk = Join-Path ([Environment]::GetFolderPath('Desktop')) 'ALVR Dashboard (Phone PCVR).lnk'
$sh = (New-Object -ComObject WScript.Shell).CreateShortcut($lnk)
$sh.TargetPath = $dashboard; $sh.WorkingDirectory = $AlvrDir; $sh.Save()
Write-Host "`nDesktop shortcut made: ALVR Dashboard (Phone PCVR)"

# --- 6. Phone app over USB (optional) ----------------------------------------------------------
if ($Apk -and (Test-Path $Apk) -and (Ask-YesNo "`nInstall the app on a phone plugged in by USB now?" $false)) {
    $adb = (Get-Command adb -ErrorAction SilentlyContinue).Source
    foreach ($p in "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe", "$Home_\platform-tools\adb.exe") {
        if (-not $adb -and (Test-Path $p)) { $adb = $p }
    }
    if (-not $adb) {
        Write-Host "Downloading Google's adb (platform-tools, about 7 MB)..."
        $z = Join-Path $Home_ 'platform-tools.zip'
        Invoke-WebRequest 'https://dl.google.com/android/repository/platform-tools-latest-windows.zip' -OutFile $z -UseBasicParsing
        Expand-Archive $z $Home_ -Force; Remove-Item $z
        $adb = "$Home_\platform-tools\adb.exe"
    }
    Write-Host 'On the phone: Settings > About phone > tap "Build number" 7 times, then'
    Write-Host 'Settings > Developer options > USB debugging ON. Plug it in and accept the prompt.'
    & $adb wait-for-device
    & $adb install -r $Apk
    if ($LASTEXITCODE -ne 0) {
        Write-Host 'Install failed. If it says UPDATE_INCOMPATIBLE, uninstall the old Phone PCVR first.' -ForegroundColor Yellow
    } else { Write-Host 'App installed.' -ForegroundColor Green }
}

Say 'Done'
Write-Host @"
Next:
  1. Connect the phone to the same Wi-Fi as the PC (best: Windows Settings > Network >
     Mobile hotspot, 5 GHz). No app yet? Copy the .apk to the phone and tap it.
  2. Open "ALVR Dashboard (Phone PCVR)" on the desktop.
  3. Open Phone PCVR on the phone, tap Start VR. In the dashboard click Trust on the phone,
     then launch SteamVR from the dashboard. Put the phone in the headset.
"@
