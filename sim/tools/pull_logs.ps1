# Copies SysId logs from the Control Hub to sim\logs\<today>\
# Usage (laptop on the Control Hub Wi-Fi):   .\tools\pull_logs.ps1
#        or into a named folder:              .\tools\pull_logs.ps1 -Name shooter-new-belt
param([string]$Name = "")

$root = Split-Path -Parent $PSScriptRoot
$folder = Get-Date -Format "yyyy-MM-dd"
if ($Name -ne "") { $folder = "$folder-$Name" }
$dest = Join-Path $root "logs\$folder"

adb connect 192.168.43.1:5555 | Out-Null
$devices = adb devices | Select-String "192.168.43.1:5555\s+device"
if (-not $devices) {
    Write-Host "Control Hub not found. Connect the laptop to the robot's Wi-Fi and try again." -ForegroundColor Red
    exit 1
}

New-Item -ItemType Directory -Force -Path $dest | Out-Null
adb pull /sdcard/FIRST/sysid/. "$dest"
$count = (Get-ChildItem $dest -Filter *.csv).Count
Write-Host "$count CSV files in $dest" -ForegroundColor Green
Write-Host "Clear them off the robot after checking:  adb shell rm /sdcard/FIRST/sysid/*.csv"
