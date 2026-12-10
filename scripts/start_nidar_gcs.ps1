<#
.SYNOPSIS
  Starts the NIDAR AirMouse Web GCS locally in SIMULATION mode using the project .venv.
.EXAMPLE
  .\scripts\start_nidar_gcs.ps1
  .\scripts\start_nidar_gcs.ps1 -Port 8080 -NoBrowser
#>
param(
    [string]$BindHost = "127.0.0.1",
    [int]$Port = 8080,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$VenvPython = Join-Path $RepoRoot ".venv\Scripts\python.exe"
$GcsEntry = Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\main.py"

if (-not (Test-Path $VenvPython)) {
    Write-Error "Project virtual environment not found at $VenvPython. Create it first with Python 3.13."
    exit 1
}

if (-not (Test-Path $GcsEntry)) {
    Write-Error "GCS entry point not found at $GcsEntry."
    exit 1
}

# Prepare runtime directories and run offline dependency + config preflight
$LogDirs = @(
    (Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\logs"),
    (Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\logs\exports"),
    (Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\logs\backups")
)
foreach ($d in $LogDirs) {
    if (-not (Test-Path $d)) { New-Item -ItemType Directory -Path $d -Force | Out-Null }
}

Push-Location $RepoRoot
try {
    & $VenvPython -c "import sys; sys.path.insert(0, 'NIDAR-AIR-Mouse-GCS'); import aiohttp, numpy, cv2, yaml, serial, pymavlink, psutil; from config.config_manager import ConfigManager; ConfigManager('NIDAR-AIR-Mouse-GCS/config/config.json').load(validate=True)"
    if ($LASTEXITCODE -ne 0) {
        Write-Error "Offline runtime dependency or config preflight failed."
        exit $LASTEXITCODE
    }
} finally {
    Pop-Location
}

$env:NIDAR_PROFILE = "SIMULATION"
Write-Host "[NIDAR GCS] Using Python: $VenvPython" -ForegroundColor Cyan
Write-Host "[NIDAR GCS] Profile: SIMULATION | URL: http://${BindHost}:${Port}" -ForegroundColor Green

$ArgsList = @($GcsEntry, "--profile", "SIMULATION", "--host", $BindHost, "--port", "$Port")
if ($NoBrowser) {
    $ArgsList += "--no-browser"
}

& $VenvPython @ArgsList
exit $LASTEXITCODE
