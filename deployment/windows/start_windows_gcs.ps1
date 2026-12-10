<#
.SYNOPSIS
  Starts the NIDAR AirMouse Web GCS on Windows in safe SIMULATION mode using the project .venv.
#>
param(
    [string]$BindHost = "127.0.0.1",
    [int]$Port = 8080,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$Starter = Join-Path $RepoRoot "scripts\start_nidar_gcs.ps1"

$LogDirs = @(
    (Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\logs"),
    (Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\logs\exports"),
    (Join-Path $RepoRoot "NIDAR-AIR-Mouse-GCS\logs\backups")
)
foreach ($d in $LogDirs) {
    if (-not (Test-Path $d)) { New-Item -ItemType Directory -Path $d -Force | Out-Null }
}

if ($NoBrowser) {
    & $Starter -BindHost $BindHost -Port $Port -NoBrowser
} else {
    & $Starter -BindHost $BindHost -Port $Port
}
exit $LASTEXITCODE
