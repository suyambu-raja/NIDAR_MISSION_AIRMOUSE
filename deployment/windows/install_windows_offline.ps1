<#
.SYNOPSIS
  Installs Windows GCS dependencies offline from deployment\wheelhouse\windows into an isolated target venv.
.EXAMPLE
  .\deployment\windows\install_windows_offline.ps1 -TargetVenv .venv_stage
#>
param(
    [string]$TargetVenv = ".venv_gcs_windows",
    [string]$WheelDir = "deployment\wheelhouse\windows",
    [switch]$IncludeDev
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$VenvPath = if ([System.IO.Path]::IsPathRooted($TargetVenv)) { $TargetVenv } else { Join-Path $RepoRoot $TargetVenv }
$ReqFile = if ($IncludeDev) {
    Join-Path $RepoRoot "deployment\requirements\requirements-windows-dev.txt"
} else {
    Join-Path $RepoRoot "deployment\requirements\requirements-windows-gcs.lock.txt"
}
$ResolvedWheels = if ([System.IO.Path]::IsPathRooted($WheelDir)) { $WheelDir } else { Join-Path $RepoRoot $WheelDir }

if (-not (Test-Path $ResolvedWheels)) {
    Write-Error "Offline wheel directory not found at $ResolvedWheels. Populate it first using 'pip download -r deployment\requirements\requirements-windows-gcs.lock.txt -d $WheelDir'."
    exit 1
}

$WheelCount = @(Get-ChildItem -Path $ResolvedWheels -Filter "*.whl" -ErrorAction SilentlyContinue).Count
if ($WheelCount -eq 0) {
    Write-Error "Offline wheelhouse at $ResolvedWheels contains 0 .whl files (BLOCKED). Download required cp313-win_amd64 wheels on an internet-connected Windows host: pip download -r deployment\requirements\requirements-windows-gcs.lock.txt -d $WheelDir"
    exit 1
}

if (-not (Test-Path $VenvPath)) {
    python -m venv $VenvPath
}

$VenvPy = Join-Path $VenvPath "Scripts\python.exe"
& $VenvPy -m pip install --no-index --find-links $ResolvedWheels -r $ReqFile
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "[NIDAR Deployment] Offline Windows environment ready at $VenvPath" -ForegroundColor Green
