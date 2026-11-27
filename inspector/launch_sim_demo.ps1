param(
    [string]$Scenario = "healthy",
    [int]$Ticks = 120
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$PyExe = Join-Path $PSScriptRoot ".venv\Scripts\python.exe"
if (-not (Test-Path $PyExe)) {
    throw "Inspector Python virtual environment missing at $PyExe"
}

$BridgeExe = Join-Path $RepoRoot "build\sil\kr_can_sil_bridge.exe"
if (-not (Test-Path $BridgeExe)) {
    Write-Host "Building SIL bridge binary..."
    cmake --build --preset SIL --target kr_can_sil_bridge
    if ($LASTEXITCODE -ne 0) { throw "Failed to build kr_can_sil_bridge" }
}

$env:PYTHONPATH = Join-Path $PSScriptRoot "src"
& $PyExe -m krbms_inspector.views.app --mode sim --scenario $Scenario --ticks $Ticks
