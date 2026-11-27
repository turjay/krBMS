param(
    [string]$Mode = "none",
    [string]$Scenario = "healthy",
    [string]$AscPath = ""
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$PyExe = Join-Path $PSScriptRoot ".venv\Scripts\python.exe"
if (-not (Test-Path $PyExe)) {
    throw "Inspector Python virtual environment missing at $PyExe"
}

$env:PYTHONPATH = Join-Path $PSScriptRoot "src"
$ArgsList = @("-m", "krbms_inspector.views.app", "--mode", $Mode, "--scenario", $Scenario)
if ($AscPath -ne "") {
    $ArgsList += @("--asc", $AscPath)
}
& $PyExe @ArgsList
