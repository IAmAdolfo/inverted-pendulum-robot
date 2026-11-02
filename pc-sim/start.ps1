$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
# Prefer an installed Python; the bundled runtime is a fallback on this PC.
$pythonCommand = Get-Command py.exe -ErrorAction SilentlyContinue
if ($pythonCommand) {
    & $pythonCommand.Source -3 server.py
    exit $LASTEXITCODE
}
$pythonCommand = Get-Command python.exe -ErrorAction SilentlyContinue
if ($pythonCommand -and $pythonCommand.Source -notlike '*WindowsApps*') {
    & $pythonCommand.Source server.py
    exit $LASTEXITCODE
}
$bundledPython = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
if (Test-Path -LiteralPath $bundledPython) {
    & $bundledPython server.py
    exit $LASTEXITCODE
}
Write-Host 'Python 3.10 or newer is needed. Install Python, then open OPEN_ROVER_DASHBOARD.cmd again.'
exit 1
