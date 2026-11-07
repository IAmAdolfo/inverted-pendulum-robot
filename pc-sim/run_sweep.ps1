$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot

# Use the same Python selection as start.ps1, but run headless experiments.
$pythonCommand = Get-Command py.exe -ErrorAction SilentlyContinue
if ($pythonCommand) {
    & $pythonCommand.Source -3 controller_sweep.py @args
    exit $LASTEXITCODE
}
$pythonCommand = Get-Command python.exe -ErrorAction SilentlyContinue
if ($pythonCommand -and $pythonCommand.Source -notlike '*WindowsApps*') {
    & $pythonCommand.Source controller_sweep.py @args
    exit $LASTEXITCODE
}
$bundledPython = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
if (Test-Path -LiteralPath $bundledPython) {
    & $bundledPython controller_sweep.py @args
    exit $LASTEXITCODE
}
Write-Host 'Python 3.10 or newer is needed. Install Python and try again.'
exit 1
