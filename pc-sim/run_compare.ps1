$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
# PC-only analysis, same Python-runtime selection as dashboard and sweep.
$pythonCommand = Get-Command py.exe -ErrorAction SilentlyContinue
if ($pythonCommand) {
    & $pythonCommand.Source -3 compare_controllers.py @args
    exit $LASTEXITCODE
}
$pythonCommand = Get-Command python.exe -ErrorAction SilentlyContinue
if ($pythonCommand -and $pythonCommand.Source -notlike '*WindowsApps*') {
    & $pythonCommand.Source compare_controllers.py @args
    exit $LASTEXITCODE
}
$bundledPython = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
if (Test-Path -LiteralPath $bundledPython) {
    & $bundledPython compare_controllers.py @args
    exit $LASTEXITCODE
}
Write-Host 'Python 3.10 or newer is needed.'
exit 1
