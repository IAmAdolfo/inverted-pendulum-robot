$ErrorActionPreference='Stop'
Set-Location -LiteralPath $PSScriptRoot
$pythonCommand=Get-Command py.exe -ErrorAction SilentlyContinue
if ($pythonCommand) { & $pythonCommand.Source -3 launch.py; exit $LASTEXITCODE }
$pythonCommand=Get-Command python.exe -ErrorAction SilentlyContinue
if ($pythonCommand -and $pythonCommand.Source -notlike '*WindowsApps*') { & $pythonCommand.Source launch.py; exit $LASTEXITCODE }
$bundled=Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
if(Test-Path -LiteralPath $bundled){ & $bundled launch.py; exit $LASTEXITCODE }
Write-Host 'Install Python 3.10 or newer, then open this launcher again.'
exit 1
