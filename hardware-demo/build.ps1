# Build only. This script never flashes the board.
param([ValidateSet('monitor','scope','controller')][string]$Profile='monitor',[ValidateSet('left','right','selectable')][string]$Side='left')
$ErrorActionPreference='Stop'
$bundles=Join-Path $env:LOCALAPPDATA 'stm32cube\bundles'
foreach($tool in @('gnu-tools-for-stm32','ninja','cmake')) {
    $root=Join-Path $bundles $tool
    if(Test-Path -LiteralPath $root) {
        $latest=Get-ChildItem -LiteralPath $root -Directory | Sort-Object Name -Descending | Select-Object -First 1
        if($latest){$env:PATH=(Join-Path $latest.FullName 'bin')+';'+$env:PATH}
    }
}
foreach($exe in @('arm-none-eabi-gcc','cmake','ninja')) {
    if(-not (Get-Command $exe -ErrorAction SilentlyContinue)){throw "Missing $exe. Install the STM32 VS Code build tools or add your toolchain to PATH."}
}
$sideIndex=if($Side -eq 'selectable'){2}elseif($Side -eq 'right'){1}else{0}
$folder=if($Profile -eq 'scope'){'scope-'+$Side}else{$Profile}
$output=Join-Path $PSScriptRoot ('build\'+$folder)
$scope=if($Profile -eq 'scope'){'ON'}else{'OFF'}
$controller=if($Profile -eq 'controller'){'ON'}else{'OFF'}
$toolchain=Join-Path $PSScriptRoot 'toolchain.cmake'
& cmake -S $PSScriptRoot -B $output -G Ninja "-DCMAKE_TOOLCHAIN_FILE=$toolchain" "-DDEMO_SCOPE_TEST=$scope" "-DDEMO_CONTROLLER_TEST=$controller" "-DDEMO_SCOPE_SIDE=$sideIndex"
if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
& cmake --build $output
exit $LASTEXITCODE
