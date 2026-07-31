$ErrorActionPreference = "Stop"

$pluginsRoot = "C:\ST\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins"
$projectRoot = Split-Path $PSScriptRoot -Parent
$debugFolder = Join-Path $projectRoot "Debug"

Write-Host "Finding STM32 build tools..."

$makePath = Get-ChildItem $pluginsRoot `
    -Recurse `
    -Filter "make.exe" `
    -ErrorAction SilentlyContinue |
    Where-Object {
        $_.FullName -like "*externaltools.make*"
    } |
    Select-Object -First 1 -ExpandProperty FullName

$gccPath = Get-ChildItem $pluginsRoot `
    -Recurse `
    -Filter "arm-none-eabi-gcc.exe" `
    -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty FullName

if (-not $makePath) {
    Write-Error "make.exe was not found under $pluginsRoot"
    exit 1
}

if (-not $gccPath) {
    Write-Error "arm-none-eabi-gcc.exe was not found under $pluginsRoot"
    exit 1
}

$gccBin = Split-Path $gccPath -Parent
$env:Path = "$gccBin;$env:Path"

Write-Host ""
Write-Host "Make:"
Write-Host $makePath

Write-Host ""
Write-Host "Compiler:"
Write-Host $gccPath

Write-Host ""
Write-Host "Building Robot Dog..."
Write-Host ""

& $makePath -C $debugFolder -j1 all

if ($LASTEXITCODE -ne 0) {
    Write-Error "STM32 build failed with exit code $LASTEXITCODE"
    exit $LASTEXITCODE
}

$elfPath = Join-Path $debugFolder "Robot_Dog.elf"

if (-not (Test-Path $elfPath)) {
    Write-Error "Build completed, but Robot_Dog.elf was not created."
    exit 1
}

Write-Host ""
Write-Host "BUILD SUCCESSFUL"
Get-Item $elfPath | Select-Object Name, LastWriteTime, Length