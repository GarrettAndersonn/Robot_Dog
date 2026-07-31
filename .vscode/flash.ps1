$ErrorActionPreference = "Stop"

$pluginsRoot = "C:\ST\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins"
$projectRoot = Split-Path $PSScriptRoot -Parent
$elfPath = Join-Path $projectRoot "Debug\Robot_Dog.elf"

if (-not (Test-Path $elfPath)) {
    Write-Error "Robot_Dog.elf does not exist. Build the project first."
    exit 1
}

Write-Host "Finding STM32CubeProgrammer..."

$programmerPath = Get-ChildItem $pluginsRoot `
    -Recurse `
    -Filter "STM32_Programmer_CLI.exe" `
    -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty FullName

if (-not $programmerPath) {
    Write-Error "STM32_Programmer_CLI.exe was not found."
    exit 1
}

Write-Host ""
Write-Host "Programmer:"
Write-Host $programmerPath

Write-Host ""
Write-Host "Firmware:"
Write-Host $elfPath

Write-Host ""
Write-Host "Flashing STM32..."
Write-Host ""

& $programmerPath `
    -c port=SWD `
    -w $elfPath `
    -v `
    -rst

if ($LASTEXITCODE -ne 0) {
    Write-Error "Flashing failed with exit code $LASTEXITCODE"
    exit $LASTEXITCODE
}

Write-Host ""
Write-Host "FLASH SUCCESSFUL"