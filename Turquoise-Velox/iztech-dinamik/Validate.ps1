<#
  Validate.ps1 - Turquoise-Velox IZTECH tam dogrulama betigi
  1) 8m depar + 1m aktif fren 2D fizik & MEBSTART testlerini g++ (-Wall -Wextra -Werror) ile calistirir.
  2) arduino-cli ile Arduino Nano ve Uno icin uyarisiz AVR derlemesi yapar.
#>
param(
  [string]$NativeCompiler = 'g++',
  [string]$ArduinoCli = "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
)

$ErrorActionPreference = 'Stop'
$SketchDir = $PSScriptRoot
$TestSrc = Join-Path $SketchDir 'tests\test_iztech_dinamik.cpp'
$TestExe = Join-Path $env:TEMP 'turquoise_velox_iztech_dinamik_tests.exe'

Write-Host '=== [1/3] Native IZTECH-DINAMIK 8m Dynamic-Vacuum Sprint + 1m Brake Physics & MEBSTART Tests ===' -ForegroundColor Cyan
& $NativeCompiler -std=c++11 -O2 -Wall -Wextra -Werror $TestSrc -o $TestExe
if ($LASTEXITCODE -ne 0) { throw "Native test derlemesi basarisiz ($LASTEXITCODE)" }
& $TestExe
if ($LASTEXITCODE -ne 0) { throw "Native testler basarisiz ($LASTEXITCODE)" }

if (-not (Test-Path $ArduinoCli)) {
  $cmd = Get-Command 'arduino-cli' -ErrorAction SilentlyContinue
  if ($cmd) { $ArduinoCli = $cmd.Source }
  else { throw "arduino-cli bulunamadi: $ArduinoCli" }
}

Write-Host ''
Write-Host '=== [2/3] AVR Build: arduino:avr:nano (Turquoise-Velox Hedef) ===' -ForegroundColor Cyan
& $ArduinoCli compile --fqbn arduino:avr:nano --warnings all $SketchDir
if ($LASTEXITCODE -ne 0) { throw "Nano derlemesi basarisiz ($LASTEXITCODE)" }

Write-Host ''
Write-Host '=== [3/3] AVR Build: arduino:avr:uno ===' -ForegroundColor Cyan
& $ArduinoCli compile --fqbn arduino:avr:uno --warnings all $SketchDir
if ($LASTEXITCODE -ne 0) { throw "Uno derlemesi basarisiz ($LASTEXITCODE)" }

Write-Host ''
Write-Host '=== IZTECH-DINAMIK DOGRULAMA BASARIYLA TAMAMLANDI ===' -ForegroundColor Green
