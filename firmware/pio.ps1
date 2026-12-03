<#
  Compila/grava os firmwares num PlatformIO core SEPARADO (%USERPROFILE%\.pio-esp32-obd).

  Motivo: a plataforma pioarduino 55.x instala o pacote "pioarduino" e outras
  dependências Python dentro do penv do core. No core global (~\.platformio) isso
  pode falhar no Windows (arquivos em uso) e deixar o PlatformIO quebrado.
  Com um core próprio, o seu ~\.platformio não é tocado.

  Uso (PowerShell, dentro de esp32-obd-ble\firmware):
    .\pio.ps1                         # compila obd_ble
    .\pio.ps1 obd_ble upload          # compila e grava
    .\pio.ps1 obd_ble monitor         # monitor serial 115200
    .\pio.ps1 teste_serial upload
    .\pio.ps1 obd_ble upload COM5     # porta específica
#>
param(
  [ValidateSet('obd_ble', 'teste_serial')] [string]$Project = 'obd_ble',
  [ValidateSet('build', 'upload', 'monitor', 'clean')] [string]$Action = 'build',
  [string]$Port
)

$ErrorActionPreference = 'Stop'
$env:PLATFORMIO_CORE_DIR = Join-Path $env:USERPROFILE '.pio-esp32-obd'

$pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\pio.exe'
if (-not (Test-Path $pio)) { $pio = 'pio' }

$dir = Join-Path $PSScriptRoot $Project
$portArgs = @()
if ($Port) { $portArgs = if ($Action -eq 'monitor') { @('--port', $Port) } else { @('--upload-port', $Port) } }

switch ($Action) {
  'build'   { & $pio run -d $dir }
  'upload'  { & $pio run -d $dir -t upload @portArgs }
  'monitor' { & $pio device monitor -d $dir @portArgs }
  'clean'   { & $pio run -d $dir -t clean }
}
exit $LASTEXITCODE
