# Firmware ESP32-S3 (CAN / OBD-II)

Código original do artigo [DIY ESP32 CAN Bus OBD-II Scanner with BLE Android App](https://how2electronics.com/diy-esp32-can-bus-obd-ii-scanner-with-ble-android-app/)
(© How2Electronics), sem alterações. Está organizado em dois projetos PlatformIO:

| Pasta | O que é |
|---|---|
| `obd_ble/` | **Firmware principal** (V5.1): BLE Nordic UART, nome `H2E-BMW-OBD`. É ele que conversa com o app web (`../index.html`) |
| `teste_serial/` | Sketch de teste só pela Serial (115200): lê 20 PIDs a cada 5 s. Use para validar a fiação CAN antes do BLE |

## Hardware

- ESP32-S3 (módulo WROOM) com o controlador CAN (TWAI) interno
- Transceptor SN65HVD233: `D` → GPIO4 (TX), `R` → GPIO5 (RX), `RS` → 10 kΩ ao GND, `LBK` → GND, VCC 3,3 V
- Conector OBD-II: pino 6 CAN-H, pino 14 CAN-L, pino 16 +12 V, pino 4 GND
- CAN 500 kbit/s, IDs de 11 bits. O resistor de terminação de 120 Ω da placa (R9) fica **sem montar**

## Compilar e gravar (PlatformIO)

O firmware BLE precisa do **arduino-esp32 3.3.x**, porque usa a biblioteca BLE com NimBLE.
O core 2.x da plataforma oficial não tem essa API, e o 4.0 reescreveu a biblioteca BLE
(não existe mais `BLEDevice.h`). Por isso o `platformio.ini` fixa a plataforma
**pioarduino 55.03.313**, que traz o core 3.3.13. Os dois projetos compilam nela:

| Projeto | Flash | RAM |
|---|---|---|
| `obd_ble` | 632 KB (20%) | 55 KB (17%) |
| `teste_serial` | 282 KB (9%) | 22 KB (7%) |

> **Importante:** use o script `pio.ps1`. Ele compila num PlatformIO core separado
> (`%USERPROFILE%\.pio-esp32-obd`). A plataforma pioarduino 55.x instala o pacote `pioarduino`
> e outras dependências Python dentro do `penv` do core. No core global (`~\.platformio`)
> essa instalação pode falhar no Windows com "Failed to install Python dependencies into penv"
> e deixar o PlatformIO quebrado.

```powershell
cd esp32-obd-ble\firmware
.\pio.ps1                         # compila obd_ble (a 1ª vez baixa ~1 GB e leva uns 20 min)
.\pio.ps1 obd_ble upload          # compila e grava
.\pio.ps1 obd_ble upload COM5     # porta específica
.\pio.ps1 obd_ble monitor         # log em 115200
.\pio.ps1 teste_serial upload     # sketch de teste da fiação CAN
```

Se o PowerShell bloquear o script: `powershell -ExecutionPolicy Bypass -File .\pio.ps1 ...`.

O `platformio.ini` usa `esp32-s3-devkitc-1` com 4 MB de flash e a partição `huge_app.csv`.
Isso funciona em módulos de 4, 8 ou 16 MB. Se a sua placa tiver PSRAM ou outro tamanho de
flash e você quiser aproveitar, ajuste `board_upload.flash_size`.

**Arduino IDE:** placa "ESP32S3 Dev Module", core ESP32 da Espressif ≥ 3.3, "USB CDC On Boot: Disabled",
partição "Huge APP". Copie o `.ino` para uma pasta com o mesmo nome. Se tiver a biblioteca
*NimBLE-Arduino* separada instalada, remova-a, porque ela conflita com a BLE do core.

## Depois de gravar

1. Ligue a placa no OBD-II com a ignição ligada.
2. Abra o app web e toque em **Conectar** → `H2E-BMW-OBD`. A placa não pede PIN.
3. O firmware envia `INFO`/`HELP` e inicia a varredura sozinho (período padrão de 15 s).

O firmware é somente leitura: bloqueia o Modo 04 (apagar códigos), o Modo 08 e comandos UDS.
