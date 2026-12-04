# ESP32 OBD-II · cliente web BLE

Versão em HTML/CSS/JS puro do app Android do projeto
[DIY ESP32 CAN Bus OBD-II Scanner with BLE Android App](https://how2electronics.com/diy-esp32-can-bus-obd-ii-scanner-with-ble-android-app/).
Conecta direto na placa pelo **Web Bluetooth**, sem instalar nada.

**Abrir o app:** https://engenharia10.github.io/esp32-obd-ble/ (Chrome no Android ou Chrome/Edge no PC)

## Firmware

O código do ESP32 está em [`firmware/`](firmware/README.md): `obd_ble` é o firmware BLE (V5.1)
do artigo, sem alterações, e `teste_serial` é o sketch de teste pela Serial. Os dois são projetos PlatformIO.
O app depende dos pontos abaixo:

| Item | Valor |
|---|---|
| Nome BLE | `H2E-BMW-OBD` (o filtro aceita qualquer nome iniciado em `H2E` ou que anuncie o serviço NUS) |
| Serviço | Nordic UART `6e400001-b5a3-f393-e0a9-e50e24dcca9e` |
| RX (write) | `6e400002-…`: comandos ASCII, um por escrita, até 95 caracteres |
| TX (notify) | `6e400003-…`: linhas CSV terminadas em `\n` (podem chegar quebradas entre notificações) |

Se você mudar o nome BLE no firmware, ajuste `DEVICE_PREFIX` em `app.js`.

## Como rodar

Web Bluetooth só funciona em **contexto seguro** (https ou `localhost`), no **Chrome ou Edge**
(Android, Windows, macOS, Linux, ChromeOS). Safari e iOS não suportam; no iPhone use o navegador *Bluefy*.

```bash
# na pasta esp32-obd-ble
python -m http.server 8080
# abra http://localhost:8080
```

No celular Android, publique a pasta em qualquer host https (GitHub Pages, Netlify, Vercel)
e abra no Chrome. O botão **Testar sem placa** simula o firmware e permite navegar por todas as telas.

## Telas

| Aba | O que mostra | Comandos usados |
|---|---|---|
| Conectar / Procurando | Busca BLE (seletor do navegador). No modo demo, lista simulada | — |
| Ao vivo | Mostradores de RPM e velocidade, temperaturas, combustível, tensão, carga, MAF… | `START` automático (firmware) |
| Motor | Fuel trims, avanço, pressões, lambda, pedais, torque, tipo de combustível, etanol | — |
| Emissões | Luz de avaria (MIL), monitores de prontidão, EVAP, catalisador, distâncias | (PID 01 → `READINESS`) |
| Falhas | DTCs armazenados (03), pendentes (07) e permanentes (0A), com descrição | `DTC` |
| Freeze | DTC do freeze frame e valores no momento da falha | `FREEZE` |
| Veículo | VIN (país e ano-modelo), PIDs suportados, firmware, perfil, ECUs | `VIN` |
| Barramento | Iniciar/parar, saúde do CAN, perfil, tempo de varredura, avançado, log da placa e envio de comandos | `START` `STOP` `STATUS` `SCAN` `PROFILE` `PERIOD` `GAP` `PIDS` `AUTO` `LOG` `AUDIT` `MODE06` `RESETFAULT` |
| CAN bruto | Monitor de quadros por ID, com bytes alterados destacados | `RAW ON/OFF` `RAW ID` `RAW RATE` `RAW EXCLUDE` |

O firmware é **somente leitura**: apagar códigos (Modo 04) e comandos UDS ficam bloqueados nele.

## Arquivos

- `index.html`: estrutura das telas
- `style.css`: tema escuro âmbar/verde
- `app.js`: Web Bluetooth, parser do protocolo, renderização e simulador (modo demo)
- `dtc-codes.js`: descrições em pt-BR dos DTCs genéricos mais comuns
- `icons/` e `manifest.webmanifest`: favicon (SVG, ICO, PNG) e ícones para instalar na tela inicial
  (no Chrome do Android: menu ⋮ → *Adicionar à tela inicial*)
- `firmware/`: projetos PlatformIO do ESP32-S3 (`obd_ble` e `teste_serial`)

O layout foi testado em larguras de 320 a 430 px e em paisagem (740×360): nada estoura a largura,
o cabeçalho e as abas se ajustam, e os mostradores escalam com o tamanho da tela.
