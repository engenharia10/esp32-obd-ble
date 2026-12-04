/*
  ESP32 OBD-II BLE web client
  Talks to the How2Electronics "ESP32-S3 BLE OBD-II" firmware (V5.x) over the
  Nordic UART Service using Web Bluetooth. Line-based CSV protocol:
    DATA,ms,LIVE|FREEZE,PID,ECU,"value","unit"
    PIDRAW / OBD,svc,pid,ecu,part,total,HEX
    BEGIN / END / NOREPLY / DTC / FREEZEDTC / VIN / READINESS / CAP / CAPEND
    STATUS / EVENT / ACK / ERROR / INFO / HELP / PING / RAW
  Commands are single ASCII lines written to RX (max 95 chars).
*/
'use strict';

const NUS_SERVICE = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const NUS_RX = '6e400002-b5a3-f393-e0a9-e50e24dcca9e'; // write  (app -> ESP32)
const NUS_TX = '6e400003-b5a3-f393-e0a9-e50e24dcca9e'; // notify (ESP32 -> app)
const DEVICE_PREFIX = 'H2E';
const LOG_LIMIT = 800;

/* ------------------------------------------------------------------ icons */
const ICONS = {
  gauge: '<path d="M12 14l4-4"/><path d="M3.34 19a10 10 0 1 1 17.32 0"/>',
  engine: '<rect x="3" y="7" width="18" height="10" rx="2"/><path d="M7 11h2M11 11h2M15 11h2M7 14h10"/>',
  drop: '<path d="M12 22a7 7 0 0 0 7-7c0-2-1-3.9-3-5.5s-3.5-4-4-6.5c-.5 2.5-2 4.9-4 6.5C6 11.1 5 13 5 15a7 7 0 0 0 7 7z"/>',
  alert: '<path d="m21.73 18-8-14a2 2 0 0 0-3.48 0l-8 14A2 2 0 0 0 4 21h16a2 2 0 0 0 1.73-3"/><path d="M12 9v4M12 17h.01"/>',
  snow: '<path d="M12 2v20M2 12h20M5 5l14 14M19 5 5 19"/>',
  car: '<path d="M5 17H3v-5l2-5h14l2 5v5h-2"/><path d="M3 12h18"/><circle cx="7.5" cy="17" r="2"/><circle cx="16.5" cy="17" r="2"/>',
  bus: '<rect x="2" y="8" width="20" height="8" rx="4"/><path d="M8 12h8"/>',
  network: '<rect x="9" y="2" width="6" height="6" rx="1"/><rect x="2" y="16" width="6" height="6" rx="1"/><rect x="16" y="16" width="6" height="6" rx="1"/><path d="M5 16v-3h14v3M12 8v5"/>',
  thermo: '<path d="M14 4v10.54a4 4 0 1 1-4 0V4a2 2 0 0 1 4 0Z"/>',
  fuel: '<path d="M12 22a7 7 0 0 0 7-7c0-2-1-3.9-3-5.5s-3.5-4-4-6.5c-.5 2.5-2 4.9-4 6.5C6 11.1 5 13 5 15a7 7 0 0 0 7 7z"/>',
  bolt: '<path d="M13 2 3 14h9l-1 8 10-12h-9z"/>',
  search: '<circle cx="11" cy="11" r="7"/><path d="m21 21-4.3-4.3"/>',
};
function icon(name) {
  return `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">${ICONS[name] || ICONS.engine}</svg>`;
}

/* --------------------------------------------------------------- PID meta */
// tab: gauge | live | power | emis ; min/max drive the small progress bar.
const PID_META = {
  0x0C: { n: 'Rotação do motor', tab: 'gauge', i: 'engine', min: 0, max: 7000 },
  0x0D: { n: 'Velocidade', tab: 'gauge', i: 'car', min: 0, max: 220 },
  // Ao vivo (mesma ordem das telas do app)
  0x05: { n: 'Arrefecimento', tab: 'live', i: 'thermo', min: -40, max: 130 },
  0x5C: { n: 'Temperatura do óleo', tab: 'live', i: 'thermo', min: -40, max: 150 },
  0x2F: { n: 'Nível de combustível', tab: 'live', i: 'fuel', min: 0, max: 100 },
  0x42: { n: 'Tensão do módulo', tab: 'live', i: 'bolt', min: 0, max: 16 },
  0x04: { n: 'Carga do motor', tab: 'live', i: 'gauge', min: 0, max: 100 },
  0x11: { n: 'Borboleta', tab: 'live', i: 'gauge', min: 0, max: 100 },
  0x0A: { n: 'Pressão de combustível', tab: 'live', i: 'fuel', min: 0, max: 765 },
  0x0F: { n: 'Ar de admissão', tab: 'live', i: 'thermo', min: -40, max: 100 },
  0x10: { n: 'Fluxo de ar (MAF)', tab: 'live', i: 'fuel', min: 0, max: 300 },
  0x0B: { n: 'Pressão do coletor', tab: 'live', i: 'fuel', min: 0, max: 255 },
  0x46: { n: 'Ar ambiente', tab: 'live', i: 'thermo', min: -40, max: 60 },
  0x5E: { n: 'Consumo instantâneo', tab: 'live', i: 'fuel', min: 0, max: 30 },
  // Motor
  0x03: { n: 'Sistema de combustível', tab: 'power' },
  0x06: { n: 'Fuel trim curto B1', tab: 'power', min: -100, max: 100 },
  0x07: { n: 'Fuel trim longo B1', tab: 'power', min: -100, max: 100 },
  0x0E: { n: 'Avanço de ignição', tab: 'power', min: -64, max: 64 },
  0x1F: { n: 'Tempo de funcionamento', tab: 'power' },
  0x23: { n: 'Pressão do rail (manométrica)', tab: 'power' },
  0x33: { n: 'Pressão barométrica', tab: 'power' },
  0x43: { n: 'Carga absoluta', tab: 'power', min: 0, max: 100 },
  0x44: { n: 'Razão de equivalência', tab: 'power', min: 0, max: 2 },
  0x47: { n: 'Borboleta B', tab: 'power', min: 0, max: 100 },
  0x49: { n: 'Pedal D', tab: 'power', min: 0, max: 100 },
  0x4A: { n: 'Pedal E', tab: 'power', min: 0, max: 100 },
  0x4B: { n: 'Pedal F', tab: 'power', min: 0, max: 100 },
  0x4C: { n: 'Comando da borboleta', tab: 'power', min: 0, max: 100 },
  0x51: { n: 'Tipo de combustível', tab: 'power' },
  0x52: { n: 'Etanol no combustível', tab: 'power', min: 0, max: 100 },
  0x62: { n: 'Torque do motor', tab: 'power', min: 0, max: 100 },
  0x63: { n: 'Torque de referência', tab: 'power' },
  0x08: { n: 'Fuel trim curto B2', tab: 'power', min: -100, max: 100 },
  0x09: { n: 'Fuel trim longo B2', tab: 'power', min: -100, max: 100 },
  0x22: { n: 'Pressão do rail (relativa)', tab: 'power' },
  0x5D: { n: 'Ponto de injeção', tab: 'power' },
  // Emissões
  0x01: { n: 'MIL e prontidão', tab: 'emis' },
  0x21: { n: 'Distância com MIL', tab: 'emis' },
  0x2E: { n: 'Purga EVAP', tab: 'emis', min: 0, max: 100 },
  0x30: { n: 'Aquecimentos desde limpeza', tab: 'emis' },
  0x31: { n: 'Distância desde limpeza', tab: 'emis' },
  0x3C: { n: 'Catalisador B1S1', tab: 'emis' },
  0x3D: { n: 'Catalisador B2S1', tab: 'emis' },
  0x3E: { n: 'Catalisador B1S2', tab: 'emis' },
  0x3F: { n: 'Catalisador B2S2', tab: 'emis' },
  0x2C: { n: 'EGR comandada', tab: 'emis', min: 0, max: 100 },
  0x2D: { n: 'Erro da EGR', tab: 'emis', min: -100, max: 100 },
  0x4D: { n: 'Tempo com MIL', tab: 'emis' },
  0x4E: { n: 'Tempo desde limpeza', tab: 'emis' },
};
for (let k = 0; k < 8; k++) {
  PID_META[0x24 + k] = { n: `Sonda O2 ${k + 1} (tensão)`, tab: 'power' };
  PID_META[0x34 + k] = { n: `Sonda O2 ${k + 1} (corrente)`, tab: 'power' };
}
// Explicit display order (integer object keys are always iterated in numeric order).
const PID_ORDER = [
  0x05, 0x5C, 0x2F, 0x42, 0x04, 0x11, 0x0A, 0x0F, 0x10, 0x0B, 0x46, 0x5E,
  0x03, 0x06, 0x07, 0x0E, 0x1F, 0x23, 0x33, 0x43, 0x44, 0x47, 0x49, 0x4A, 0x4B, 0x4C, 0x51, 0x52, 0x62, 0x63,
  0x08, 0x09, 0x22, 0x5D, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x3B,
  0x01, 0x21, 0x2E, 0x30, 0x31, 0x3C, 0x3D, 0x3E, 0x3F, 0x2C, 0x2D, 0x4D, 0x4E,
];
const FREEZE_ORDER = [0x04, 0x05, 0x0B, 0x0C, 0x0D, 0x0F, 0x10, 0x11];
const LIVE_DEFAULT = [0x05, 0x5C, 0x2F, 0x42, 0x04, 0x11, 0x0A, 0x0F, 0x10, 0x0B, 0x46];
const FREEZE_NAMES = {
  0x04: 'Carga do motor', 0x05: 'Arrefecimento', 0x0B: 'Pressão do coletor', 0x0C: 'Rotação do motor',
  0x0D: 'Velocidade', 0x0F: 'Ar de admissão', 0x10: 'Fluxo de ar', 0x11: 'Borboleta',
};

const FUEL_TYPES = {
  1: 'Gasolina', 2: 'Metanol', 3: 'Etanol', 4: 'Diesel', 5: 'GLP', 6: 'GNV', 7: 'Propano', 8: 'Elétrico',
  9: 'Bicomb. gasolina', 10: 'Bicomb. metanol', 11: 'Bicomb. etanol', 12: 'Bicomb. GLP', 13: 'Bicomb. GNV',
  14: 'Bicomb. propano', 15: 'Bicomb. elétrico', 16: 'Bicomb. elétr./combustão', 17: 'Híbrido gasolina',
  18: 'Híbrido etanol', 19: 'Híbrido diesel', 20: 'Híbrido elétrico', 21: 'Híbrido elétr./combustão',
  22: 'Híbrido regenerativo', 23: 'Bicomb. diesel',
};
const FUEL_SYSTEM = { 1: 'Malha aberta (frio)', 2: 'Malha fechada', 4: 'Malha aberta (carga)', 8: 'Malha aberta (falha)', 16: 'Malha fechada (falha sensor)' };
const UNITS = { C: '°C', deg: '°', cycles: 'ciclos' };
const TWAI_STATES = ['Parado', 'Rodando', 'Bus-off', 'Recuperando'];
const ERRORS = {
  CAN_BUS_OFF: 'Barramento CAN em BUS-OFF. Verifique fiação/alimentação.',
  CAN_NOT_RUNNING: 'CAN não está rodando. Verifique a ligação no OBD-II.',
  CAN_FAULT: 'Falha no CAN. Use Reset de falha após corrigir.',
  BUS_FAULT_OR_RAW: 'Ocupado: falha no barramento ou monitor CAN ligado.',
  BUS_FAULT: 'Falha no barramento.',
  UNKNOWN_COMMAND: 'Comando desconhecido.',
  VALUE_OUT_OF_RANGE: 'Valor fora da faixa permitida.',
  BAD_PIDS_LIST: 'Lista de PIDs inválida (hex, vírgula, máx. 60).',
  BAD_PID: 'PID inválido.',
  POWER_CYCLE_AND_CHECK_CAN_BUS: 'Desligue/ligue a placa e verifique o CAN.',
  SERVICE_NOT_ALLOWED: 'Serviço não permitido (firmware somente leitura).',
};

/* ------------------------------------------------------------------ state */
const state = {
  ui: 'idle',            // idle | scanning | connected
  connected: false,
  everConnected: false,
  running: false,
  rawOn: false,
  sweep: { idx: 0, used: 0, count: 0, endedAt: 0, active: false },
  dtc: { '03': null, '07': null, '0A': null },
  dtcNoReply: new Set(),
  freezeDtc: [],
  vin: new Map(),
  ecus: new Set(),
  caps: new Map(),
  info: {},
  settings: {},
  raw: new Map(),
  pidRaw: new Map(),
  busy: new Set(),
  logLines: [],
};

let transport = null;
let scanTimers = [];

/* ------------------------------------------------------------- DOM utils */
const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => Array.from(r.querySelectorAll(s));
const hex2 = (n) => n.toString(16).toUpperCase().padStart(2, '0');
function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text != null) e.textContent = text;
  return e;
}
$$('[data-icon]').forEach((n) => { n.innerHTML = icon(n.dataset.icon); });

let toastTimer = 0;
function toast(msg, isErr = false) {
  const t = $('#toast');
  t.textContent = msg;
  t.classList.toggle('err', isErr);
  t.classList.add('show');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.remove('show'), 3200);
}

/* ------------------------------------------------------------- UI states */
function setUi(ui) {
  state.ui = ui;
  const dot = $('#statusDot');
  const txt = $('#statusText');
  const btn = $('#btnHeader');
  const onLanding = ui === 'idle' && !state.everConnected;
  $('#landing').hidden = !onLanding;
  btn.hidden = onLanding; // a tela inicial já tem o botão grande "Conectar"
  $('#scan').hidden = ui !== 'scanning';
  $('#app').hidden = !(ui === 'connected' || (ui === 'idle' && state.everConnected));
  if (ui === 'scanning') {
    dot.className = 'dot busy'; txt.textContent = 'Procurando';
    btn.textContent = 'Cancelar'; btn.className = 'btn ghost';
  } else if (ui === 'connected') {
    dot.className = 'dot ok'; txt.textContent = transport && transport.kind === 'demo' ? 'Conectado (demo)' : 'Conectado';
    btn.textContent = 'Desconectar'; btn.className = 'btn ghost';
  } else {
    dot.className = 'dot' + (state.everConnected ? ' err' : ''); txt.textContent = state.everConnected ? 'Desconectado' : 'Pronto';
    btn.textContent = 'Conectar'; btn.className = 'btn primary';
  }
}

/* ------------------------------------------------------------ scan screen */
function signalSvg(rssi) {
  const lit = rssi > -60 ? 4 : rssi > -75 ? 3 : rssi > -88 ? 2 : 1;
  return '<svg class="sig" viewBox="0 0 22 18">' + [0, 1, 2, 3].map((i) =>
    `<rect x="${i * 6}" y="${14 - i * 4}" width="4" height="${4 + i * 4}" rx="1" class="${i < lit ? 'on' : ''}"/>`).join('') + '</svg>';
}

function deviceRow({ name, rssi, board }, onClick) {
  const b = el('button', 'device' + (board ? ' board' : ''));
  b.innerHTML = signalSvg(rssi);
  const info = el('div', 'info');
  const nm = el('div', 'name', name);
  if (board) nm.append(el('span', 'tagb', 'PLACA'));
  info.append(nm, el('div', 'addr'));
  b.append(info, el('span', 'rssi', String(rssi)));
  b.addEventListener('click', onClick);
  return b;
}

function clearScanTimers() { scanTimers.forEach(clearTimeout); scanTimers = []; }

function showDemoScan() {
  setUi('scanning');
  $('#scanSub').textContent = 'Os dispositivos aparecem conforme respondem. Toque em um para conectar.';
  const list = $('#deviceList');
  list.replaceChildren();
  const fake = [
    { name: 'H2E-BMW-OBD (simulado)', rssi: -48, board: true },
    { name: 'BT7814', rssi: -55 },
    { name: 'Dispositivo desconhecido', rssi: -86 },
    { name: 'Dispositivo desconhecido', rssi: -91 },
    { name: 'Dispositivo desconhecido', rssi: -94 },
  ];
  clearScanTimers();
  fake.forEach((d, i) => {
    scanTimers.push(setTimeout(() => {
      list.append(deviceRow(d, () => {
        if (!d.board) { toast('Não é uma placa OBD compatível.', true); return; }
        clearScanTimers();
        startDemo();
      }));
    }, 350 + i * 380));
  });
}

function cancelScan() {
  clearScanTimers();
  setUi('idle');
}

/* --------------------------------------------------------------- transport */
async function connectBle() {
  if (!navigator.bluetooth) {
    toast('Este navegador não tem Web Bluetooth. Use Chrome/Edge via https ou localhost.', true);
    return;
  }
  setUi('scanning');
  $('#scanSub').textContent = 'Escolha a placa na janela de Bluetooth do navegador.';
  const list = $('#deviceList');
  list.replaceChildren(el('div', 'device-hint', `Procure por ${DEVICE_PREFIX}-BMW-OBD e toque em Parear. A placa não pede PIN.`));
  try {
    const device = await navigator.bluetooth.requestDevice({
      filters: [{ namePrefix: DEVICE_PREFIX }, { services: [NUS_SERVICE] }],
      optionalServices: [NUS_SERVICE],
    });
    if (state.ui !== 'scanning') return; // cancelled meanwhile
    list.replaceChildren(deviceRow({ name: device.name || 'ESP32', rssi: -50, board: true }, () => {}));
    $('#scanSub').textContent = 'Conectando…';
    device.addEventListener('gattserverdisconnected', onDisconnected);
    const server = await device.gatt.connect();
    const svc = await server.getPrimaryService(NUS_SERVICE);
    const rx = await svc.getCharacteristic(NUS_RX);
    const tx = await svc.getCharacteristic(NUS_TX);
    const decoder = new TextDecoder();
    tx.addEventListener('characteristicvaluechanged', (e) => feed(decoder.decode(e.target.value, { stream: true })));
    await tx.startNotifications(); // firmware only talks after TX is subscribed

    const enc = new TextEncoder();
    let chain = Promise.resolve();
    transport = {
      kind: 'ble',
      name: device.name || 'ESP32',
      send(cmd) {
        // GATT writes must not overlap: serialise them.
        chain = chain
          .then(() => (rx.writeValueWithResponse ? rx.writeValueWithResponse(enc.encode(cmd)) : rx.writeValue(enc.encode(cmd))))
          .catch((err) => sysLog('Falha ao enviar: ' + err.message));
        return chain;
      },
      disconnect() { if (device.gatt.connected) device.gatt.disconnect(); },
    };
    onConnected();
  } catch (err) {
    if (state.ui === 'scanning') setUi('idle');
    if (err && err.name === 'NotFoundError') return; // user closed the chooser
    toast('Não conectou: ' + (err && err.message ? err.message : err), true);
  }
}

function startDemo() {
  transport = createDemo();
  onConnected();
}

function onConnected() {
  state.connected = true;
  state.everConnected = true;
  lineBuf = '';
  setUi('connected');
  updateRunButtons();
  sysLog(`Conectado a ${transport.name}`);
  // Firmware already sends INFO + HELP and auto-starts on subscribe.
  setTimeout(() => send('STATUS'), 700);
  requestWakeLock();
}

function onDisconnected() {
  state.connected = false;
  state.running = false;
  state.rawOn = false;
  state.busy.clear();
  transport = null;
  setUi('idle');
  updateRunButtons();
  updateRawButton();
  refreshBusy();
  sysLog('Desconectado');
  toast('Desconectado da placa.');
  releaseWakeLock();
}

function disconnect() {
  if (!transport) return;
  const t = transport;
  t.disconnect();
  if (t.kind === 'demo') onDisconnected();
}

function send(cmd, busyOp) {
  if (!transport) { toast('Não conectado.', true); return; }
  cmd = cmd.trim().slice(0, 95);
  if (!cmd) return;
  logLine('> ' + cmd, 'OUT');
  if (busyOp) { state.busy.add(busyOp); refreshBusy(); }
  transport.send(cmd);
}

/* ------------------------------------------------------------ line parser */
let lineBuf = '';
function feed(chunk) {
  lineBuf += chunk;
  let i;
  while ((i = lineBuf.indexOf('\n')) >= 0) {
    const line = lineBuf.slice(0, i).replace(/\r$/, '');
    lineBuf = lineBuf.slice(i + 1);
    if (line) handleLine(line);
  }
  if (lineBuf.length > 4096) lineBuf = '';
}

// CSV split that respects "quoted, values" (DATA value can contain commas).
function splitCsv(line) {
  const out = [];
  let cur = '';
  let q = false;
  for (const ch of line) {
    if (q) { if (ch === '"') q = false; else cur += ch; }
    else if (ch === '"') q = true;
    else if (ch === ',') { out.push(cur); cur = ''; }
    else cur += ch;
  }
  out.push(cur);
  return out;
}

function handleLine(line) {
  const f = splitCsv(line);
  const type = f[0];
  if (type !== 'RAW') logLine(line, type);
  switch (type) {
    case 'DATA': return onData(f);
    case 'PIDRAW': return onPidRaw(f);
    case 'NOREPLY': return onNoReply(f);
    case 'BEGIN': return onBegin(f);
    case 'END': return onEnd(f);
    case 'DTC': return onDtc(f);
    case 'FREEZEDTC': return onFreezeDtc(f);
    case 'VIN': return onVin(f);
    case 'READINESS': return onReadiness(f);
    case 'CAP': return onCap(f);
    case 'CAPEND': return onCapEnd(f);
    case 'STATUS': return onStatus(f);
    case 'EVENT': return onEvent(f);
    case 'ACK': return onAck(f);
    case 'ERROR': return onError(f);
    case 'INFO': return onInfo(f);
    case 'RAW': return onRaw(f);
    case 'PING': return toast('PONG · placa ligada há ' + fmtUptime(+f[2]));
    default: return undefined;
  }
}

/* ------------------------------------------------------------- handlers */
function onData(f) {
  // DATA,ms,LIVE|FREEZE,PID,ECU,"value","unit"
  const pid = parseInt(f[3], 16);
  if (Number.isNaN(pid)) return;
  const rec = { value: f[5] ?? '', unit: UNITS[f[6]] ?? f[6] ?? '', ecu: f[4] };
  addEcu(f[4]);
  if (f[2] === 'FREEZE') {
    $('#freezeNote').hidden = true;
    renderCard($('#grid-freeze'), 'fz', pid, rec, FREEZE_NAMES[pid]);
    return;
  }
  if (state.sweep.active) state.sweep.count++;
  if (pid === 0x0C) setGauge('#gRpm', rec.value);
  else if (pid === 0x0D) setGauge('#gSpeed', rec.value);
  const meta = PID_META[pid];
  const tab = meta ? meta.tab : 'other';
  if (tab === 'gauge') return;
  if (tab === 'other') $('#otherTitle').hidden = false;
  renderCard($('#grid-' + tab), 'pid', pid, rec);
}

function onPidRaw(f) {
  // PIDRAW,svc,pid,ecu,part,total,HEX -> PID without a decoder in the firmware
  const key = f[1] + f[2] + f[3];
  const entry = state.pidRaw.get(key) || { parts: [] };
  entry.parts[+f[4]] = f[6] || '';
  state.pidRaw.set(key, entry);
  if (entry.parts.filter((p) => p != null).length < +f[5]) return;
  state.pidRaw.delete(key);
  const hex = entry.parts.join('').replace(/(..)(?!$)/g, '$1 ');
  onData(['DATA', '0', f[1] === '02' ? 'FREEZE' : 'LIVE', f[2], f[3], hex, 'hex']);
}

function onNoReply(f) {
  if (f[1] === 'LIVE') {
    const pid = parseInt(f[2], 16);
    const meta = PID_META[pid];
    if (meta && meta.tab !== 'gauge') renderCard($('#grid-' + meta.tab), 'pid', pid, { value: '—', unit: '', ecu: '—' });
  } else if (f[1] === 'DTC') {
    state.dtcNoReply.add(f[2]);
  }
}

function onBegin(f) {
  if (f[1] === 'LIVE') {
    state.sweep.active = true;
    state.sweep.idx = +f[2];
    state.sweep.count = 0;
    renderSweep();
  } else if (f[1] === 'DTC') {
    state.dtc[f[2]] = [];
    state.dtcNoReply.delete(f[2]);
    renderDtc();
  }
}

function onEnd(f) {
  if (f[1] === 'LIVE') {
    state.sweep.active = false;
    state.sweep.used = +f[3];
    state.sweep.endedAt = Date.now();
    renderSweep();
  } else if (f[1] === 'DTC') {
    renderDtc();
  } else if (f[1] === 'AUDIT') {
    toast(`Auditoria concluída: ${f[2]} PIDs consultados.`);
  } else if (f[1] === 'MODE06') {
    toast(`Modo 06: ${f[2]} monitores lidos (veja o log).`);
  } else if (f[1] === 'READ') {
    toast(`Leitura concluída: ${f[3]} resposta(s) positiva(s).`);
  }
}

function onDtc(f) {
  const svc = f[1];
  if (!state.dtc[svc]) state.dtc[svc] = [];
  state.dtc[svc].push({ ecu: f[2], code: f[3] });
  addEcu(f[2]);
  renderDtc();
}

function onFreezeDtc(f) {
  state.freezeDtc.push({ ecu: f[1], code: f[2] });
  const box = $('#freezeDtc');
  box.replaceChildren(...state.freezeDtc.map(({ ecu, code }) => el('div', null, `${code} · ECU ${ecu}`)));
}

function onVin(f) {
  state.vin.set(f[1], f[2]);
  addEcu(f[1]);
  renderVin();
}

function onReadiness(f) {
  // READINESS,ecu,mil,dtcCount,B,C,D
  const mil = f[2] === '1';
  const count = +f[3];
  const B = parseInt(f[4], 16), C = parseInt(f[5], 16), D = parseInt(f[6], 16);
  const compression = (B & 0x08) !== 0;
  const card = $('#milCard');
  card.classList.toggle('on', mil);
  card.classList.toggle('off', !mil);
  $('#milLabel').textContent = mil ? 'Luz de avaria acesa' : 'Luz de avaria apagada';
  $('#milText').textContent = `Ignição por ${compression ? 'compressão' : 'centelha'} · ${count} código(s) de emissões armazenado(s) · ECU ${f[1]}`;

  const rows = [];
  ['Falha de ignição', 'Sistema de combustível', 'Componentes'].forEach((name, k) => rows.push([name, (B >> k) & 1, (B >> (k + 4)) & 1]));
  const spark = ['Catalisador', 'Catalisador aquecido', 'Sistema EVAP', 'Ar secundário', 'Gás do A/C', 'Sonda de oxigênio', 'Aquecedor da sonda', 'EGR / VVT'];
  const diesel = ['Catalisador NMHC', 'NOx / SCR', 'Pressão do turbo', 'Sensor de gás de escape', 'Filtro de partículas', 'EGR / VVT'];
  (compression ? diesel : spark).forEach((name, k) => rows.push([name, (C >> k) & 1, (D >> k) & 1]));

  $('#readinessList').replaceChildren(...rows.map(([name, exists, incomplete]) => {
    const r = el('div', 'kvrow');
    r.append(el('span', null, name), el('b', !exists ? 'na' : incomplete ? 'warn' : 'ok', !exists ? 'N/A' : incomplete ? 'Não pronto' : 'Pronto'));
    return r;
  }));
}

function onCap(f) {
  const ecu = f[1];
  const base = parseInt(f[2], 16);
  const bits = parseInt(f[3], 16) >>> 0;
  addEcu(ecu);
  if (!state.caps.has(ecu) || base === 0) state.caps.set(ecu, new Set());
  const set = state.caps.get(ecu);
  for (let k = 0; k < 32; k++) {
    const pid = base + k + 1;
    if ((bits >>> (31 - k)) & 1 && pid % 0x20 !== 0) set.add(pid);
  }
}

function onCapEnd(f) {
  const all = new Set();
  state.caps.forEach((s) => s.forEach((p) => all.add(p)));
  $('#capCount').textContent = f[1];
  $('#capChips').replaceChildren(...[...all].sort((a, b) => a - b).map((p) => {
    const t = el('span', 'tag', hex2(p));
    t.title = PID_META[p] ? PID_META[p].n : 'PID não listado';
    return t;
  }));
}

function onStatus(f) {
  const set = (id, v, cls) => { const e = $(id); e.textContent = v; e.className = cls || ''; };
  if (f[1] && f[1].startsWith('can=')) {
    $('#busTitle').textContent = 'CAN desligado';
    set('#bState', 'Desligado', 'bad');
    return;
  }
  // STATUS,ms,state,busErr,txFailed,rxMissed,rxOverrun,txErr,rxErr,running,period,faultStop,outDrops
  state.running = f[9] === '1';
  const fault = f[11] === '1';
  const st = +f[2];
  $('#busTitle').textContent = fault ? 'Parado por falha' : state.running ? 'Rodando' : 'Pausado';
  set('#bPolling', state.running ? 'Rodando' : 'Pausado');
  set('#bPeriod', `${Math.round(+f[10] / 1000)}s`);
  set('#bState', TWAI_STATES[st] ?? String(st), st === 1 ? '' : 'bad');
  set('#bBusErr', f[3], +f[3] ? 'bad' : '');
  set('#bTxFail', f[4], +f[4] ? 'bad' : '');
  set('#bRxMiss', String(+f[5] + +f[6]));
  set('#bErrCnt', `${f[7]} / ${f[8]}`);
  set('#bDrops', f[12]);
  set('#bFault', fault ? 'Sim' : 'Não', fault ? 'bad' : '');
  state.settings.period = f[10];
  markChips();
  updateRunButtons();
}

function onEvent(f) {
  if (f[1] === 'RAW_STATS') {
    $('#rawStats').textContent = `Quadros vistos: ${f[2]} · suprimidos (taxa/filtro): ${f[3]} · descartes BLE: ${f[4]}`;
  }
}

function onAck(f) {
  const op = f[1];
  const ok = f[2] === 'OK';
  state.busy.delete(op);
  refreshBusy();
  if (op === 'START' && ok) state.running = true;
  if (op === 'STOP' || op === 'RAW_ON' || op === 'RAW_OFF') state.running = false;
  if (op === 'RAW_ON') state.rawOn = true;
  if (op === 'RAW_OFF' || op === 'STOP') state.rawOn = false;
  updateRunButtons();
  updateRawButton();
  const labels = {
    START: 'Varredura iniciada', STOP: 'Varredura parada', SCAN: 'PIDs reescaneados', AUDIT: 'Auditoria concluída',
    FREEZE: 'Freeze frame lido', MODE06: 'Modo 06 lido', RAW_ON: 'Monitor CAN ligado', RAW_OFF: 'Monitor CAN desligado',
    RESETFAULT: 'Falha resetada', PERIOD: 'Tempo de varredura salvo', PROFILE: 'Perfil salvo', PIDS: 'Lista de PIDs salva',
  };
  if (op === 'VIN') { if (!state.vin.size) toast('Nenhuma ECU retornou o VIN.', true); return; }
  if (op === 'DTC') {
    const n = ['03', '07', '0A'].reduce((a, s) => a + (state.dtc[s] ? state.dtc[s].length : 0), 0);
    toast(n ? `${n} código(s) encontrado(s).` : 'Nenhum código de falha.');
    return;
  }
  if (labels[op]) toast(labels[op] + (ok ? '' : ' (falhou)'), !ok);
}

function onError(f) {
  const code = f[1];
  state.busy.clear();
  refreshBusy();
  if (code === 'NRC') { toast(`ECU ${f[3]} recusou o serviço ${f[2]} (NRC 0x${f[4]}).`, true); return; }
  if (code === 'CAN_BUS_OFF' || code === 'CAN_NOT_RUNNING') { state.running = false; updateRunButtons(); }
  toast(ERRORS[code] || 'Erro: ' + f.slice(1).join(' '), true);
}

function onInfo(f) {
  if (/^\d+$/.test(f[1])) {
    // INFO,5,BMW_X1_BLE,5.1,500000,GPIO4,GPIO5,NUS,READ_ONLY
    $('#fwText').textContent = `${f[2]} ${f[3]} · ${f[4]} bit/s`;
  } else if (f[1] === 'SETTINGS') {
    const s = {};
    f.slice(2).forEach((kvp) => { const [k, v] = kvp.split('='); s[k] = v; });
    Object.assign(state.settings, s);
    $('#profileText').textContent = ['FAST', 'FULL', 'CUSTOM'][+s.profile] ?? '—';
    const form = $('#advForm');
    if (s.gap) form.gap.value = s.gap;
    if (s.auto != null) form.auto.checked = s.auto === '1';
    if (s.mirrorlog != null) form.log.checked = s.mirrorlog === '1';
    if (s.rawrate) $('#rawRate').value = s.rawrate;
    if (s.exclude130 != null) $('#rawEx130').checked = s.exclude130 === '1';
    markChips();
  }
}

/* -------------------------------------------------------------- renderers */
function displayValue(pid, raw) {
  if (raw === '—') return { text: '—', dash: true, isText: false };
  if (pid === 0x51) {
    const m = /0x([0-9A-F]{2})/i.exec(raw);
    if (m) return { text: FUEL_TYPES[parseInt(m[1], 16)] || raw, isText: true };
  }
  if (pid === 0x03) {
    const m = /1=0x([0-9A-F]{2}).*2=0x([0-9A-F]{2})/i.exec(raw);
    if (m) {
      const a = FUEL_SYSTEM[parseInt(m[1], 16)] ?? '0x' + m[1];
      const b = parseInt(m[2], 16);
      return { text: b ? `${a} · S2: ${FUEL_SYSTEM[b] ?? '0x' + m[2]}` : a, isText: true };
    }
  }
  if ((pid >= 0x24 && pid <= 0x2B) || (pid >= 0x34 && pid <= 0x3B)) {
    const m = /lambda=([\d.]+), sensor=([-\d.]+) (\w+)/.exec(raw);
    if (m) return { text: `λ ${m[1]} · ${m[2]} ${m[3]}`, isText: true };
  }
  const num = Number(raw);
  if (raw !== '' && Number.isFinite(num)) return { text: raw, num, isText: false };
  return { text: raw, isText: true };
}

function renderCard(grid, prefix, pid, rec, nameOverride) {
  const id = `${prefix}-${hex2(pid)}`;
  let card = document.getElementById(id);
  const meta = PID_META[pid] || { n: `PID 0x${hex2(pid)}` };
  if (!card) {
    card = el('article', 'card');
    card.id = id;
    const idx = (prefix === 'fz' ? FREEZE_ORDER : PID_ORDER).indexOf(pid);
    card.style.order = String(idx < 0 ? 1000 + pid : idx);
    const h = el('header');
    const ic = el('span', 'ic');
    ic.innerHTML = icon(meta.i || 'engine');
    h.append(ic, el('span', 'name', nameOverride || meta.n));
    const val = el('div', 'val');
    val.append(el('span', 'num'));
    const ft = el('footer');
    const bar = el('span', 'bar');
    bar.append(el('i'));
    ft.append(el('span', 'unit'), bar);
    card.append(h, val, ft);
    grid.append(card);
  }
  const d = displayValue(pid, rec.value);
  const num = card.querySelector('.num');
  if (num.textContent !== d.text) {
    num.textContent = d.text;
    if (!d.dash) {
      card.classList.remove('flash');
      void card.offsetWidth; // restart the animation
      card.classList.add('flash');
    }
  }
  num.classList.toggle('text', d.isText);
  num.classList.toggle('dash', !!d.dash);
  card.querySelector('.unit').textContent = d.isText && rec.unit !== 'hex' ? '' : rec.unit;
  const bar = card.querySelector('.bar');
  const hasBar = !d.isText && !d.dash && meta.min != null;
  bar.hidden = !hasBar;
  if (hasBar) {
    const pct = Math.max(0, Math.min(100, ((d.num - meta.min) / (meta.max - meta.min)) * 100));
    bar.firstChild.style.width = pct.toFixed(1) + '%';
  }
  card.title = `PID 0x${hex2(pid)} · ECU ${rec.ecu}`;
}

function setGauge(sel, value) {
  const g = $(sel);
  const v = Number(value);
  if (!Number.isFinite(v)) return;
  const pct = Math.max(0, Math.min(100, (v / +g.dataset.max) * 100));
  // Keep a small visible stub at 0, like the original app.
  g.querySelector('.fill').style.strokeDashoffset = String(100 - Math.max(pct, 4));
  g.querySelector('.g-val').textContent = String(Math.round(v));
  if (g.dataset.red) g.classList.toggle('red', v >= +g.dataset.red);
}

function renderSweep() {
  const s = state.sweep;
  const info = $('#sweepInfo');
  if (s.active) { info.textContent = `Varredura ${s.idx} · lendo… ${s.count} valores`; return; }
  if (!s.endedAt) return;
  const ago = Math.round((Date.now() - s.endedAt) / 1000);
  info.textContent = `Varredura ${s.idx} · ${s.used} valores · há ${ago}s`;
}
setInterval(renderSweep, 1000);

function updateRunButtons() {
  $('#btnStart').classList.toggle('on', state.running);
  $('#btnStop').classList.toggle('on', state.connected && !state.running);
  $('#btnStart').disabled = !state.connected;
  $('#btnStop').disabled = !state.connected;
}

function updateRawButton() {
  const b = $('#btnRaw');
  b.textContent = state.rawOn ? 'Parar monitor' : 'Iniciar monitor';
  b.classList.toggle('primary', !state.rawOn);
  b.classList.toggle('ghost', state.rawOn);
}

function markChips() {
  const prof = ['FAST', 'FULL', 'CUSTOM'][+state.settings.profile];
  $$('#profileChips .chip').forEach((c) => c.classList.toggle('on', c.dataset.profile === prof));
  $$('#periodChips .chip').forEach((c) => c.classList.toggle('on', c.dataset.period === String(state.settings.period)));
}

function refreshBusy() {
  $$('[data-busy-op]').forEach((b) => {
    const busy = state.busy.has(b.dataset.busyOp);
    b.classList.toggle('loading', busy);
    b.disabled = busy;
  });
}

function renderDtc() {
  let total = 0;
  $$('.dtc-group').forEach((g) => {
    const svc = g.dataset.svc;
    const list = g.querySelector('.dtc-list');
    const codes = state.dtc[svc] || [];
    total += codes.length;
    if (!codes.length) {
      const msg = state.dtcNoReply.has(svc) ? 'Sem resposta (serviço não suportado ou ECU dormindo)' : 'Nenhum informado';
      list.replaceChildren(el('div', 'sheet empty', msg));
      return;
    }
    list.replaceChildren(...codes.map(({ ecu, code }) => {
      const c = el('div', 'dtc-card');
      const left = el('div');
      left.append(el('div', 'code', code), el('div', 'desc', describeDtc(code)), el('div', 'where', `ECU ${ecu}`));
      const a = el('a');
      a.href = 'https://www.google.com/search?q=' + encodeURIComponent(code + ' OBD2');
      a.target = '_blank';
      a.rel = 'noopener';
      a.title = 'Pesquisar código';
      a.innerHTML = icon('search');
      c.append(left, a);
      return c;
    }));
  });
  const badge = $('#dtcBadge');
  badge.hidden = total === 0;
  badge.textContent = String(total);
}

const VIN_COUNTRY = [
  [/^9[A-E3-9]/, 'Brasil'], [/^8[A-E]/, 'Argentina'], [/^[1-5]/, 'América do Norte'], [/^W/, 'Alemanha'], [/^J/, 'Japão'],
  [/^K[L-R]/, 'Coreia do Sul'], [/^L/, 'China'], [/^S[A-M]/, 'Reino Unido'], [/^V[F-R]/, 'França'], [/^V[S-W]/, 'Espanha'],
  [/^Z/, 'Itália'], [/^Y[S-W]/, 'Suécia'], [/^T[J-P]/, 'Rep. Tcheca'], [/^MA/, 'Índia'],
];
const VIN_YEARS = 'ABCDEFGHJKLMNPRSTVWXY123456789';
function renderVin() {
  const [ecu, vin] = [...state.vin.entries()][0] || [];
  if (!vin) return;
  $('#vinText').textContent = vin;
  const meta = [`ECU ${ecu}`];
  const c = VIN_COUNTRY.find(([re]) => re.test(vin));
  if (c) meta.push(c[1]);
  if (vin.length === 17) {
    const yi = VIN_YEARS.indexOf(vin[9]);
    if (yi >= 0) meta.push(`ano-modelo ${/[A-Z]/.test(vin[6]) ? 2010 + yi : 1980 + yi}`);
  }
  $('#vinMeta').textContent = meta.join(' · ');
}

function addEcu(ecu) {
  if (!ecu || ecu === '—' || state.ecus.has(ecu)) return;
  state.ecus.add(ecu);
  $('#ecuText').textContent = [...state.ecus].sort().join(', ');
}

/* ---------------------------------------------------------------- raw CAN */
let rawDirty = false;
function onRaw(f) {
  // RAW,ms,ID,S|E,dlc,HEX
  const id = f[2];
  const ms = +f[1];
  const r = state.raw.get(id) || { id, count: 0, data: '', prev: '', last: 0, dt: 0 };
  r.ext = f[3] === 'E';
  r.dlc = f[4];
  r.prev = r.data;
  r.data = f[5] || '';
  r.dt = r.last ? ms - r.last : 0;
  r.last = ms;
  r.count++;
  state.raw.set(id, r);
  if (!rawDirty) { rawDirty = true; requestAnimationFrame(renderRaw); }
}

function renderRaw() {
  rawDirty = false;
  if (!$('[data-panel="can"]').classList.contains('active')) return;
  const rows = [...state.raw.values()].sort((a, b) => parseInt(a.id, 16) - parseInt(b.id, 16));
  $('#rawBody').replaceChildren(...rows.map((r) => {
    const tr = el('tr');
    const data = el('td');
    for (let i = 0; i < r.data.length; i += 2) {
      const b = r.data.slice(i, i + 2);
      data.append(el('span', 'b' + (r.prev && r.prev.slice(i, i + 2) !== b ? ' chg' : ''), b), ' ');
    }
    tr.append(
      el('td', null, '0x' + r.id.padStart(r.ext ? 8 : 3, '0')),
      el('td', null, r.ext ? '29-bit' : '11-bit'),
      el('td', null, r.dlc),
      data,
      el('td', null, String(r.count)),
      el('td', null, r.dt ? r.dt + ' ms' : '—'),
    );
    return tr;
  }));
}

/* -------------------------------------------------------------- board log */
function logLine(text, kind) {
  const ts = new Date();
  const stamp = ts.toLocaleTimeString('pt-BR', { hour12: false }) + '.' + String(ts.getMilliseconds()).padStart(3, '0');
  state.logLines.push(`${stamp} ${text}`);
  if (state.logLines.length > 20000) state.logLines.splice(0, 5000);
  const log = $('#log');
  log.prepend(el('div', 'k-' + (kind || 'HUMAN'), text)); // newest first, like the app
  while (log.childElementCount > LOG_LIMIT) log.lastChild.remove();
}
const sysLog = (t) => logLine('· ' + t, 'SYS');

function fmtUptime(ms) {
  if (!Number.isFinite(ms)) return '—';
  const s = Math.floor(ms / 1000);
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  return h ? `${h}h ${m}min` : m ? `${m}min ${s % 60}s` : `${s}s`;
}

/* --------------------------------------------------------------- wake lock */
let wakeLock = null;
async function requestWakeLock() {
  try { if ('wakeLock' in navigator) wakeLock = await navigator.wakeLock.request('screen'); } catch { /* optional */ }
}
function releaseWakeLock() { if (wakeLock) { wakeLock.release().catch(() => {}); wakeLock = null; } }
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible' && state.connected && !wakeLock) requestWakeLock();
});

/* ------------------------------------------------------------------ wiring */
$('#btnHeader').addEventListener('click', () => {
  if (state.ui === 'scanning') cancelScan();
  else if (state.ui === 'connected') disconnect();
  else connectBle();
});
$('#btnConnect').addEventListener('click', connectBle);
$('#btnDemo').addEventListener('click', showDemoScan);
if (!navigator.bluetooth) {
  $('#bleHint').textContent = 'Este navegador não tem Web Bluetooth. Use Chrome ou Edge (Android, Windows, macOS) via https ou localhost.';
}

$('#tabs').addEventListener('click', (e) => {
  const b = e.target.closest('.tab');
  if (!b) return;
  $$('.tab').forEach((t) => t.classList.toggle('active', t === b));
  $$('.panel').forEach((p) => p.classList.toggle('active', p.dataset.panel === b.dataset.tab));
  b.scrollIntoView({ block: 'nearest', inline: 'center', behavior: 'smooth' });
  if (b.dataset.tab === 'can') renderRaw();
});

$('#btnStart').addEventListener('click', () => send('START'));
$('#btnStop').addEventListener('click', () => send('STOP'));
$('#btnDtc').addEventListener('click', () => send('DTC', 'DTC'));
$('#btnFreeze').addEventListener('click', () => {
  state.freezeDtc = [];
  $('#freezeDtc').replaceChildren(el('span', 'big-text', 'Nenhum código de freeze frame ainda'));
  $('#grid-freeze').replaceChildren();
  send('FREEZE', 'FREEZE');
});
$('#btnVin').addEventListener('click', () => { state.vin.clear(); send('VIN', 'VIN'); });
$$('[data-cmd]').forEach((b) => b.addEventListener('click', () => send(b.dataset.cmd, b.dataset.busyOp)));

$('#profileChips').addEventListener('click', (e) => {
  const c = e.target.closest('[data-profile]');
  if (!c) return;
  if (c.dataset.profile === 'CUSTOM') {
    const csv = $('#advForm').pids.value.toUpperCase().replace(/0X/g, '').replace(/\s+/g, '');
    if (!/^[0-9A-F]{1,2}(,[0-9A-F]{1,2})*$/.test(csv)) {
      toast('Informe os PIDs personalizados em Avançado (hex, vírgula).', true);
      $('details.more.sheet').open = true;
      return;
    }
    send(`PIDS ${csv}`); // also switches the firmware to CUSTOM
    state.settings.profile = '2';
  } else {
    send(`PROFILE ${c.dataset.profile}`);
    state.settings.profile = c.dataset.profile === 'FAST' ? '0' : '1';
  }
  $('#profileText').textContent = c.dataset.profile;
  markChips();
});
$('#periodChips').addEventListener('click', (e) => {
  const c = e.target.closest('[data-period]');
  if (!c) return;
  send(`PERIOD ${c.dataset.period}`);
  state.settings.period = c.dataset.period;
  $('#bPeriod').textContent = `${+c.dataset.period / 1000}s`;
  markChips();
});
$('#advForm').addEventListener('submit', (e) => {
  e.preventDefault();
  const f = e.target;
  const gap = +f.gap.value;
  if (gap < 75 || gap > 350) { toast('Intervalo deve ficar entre 75 e 350 ms.', true); return; }
  send(`GAP ${gap}`);
  send(`AUTO ${f.auto.checked ? 'ON' : 'OFF'}`);
  send(`LOG ${f.log.checked ? 'ON' : 'OFF'}`);
  toast('Ajustes enviados à placa.');
});

$('#btnRaw').addEventListener('click', () => {
  if (state.rawOn) { send('RAW OFF'); return; }
  const id = ($('#rawId').value.trim().toUpperCase() || 'ALL').replace(/^0X/, '');
  send(`RAW ID ${id}`);
  send(`RAW RATE ${$('#rawRate').value}`);
  send(`RAW EXCLUDE ${$('#rawEx130').checked ? '130' : 'OFF'}`);
  send('RAW ON');
});
$('#rawRate').addEventListener('change', (e) => { if (state.connected) send(`RAW RATE ${e.target.value}`); });
$('#rawEx130').addEventListener('change', (e) => { if (state.connected) send(`RAW EXCLUDE ${e.target.checked ? '130' : 'OFF'}`); });
$('#btnRawClear').addEventListener('click', () => { state.raw.clear(); renderRaw(); });

$('#btnLogClear').addEventListener('click', () => { $('#log').replaceChildren(); state.logLines = []; });
$('#btnExport').addEventListener('click', () => {
  const blob = new Blob([state.logLines.join('\n') + '\n'], { type: 'text/plain' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `obd-log-${new Date().toISOString().replace(/[:.]/g, '-')}.txt`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
});
$('#cmdForm').addEventListener('submit', (e) => {
  e.preventDefault();
  const i = $('#cmdInput');
  send(i.value);
  i.value = '';
});

// Keep the sticky tab bar right below the header, whatever height it wraps to.
new ResizeObserver(([e]) => {
  document.documentElement.style.setProperty('--hdr', Math.ceil(e.target.getBoundingClientRect().height) + 'px');
}).observe($('.topbar'));

// Pre-render the Live cards with "—", as the app does before the first sweep.
LIVE_DEFAULT.forEach((pid) => renderCard($('#grid-live'), 'pid', pid, { value: '—', unit: '', ecu: '—' }));
setUi('idle');
updateRunButtons();
updateRawButton();

/* ==================================================================== DEMO
   Simulates the firmware protocol so every screen can be tested without
   hardware. It feeds the exact same line format through feed(). */
function createDemo() {
  const timers = new Set();
  const later = (fn, ms) => { const t = setTimeout(() => { timers.delete(t); fn(); }, ms); timers.add(t); };
  let tick = null, rawTick = null;
  let running = false, rawOn = false, discovered = false, sweep = 0, logOn = false;
  let period = 5000, gap = 100, profile = 1, auto = true, rawRate = 10, ex130 = true, rawFilter = -1;
  const t0 = performance.now();
  const now = () => Math.round(performance.now() - t0 + 123456);
  const out = (line) => feed(line + '\n');
  const ECU = '7E8';
  const PIDS = [0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x1F, 0x21, 0x23, 0x2E, 0x2F, 0x30, 0x31, 0x33, 0x34, 0x3C, 0x42, 0x43, 0x44, 0x46, 0x47, 0x49, 0x4A, 0x4C, 0x51, 0x52, 0x5C, 0x5E, 0x62, 0x63];
  const FAST = [0x01, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0F, 0x10, 0x11, 0x42, 0x5C];
  let custom = [0x0C, 0x0D, 0x05, 0x42];

  function sim(pid) {
    const s = (performance.now() - t0) / 1000;
    const speed = Math.max(0, 50 + 48 * Math.sin(s / 18) + 8 * Math.sin(s / 3.1));
    const rpm = speed < 3 ? 760 + 25 * Math.sin(s) : 1100 + speed * 24 + 180 * Math.sin(s / 2.3);
    const load = Math.min(95, 8 + speed / 2.4 + 6 * Math.sin(s / 4));
    const warm = 1 - Math.exp(-s / 90);
    const r = (v, p) => v.toFixed(p);
    switch (pid) {
      case 0x01: return ['MIL=ON DTC=1 readiness B/C/D=07/65/00', ''];
      case 0x03: return ['Fuel system 1=0x02, system 2=0x00', ''];
      case 0x04: return [r(load, 1), '%'];
      case 0x05: return [r(30 + 60 * warm, 0), 'C'];
      case 0x06: return [r(-5.5 + 3 * Math.sin(s * 1.7), 1), '%'];
      case 0x07: return ['7.8', '%'];
      case 0x0B: return [r(30 + load * 0.7, 0), 'kPa'];
      case 0x0C: return [r(rpm, 0), 'rpm'];
      case 0x0D: return [r(speed, 0), 'km/h'];
      case 0x0E: return [r(0.5 + 10 * Math.sin(s / 5), 1), 'deg'];
      case 0x0F: return [r(28 + 4 * warm, 0), 'C'];
      case 0x10: return [r(rpm * load / 4200, 2), 'g/s'];
      case 0x11: return [r(13 + load / 3, 1), '%'];
      case 0x1F: return [r(s + 40, 0), 's'];
      case 0x21: return ['829', 'km'];
      case 0x23: return [r(19850 + 400 * Math.sin(s), 0), 'kPa'];
      case 0x2E: return [r(3.5 + 2 * Math.sin(s / 7), 1), '%'];
      case 0x2F: return [r(58 - s / 120, 1), '%'];
      case 0x30: return ['127', 'cycles'];
      case 0x31: return ['1469', 'km'];
      case 0x33: return ['99', 'kPa'];
      case 0x34: return [`lambda=${r(1 + 0.02 * Math.sin(s * 3), 3)}, sensor=${r(-0.027 + 0.05 * Math.sin(s * 4), 3)} mA`, ''];
      case 0x3C: return [r(350 + 200 * warm + load * 2, 1), 'C'];
      case 0x42: return [r(14.2 + 0.08 * Math.sin(s), 3), 'V'];
      case 0x43: return [r(load * 0.9, 1), '%'];
      case 0x44: return [r(1 + 0.01 * Math.sin(s), 3), 'lambda'];
      case 0x46: return ['27', 'C'];
      case 0x47: return [r(12.9 + load / 4, 1), '%'];
      case 0x49: return [r(14.5 + load / 2.5, 1), '%'];
      case 0x4A: return [r(14.1 + load / 2.5, 1), '%'];
      case 0x4C: return [r(3.1 + load / 3, 1), '%'];
      case 0x51: return ['Code 0x09', ''];
      case 0x52: return ['27.1', '%'];
      case 0x5C: return [r(28 + 70 * warm, 0), 'C'];
      case 0x5E: return [r(0.8 + load / 9, 2), 'L/h'];
      case 0x62: return [r(6 + load / 2, 0), '%'];
      case 0x63: return ['393', 'Nm'];
      default: return null;
    }
  }

  function info() {
    out('INFO,5,DEMO_SIMULATOR,5.1,500000,GPIO4,GPIO5,NUS,READ_ONLY');
    out('INFO,BLE_NAME,DEMO');
    out('INFO,BLE,OPEN,NO_PASSKEY');
    out(`INFO,SETTINGS,period=${period},gap=${gap},profile=${profile},auto=${auto ? 1 : 0},rawrate=${rawRate},exclude130=${ex130 ? 1 : 0},mirrorlog=${logOn ? 1 : 0}`);
    out('INFO,SERVICES,01,02,03,06,07,09,0A');
    out('INFO,CAPABILITIES,PID_SCAN,DTC,FREEZE,VIN,MODE06,MODE09,RAW_CAN,STATUS,NVS');
  }
  const status = () => out(`STATUS,${now()},1,0,0,0,0,0,0,${running ? 1 : 0},${period},0,0`);
  const ack = (op, ok = true) => out(`ACK,${op},${ok ? 'OK' : 'FAIL'},${now()}`);
  function discover() {
    for (let base = 0; base <= 0x60; base += 0x20) {
      let bits = 0;
      PIDS.forEach((p) => { if (p > base && p <= base + 32) bits |= 1 << (31 - (p - base - 1)); });
      if (PIDS.some((p) => p > base + 32)) bits |= 1;
      out(`CAP,${ECU},${hex2(base)},${(bits >>> 0).toString(16).toUpperCase().padStart(8, '0')}`);
    }
    out(`CAPEND,${PIDS.length},1`);
    discovered = true;
  }
  function dataLine(pid, mode = 'LIVE', fixed) {
    const v = fixed || sim(pid);
    if (!v) { out(`NOREPLY,${mode},${hex2(pid)}`); return; }
    out(`DATA,${now()},${mode},${hex2(pid)},${ECU},"${v[0]}","${v[1]}"`);
    if (pid === 0x01 && mode === 'LIVE') out(`READINESS,${ECU},1,1,07,65,00`);
  }
  function snapshot() {
    if (!discovered) discover();
    let list = profile === 0 ? FAST : profile === 2 ? custom : PIDS.concat([0x0A]); // 0x0A -> NOREPLY, like the BMW
    const idx = ++sweep;
    const step = Math.min(gap, 50);
    out(`BEGIN,LIVE,${idx},${now()}`);
    list.forEach((p, i) => later(() => { if (running) dataLine(p); }, (i + 1) * step));
    later(() => { if (!running) return; out(`END,LIVE,${idx},${list.length},${now()}`); status(); }, (list.length + 1) * step);
  }
  function startLive() {
    running = true;
    clearInterval(tick);
    later(snapshot, 250);
    tick = setInterval(() => { if (running) snapshot(); }, period);
  }
  function stopLive() { running = false; clearInterval(tick); tick = null; }

  const RAW_IDS = [
    { id: 0x0A5, b: () => [0x10, (Math.random() * 255) | 0, 0x00, 0x7F, 0x00, 0x00, 0x12, 0x34] },
    { id: 0x130, b: () => [0x45, 0x40, 0x21, 0x8F, 0xFE, 0x00, 0x00, 0x00] },
    { id: 0x1A1, b: () => { const v = (sim(0x0D)[0] * 64) | 0; return [0xC0, 0x00, v & 255, v >> 8, 0x81]; } },
    { id: 0x3F9, b: () => { const r = sim(0x0C)[0] | 0; return [0x00, r & 255, r >> 8, 0x5A, 0x00, 0x00, 0xC0, 0x0F]; } },
    { id: 0x12F, b: () => [0xFB, 0x00, 0x3A, 0x00, 0x00, 0xF0] },
    { id: 0x18DAF110, ext: true, b: () => [0x02, 0x7E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00] },
  ];
  const rawCounters = { frames: 0, supp: 0 };
  function startRaw() {
    rawOn = true;
    stopLive();
    let i = 0;
    clearInterval(rawTick);
    rawTick = setInterval(() => {
      rawCounters.frames += 37;
      const f = RAW_IDS[i++ % RAW_IDS.length];
      if ((ex130 && f.id === 0x130) || (rawFilter >= 0 && f.id !== rawFilter)) { rawCounters.supp++; return; }
      const bytes = f.b();
      out(`RAW,${now()},${f.id.toString(16).toUpperCase()},${f.ext ? 'E' : 'S'},${bytes.length},${bytes.map(hex2).join('')}`);
      if (i % (rawRate * 5) === 0) out(`EVENT,RAW_STATS,${rawCounters.frames},${rawCounters.supp},0`);
    }, 1000 / rawRate);
  }
  function stopRaw() { rawOn = false; clearInterval(rawTick); rawTick = null; }

  function handle(cmdRaw) {
    const [a, b, c] = cmdRaw.toUpperCase().trim().split(/\s+/);
    switch (a) {
      case 'HELLO': case 'INFO': case 'SETTINGS': info(); return;
      case 'HELP': out('HELP,HELLO | INFO | HELP | PING | STATUS'); out('HELP,START | STOP | SCAN | AUDIT | DTC | VIN | FREEZE | MODE06'); return;
      case 'PING': out(`PING,PONG,${now()}`); return;
      case 'STATUS': status(); info(); return;
      case 'START': stopRaw(); startLive(); ack('START'); return;
      case 'STOP': stopLive(); stopRaw(); ack('STOP'); return;
      case 'SCAN': discover(); ack('SCAN'); return;
      case 'AUDIT': PIDS.forEach((p) => dataLine(p)); out(`END,AUDIT,${PIDS.length}`); ack('AUDIT'); return;
      case 'DTC':
        later(() => {
          out('BEGIN,DTC,03'); out(`DTC,03,${ECU},P0456`); out('END,DTC,03,1');
          out('BEGIN,DTC,07'); out(`DTC,07,${ECU},P0456`); out('END,DTC,07,1');
          out('BEGIN,DTC,0A'); out(`DTC,0A,${ECU},P0456`); out('END,DTC,0A,1');
          ack('DTC');
        }, 900);
        return;
      case 'VIN': later(() => { out(`VIN,${ECU},DEMO0SIMULADO0001`); ack('VIN'); }, 700); return;
      case 'FREEZE':
        later(() => {
          out(`FREEZEDTC,${ECU},P0456`); out('FREEZEDTC,7E9,P0000'); out('FREEZEDTC,7EF,P0000');
          const frame = { 0x04: ['28.6', '%'], 0x05: ['21', 'C'], 0x0B: ['94', 'kPa'], 0x0C: ['1214', 'rpm'], 0x0D: ['0', 'km/h'], 0x0F: ['15', 'C'], 0x10: ['16.08', 'g/s'], 0x11: ['24.3', '%'] };
          [0x0C, 0x0D, 0x05, 0x0B, 0x04, 0x0F, 0x10, 0x11].forEach((p) => dataLine(p, 'FREEZE', frame[p]));
          ack('FREEZE');
        }, 800);
        return;
      case 'MODE06': out('END,MODE06,0'); ack('MODE06'); return;
      case 'GET': { const p = parseInt(b, 16); if (Number.isNaN(p)) out('ERROR,BAD_PID'); else dataLine(p); return; }
      case 'MODE09': case 'READ': out(`NOREPLY,READ,${a === 'READ' ? b : '09'},${(a === 'READ' ? c : b) || '00'}`); out(`END,READ,${a === 'READ' ? b : '09'},0`); return;
      case 'PERIOD': { const n = +b; if (n < 3000 || n > 60000) { out('ERROR,VALUE_OUT_OF_RANGE'); return; } period = n; if (running) startLive(); ack('PERIOD'); return; }
      case 'GAP': { const n = +b; if (n < 75 || n > 350) { out('ERROR,VALUE_OUT_OF_RANGE'); return; } gap = n; ack('GAP'); return; }
      case 'PROFILE': { const i = ['FAST', 'FULL', 'CUSTOM'].indexOf(b); if (i < 0) { out('ERROR,BAD_PROFILE'); return; } profile = i; ack('PROFILE'); return; }
      case 'PIDS': custom = (b || '').split(',').map((x) => parseInt(x, 16)).filter((x) => !Number.isNaN(x)); profile = 2; ack('PIDS'); return;
      case 'AUTO': auto = b === 'ON'; ack('AUTO'); return;
      case 'LOG': logOn = b === 'ON'; ack('LOG'); return;
      case 'RAW':
        if (b === 'ON') { startRaw(); ack('RAW_ON'); return; }
        if (b === 'OFF') { stopRaw(); ack('RAW_OFF'); return; }
        if (b === 'RATE') { rawRate = Math.max(1, Math.min(20, +c || 10)); if (rawOn) startRaw(); ack('RAW_RATE'); return; }
        if (b === 'EXCLUDE') { ex130 = c === '130'; ack('RAW_EXCLUDE'); return; }
        if (b === 'ID') { rawFilter = c === 'ALL' ? -1 : parseInt(c, 16); if (rawFilter === 0x130) ex130 = false; ack('RAW_ID'); return; }
        out('ERROR,BAD_RAW_COMMAND'); return;
      case 'RESETFAULT': ack('RESETFAULT'); return;
      default: out('ERROR,UNKNOWN_COMMAND');
    }
  }

  // Session start, as the firmware does when TX is subscribed.
  later(() => {
    info();
    out('HELP,HELLO | INFO | HELP | PING | STATUS');
    if (auto) startLive();
  }, 300);

  return {
    kind: 'demo',
    name: 'Simulador',
    send(cmd) { later(() => handle(cmd), 60); return Promise.resolve(); },
    disconnect() {
      stopLive(); stopRaw();
      timers.forEach(clearTimeout); timers.clear();
    },
  };
}
