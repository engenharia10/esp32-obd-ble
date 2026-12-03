
/*
  BMW X1 F48 ESP32-S3 BLE OBD-II DIAGNOSTICS V5.0
  Copyright 2026 How2Electronics - experimental read-only tool.

  HARDWARE: TX GPIO4, RX GPIO5, SN65HVD233, 500 kbps, 11-bit CAN,
  OBD-II J1962 pin 6 CAN-H, pin 14 CAN-L, pin 16 VIN, pin 4 GND.
  R9 extra 120-ohm termination removed.

  BLE: Nordic UART Service (NUS) on the ESP32 Arduino BLE library.
  No pairing and no passkey, so nRF Connect and any Android GATT client
  can connect. Commands are writes to RX. Data is notifications on TX.
  Lines end with newline and may be split across notifications.

  READ ONLY: Modes 01,02,03,06,07,09,0A; ISO-TP Flow Control needed
  for multi-frame replies. No Mode 04, Mode 08, UDS control, coding,
  unrestricted CAN transmission or actuators.

  This firmware does NOT implement Bluetooth OTA firmware updates.
  New firmware-level capabilities will still require flashing again.
  Use only when parked, never as the sole source of safety-critical decisions.
*/

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <ctype.h>

// ESP32-S3 boards leave "USB CDC On Boot" disabled, so Serial is UART0
// (GPIO43/44) and the native USB port stays silent. Start the USB serial
// engine as well so the port used for flashing shows this log.
#if !ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
#include <HWCDC.h>
static HWCDC UsbLog;
static bool usbLogOn = false;
#else
static constexpr bool usbLogOn = false;
#endif

static const char* BLE_NAME = "H2E-BMW-OBD";
static const char* BLE_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char* BLE_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
static const char* BLE_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";
static constexpr size_t MAX_BLE_LINE = 240;
static constexpr size_t OUT_QUEUE_SIZE = 96;

struct ClientCommand { char text[96]; };
static QueueHandle_t cmdQueue = nullptr;
static BLEServer* bleServer = nullptr;
static BLECharacteristic* bleTX = nullptr;
static volatile bool bleConnected = false;
static volatile bool bleSubscribed = false;
static volatile bool disconnectPending = false;
static volatile uint16_t connHandle = BLE_HS_CONN_HANDLE_NONE;
static bool bleRadioUp = false;

// Defined before any function. The Arduino builder inserts prototypes above
// the first function, and getBestPositive() returns this type.
static constexpr uint16_t ISO_BUF_SIZE = 320;
struct IsoNode {
  uint8_t data[ISO_BUF_SIZE];
  uint16_t total;
  uint16_t got;
  uint8_t nextSequence;
  bool started;
  bool finished;
  bool invalid;
};

static char outQueue[OUT_QUEUE_SIZE][MAX_BLE_LINE];
static size_t outHead = 0, outTail = 0, outCount = 0;
static size_t outOffset = 0;
static uint32_t outDrops = 0;
static uint32_t lastNotify = 0;
static bool mirrorHumanLogs = false;

static void blePump();
static void sendIsoBytes(const char* type, uint8_t service, int pid, uint16_t ecu,
                         const uint8_t* payload, uint16_t n);

static bool forwardLine(const char *s) {
  static const char* patterns[] = {
    "DATA,","PIDRAW,","NOREPLY,","BEGIN,","END,","DTC,","VIN,",
    "RAW,","CAP,","CAPEND,","READINESS,","STATUS,","EVENT,","ACK,",
    "ERROR,","INFO,","FREEZEDTC,","OBD,","TX,","PING,","HELP,"};
  for (auto x:patterns) if (strncmp(s,x,strlen(x))==0) return true;
  return mirrorHumanLogs;
}

static void consoleRaw(const uint8_t* data, size_t n) {
  if (!data || !n) return;
  Serial.write(data, n);
#if !ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  if (usbLogOn && UsbLog.availableForWrite() >= (int)n) UsbLog.write(data, n);
#endif
}

static void consolePrintf(const char* fmt, ...) {
  char buf[180];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  consoleRaw((const uint8_t*)buf, strlen(buf));
}

static void bleEnqueue(const char* line) {
  if (!bleConnected || !bleSubscribed) return;
  if (!forwardLine(line)) return;
  if (outCount >= OUT_QUEUE_SIZE) {outDrops++;return;}
  size_t len = strlen(line);
  if (len >= MAX_BLE_LINE - 1) {outDrops++;return;}
  memcpy(outQueue[outTail],line,len);
  outQueue[outTail][len++] = '\n';
  outQueue[outTail][len] = 0;
  outTail = (outTail+1)%OUT_QUEUE_SIZE;
  outCount++;
}

// One Print sink for USB debugging and BLE data records.
// BLE transmits only machine-readable lines by default.
class TelemetryPrint : public Print {
  char line[MAX_BLE_LINE] = {};
  size_t used = 0;
  bool lineTooLong = false;
public:
  size_t write(uint8_t byte) override {
    consoleRaw(&byte, 1);
    if (byte == '\n') {
      if (!lineTooLong && used) {line[used]=0;bleEnqueue(line);}
      used = 0;lineTooLong=false;
    } else if (byte != '\r') {
      if (used < sizeof(line)-1) line[used++] = (char)byte;
      else lineTooLong = true;
    }
    return 1;
  }
  size_t write(const uint8_t* buffer, size_t size) override {
    for (size_t i=0;i<size;++i) write(buffer[i]);
    return size;
  }
};
static TelemetryPrint out;

class CmdWriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* p) override {
    String val = p->getValue();
    if (!cmdQueue || val.length() == 0 || val.length() >= 96) return;
    ClientCommand c = {};
    memcpy(c.text, val.c_str(), val.length());
    c.text[val.length()] = 0;
    xQueueSend(cmdQueue, &c, 0); // no blocking in BLE callback
  }
};

class TxCallbacks : public BLECharacteristicCallbacks {
  void onSubscribe(BLECharacteristic*, ble_gap_conn_desc* desc, uint16_t subValue) override {
    if (desc && desc->conn_handle == connHandle) bleSubscribed = (subValue & 0x0001) != 0;
  }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server, ble_gap_conn_desc* desc) override {
    if (!desc) return;
    if (bleConnected) {
      server->disconnect(desc->conn_handle);
      return;
    }
    connHandle = desc->conn_handle;
    bleConnected = true;
    bleSubscribed = false;
    consolePrintf("BLE connected, handle=%u\n", connHandle);
  }
  void onDisconnect(BLEServer*, ble_gap_conn_desc* desc) override {
    if (desc && bleConnected && desc->conn_handle != connHandle) return;
    bleConnected = false;
    bleSubscribed = false;
    connHandle = BLE_HS_CONN_HANDLE_NONE;
    disconnectPending = true;
    consolePrintf("BLE disconnected\n");
  }
};

static void startBLE() {
  cmdQueue = xQueueCreate(12, sizeof(ClientCommand));
  if (!cmdQueue) {
    consolePrintf("BLE command queue failed\n");
    return;
  }
  if (!BLEDevice::init(BLE_NAME)) {
    consolePrintf("BLE init failed\n");
    return;
  }
  BLEDevice::setMTU(247);
  BLEDevice::setPower(ESP_PWR_LVL_P9);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());
  // Restart advertising from loop() only after our own client leaves.
  // A second phone is rejected, and that disconnect must not reset the session.
  bleServer->advertiseOnDisconnect(false);
  BLEService* svc = bleServer->createService(BLE_SERVICE_UUID);
  BLECharacteristic* rx = svc->createCharacteristic(
      BLE_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  bleTX = svc->createCharacteristic(
      BLE_TX_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  rx->setCallbacks(new CmdWriteCallbacks());
  bleTX->setCallbacks(new TxCallbacks());
  svc->start();

  // Name goes in the advertising packet (17 bytes) so a scanner shows
  // H2E-BMW-OBD even when it ignores the scan response. The 128-bit
  // Nordic UART UUID is in the scan response, because name + UUID do not
  // both fit in the 31-byte advertising packet.
  BLEAdvertisementData advData;
  advData.setFlags(0x06); // general discoverable, BR/EDR not supported
  advData.setName(BLE_NAME);
  BLEAdvertisementData scanData;
  scanData.setCompleteServices(BLEUUID(BLE_SERVICE_UUID));

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->setScanResponse(true);
  adv->setMinInterval(0x20); // 20 ms
  adv->setMaxInterval(0x40); // 40 ms
  bool dataOk = adv->setAdvertisementData(advData) && adv->setScanResponseData(scanData);
  bool started = dataOk && adv->start();
  bleRadioUp = started;
  String addr = BLEDevice::getAddress().toString();
  consolePrintf("BLE %s  name=%s  addr=%s  open/no passkey\n",
      started ? "ADVERTISING" : "ADVERTISING FAILED", BLE_NAME, addr.c_str());
  if (!started) consolePrintf("BLE radio did not start. Remove the separate NimBLE-Arduino library if it is installed.\n");
}

static void blePump() {
  if (!bleConnected || !bleSubscribed || !bleServer || !bleTX || !outCount) return;
  if ((uint32_t)(millis() - lastNotify) < 18) return;
  uint16_t mtu = bleServer->getPeerMTU(connHandle);
  if (mtu < 23) mtu = 23;
  size_t chunkMax = (mtu > 3 ? mtu - 3 : 20);
  if (chunkMax > 180) chunkMax = 180;
  const char* s = outQueue[outHead];
  size_t len = strlen(s), left = len - outOffset;
  size_t take = left < chunkMax ? left : chunkMax;
  bleTX->setValue((const uint8_t*)(s + outOffset), take);
  bleTX->notify();
  outOffset += take;
  if (outOffset >= len) {
    outHead = (outHead + 1) % OUT_QUEUE_SIZE;
    outCount--;
    outOffset = 0;
  }
  lastNotify = millis();
}

static void resetOutputQueue() {
  outHead=outTail=outCount=outOffset=0;
}

static void sendIsoBytes(const char* type, uint8_t service, int pid, uint16_t ecu,
                         const uint8_t* payload, uint16_t n) {
  // Raw ISO-TP data chunking; no 320-byte payload is silently truncated.
  const uint16_t chunk=60;
  uint16_t total=(n+chunk-1)/chunk;
  if (!total) total=1;
  for(uint16_t part=0;part<total;++part){
    char hx[2*chunk+1] = {};
    uint16_t off=part*chunk;
    uint16_t amount=(n-off<chunk)?n-off:chunk;
    for(uint16_t j=0;j<amount;++j) snprintf(hx+2*j,3,"%02X",payload[off+j]);
    out.printf("%s,%02X,%02X,%03X,%u,%u,%s\n",type,service,
       pid<0?0:(unsigned)pid,ecu,(unsigned)part,(unsigned)total,hx);
  }
}

static const gpio_num_t CAN_TX = GPIO_NUM_4;
static const gpio_num_t CAN_RX = GPIO_NUM_5;
static const uint32_t LIVE_PERIOD_MS = 15000;
static const uint32_t REQUEST_GAP_MS = 100;
static const uint32_t REQUEST_MAX_MS = 700;
static const uint32_t VIN_REQUEST_MAX_MS = 1200;
static const uint8_t MAX_TX_FAILURES = 3;

// Support discovered across all responding OBD ECUs (0x7E8..0x7EF).
static bool supported[256];
static bool discovered = false;
static bool paused = true; // periodic polling off until app or serial commands START
static bool serialSession = false; // USB/UART console has taken control of polling
static bool faultStop = false;
static bool rawMonitor = false;
static bool rawExclude130 = true;
static uint32_t rawLastSent = 0;
static uint32_t rawSuppressed = 0;
static uint8_t rawRate = 10;
static int32_t rawFilter = -1; // -1 all, otherwise CAN ID
static uint32_t requestedPeriod = 15000;
static uint32_t requestGap = 100;
static uint8_t profile = 1; // 0 fast, 1 full, 2 custom
static bool customPIDs[256] = {};
static Preferences prefs;
static bool canRunning = false;
static uint8_t txFailureStreak = 0;
static uint32_t lastRequestAt = 0;
static uint32_t lastLiveAt = 0;
static uint32_t snapshotIndex = 0;
static uint32_t rawFrames = 0;
static uint32_t rawLastSummary = 0;
static IsoNode nodes[8];

struct PidDesc {
  uint8_t pid;
  const char* name;
  uint8_t bytes;
};

// Selected live parameters. The full PID audit (a) requests every
// advertised PID from 0x01 through 0xFF, including unknown/unlisted PIDs.
static const PidDesc livePids[] = {
  {0x01,"MIL / monitor readiness",4},
  {0x03,"Fuel system status",2},
  {0x04,"Calculated engine load",1},
  {0x05,"Coolant temperature",1},
  {0x06,"Short-term fuel trim B1",1},
  {0x07,"Long-term fuel trim B1",1},
  {0x08,"Short-term fuel trim B2",1},
  {0x09,"Long-term fuel trim B2",1},
  {0x0A,"Fuel pressure",1},
  {0x0B,"Intake manifold pressure",1},
  {0x0C,"Engine RPM",2},
  {0x0D,"Vehicle speed",1},
  {0x0E,"Ignition timing advance",1},
  {0x0F,"Intake air temperature",1},
  {0x10,"Mass air flow",2},
  {0x11,"Throttle position",1},
  {0x1F,"Engine run time",2},
  {0x21,"Distance with MIL on",2},
  {0x22,"Fuel rail relative pressure",2},
  {0x23,"Fuel rail gauge pressure",2},
  {0x24,"Wideband O2 B1S1 lambda / volts",4},
  {0x2C,"Commanded EGR",1},
  {0x2D,"EGR error",1},
  {0x2E,"EVAP purge command",1},
  {0x2F,"Fuel tank level",1},
  {0x30,"Warm-ups since DTC cleared",1},
  {0x31,"Distance since codes cleared",2},
  {0x33,"Barometric pressure",1},
  {0x34,"Wideband O2 B1S1 lambda / mA",4},
  {0x3C,"Catalyst temp B1S1",2},
  {0x3D,"Catalyst temp B2S1",2},
  {0x3E,"Catalyst temp B1S2",2},
  {0x3F,"Catalyst temp B2S2",2},
  {0x42,"Control module voltage",2},
  {0x43,"Absolute engine load",2},
  {0x44,"Commanded equivalence ratio",2},
  {0x46,"Ambient air temperature",1},
  {0x47,"Absolute throttle position B",1},
  {0x49,"Accelerator pedal D",1},
  {0x4A,"Accelerator pedal E",1},
  {0x4B,"Accelerator pedal F",1},
  {0x4C,"Throttle actuator command",1},
  {0x4D,"Time with MIL on",2},
  {0x4E,"Time since codes cleared",2},
  {0x51,"Fuel type code",1},
  {0x52,"Ethanol fuel percentage",1},
  {0x5C,"Engine oil temperature",1},
  {0x5D,"Fuel injection timing",2},
  {0x5E,"Engine fuel rate",2},
  {0x62,"Actual engine torque percent",1},
  {0x63,"Engine reference torque",2}
};
static const size_t LIVE_COUNT = sizeof(livePids) / sizeof(livePids[0]);

static void printStatus() {
  if (!canRunning) { out.println("STATUS,can=OFF"); return; }
  twai_status_info_t st = {};
  if (twai_get_status_info(&st) != ESP_OK) return;
  out.printf("TWAI state=%d, busErr=%lu, txFailed=%lu, rxMissed=%lu, rxOverrun=%lu, txErr=%lu, rxErr=%lu\n",
      (int)st.state, (unsigned long)st.bus_error_count,
      (unsigned long)st.tx_failed_count, (unsigned long)st.rx_missed_count,
      (unsigned long)st.rx_overrun_count,
      (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter);
  out.printf("Live=%s, raw=%s, supported-PIDs=%s, consecutive TX failures=%u\n",
      paused ? "PAUSED" : "RUNNING", rawMonitor ? "ON" : "OFF",
      discovered ? "KNOWN" : "UNKNOWN", txFailureStreak);
  out.printf("STATUS,%lu,%d,%lu,%lu,%lu,%lu,%lu,%lu,%u,%lu,%u,%lu\n",
      (unsigned long)millis(), (int)st.state, (unsigned long)st.bus_error_count,
      (unsigned long)st.tx_failed_count, (unsigned long)st.rx_missed_count,
      (unsigned long)st.rx_overrun_count, (unsigned long)st.tx_error_counter,
      (unsigned long)st.rx_error_counter, paused ? 0U:1U,
      (unsigned long)requestedPeriod, faultStop ? 1U : 0U,(unsigned long)outDrops);
}

static bool checkCAN() {
  if (!canRunning) return false;
  twai_status_info_t st = {};
  if (twai_get_status_info(&st) != ESP_OK || st.state != TWAI_STATE_RUNNING) {
    paused = true;
    faultStop = true;
    out.println("ERROR,CAN_NOT_RUNNING");
    out.println("[STOP] TWAI is not running; inspect CAN wiring/power and reset.");
    return false;
  }
  return true;
}

static bool initCAN() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 128;
  g.tx_queue_len = 8;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  esp_err_t e = twai_driver_install(&g, &t, &f);
  if (e != ESP_OK) { out.printf("TWAI install error=%d\n", (int)e); return false; }
  e = twai_start();
  if (e != ESP_OK) {
    out.printf("TWAI start error=%d\n", (int)e);
    twai_driver_uninstall(); return false;
  }
  twai_reconfigure_alerts(TWAI_ALERT_TX_FAILED | TWAI_ALERT_TX_SUCCESS |
      TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_ERROR | TWAI_ALERT_RX_QUEUE_FULL, nullptr);
  canRunning = true;
  out.println("CAN started: NORMAL / 500 kbps / 11-bit OBD-II");
  return true;
}

static void clearNodes() {
  for (int i = 0; i < 8; ++i) {
    nodes[i].total = nodes[i].got = 0;
    nodes[i].nextSequence = 1;
    nodes[i].started = nodes[i].finished = nodes[i].invalid = false;
  }
}

static bool positiveOrNegative(uint8_t service, const uint8_t *p, uint16_t n,
                               int pid) {
  if (n < 1) return false;
  if (p[0] == 0x7F) return n >= 3 && p[1] == service;
  if (p[0] != uint8_t(service + 0x40)) return false;
  if (pid >= 0 && (n < 2 || p[1] != (uint8_t)pid)) return false;
  return true;
}

static void printRawPayload(const uint8_t *p, uint16_t n) {
  for (uint16_t i = 0; i < n; i++) out.printf("%02X ", p[i]);
}

// Protocol-only TX of an ISO-TP Flow Control CTS frame to the responding ECU.
// This is necessary to read long VIN or DTC lists; it is NOT an actuator command.
static bool flowControl(uint8_t ecuIndex) {
  twai_message_t fc = {};
  fc.identifier = 0x7E0 + ecuIndex;
  fc.data_length_code = 8;
  fc.ss = 1;
  fc.data[0] = 0x30; // Continue To Send
  fc.data[1] = 0x00; // Unlimited block size
  fc.data[2] = 0x05; // Minimum separation time: 5 milliseconds
  return twai_transmit(&fc, pdMS_TO_TICKS(30)) == ESP_OK;
}

static bool acceptIso(const twai_message_t &rx, uint8_t service, int pid) {
  if (rx.extd || rx.rtr || rx.identifier < 0x7E8 || rx.identifier > 0x7EF) return false;
  if (rx.data_length_code < 2) return false;
  IsoNode &n = nodes[rx.identifier - 0x7E8];
  uint8_t kind = rx.data[0] >> 4;
  if (kind == 0) { // ISO-TP single frame
    uint8_t len = rx.data[0] & 0x0F;
    if (len < 1 || len > 7 || len + 1 > rx.data_length_code) return false;
    if (!positiveOrNegative(service, &rx.data[1], len, pid)) return false;
    memcpy(n.data, &rx.data[1], len);
    n.total = n.got = len;
    n.started = n.finished = true;
    return true;
  }
  if (kind == 1) { // ISO-TP first frame
    if (rx.data_length_code < 8) return false;
    uint16_t len = ((uint16_t)(rx.data[0] & 0x0F) << 8) | rx.data[1];
    if (len <= 6 || len > ISO_BUF_SIZE) {
      out.printf("ISO-TP ECU 0x%lX oversized/invalid length %u\n",
          (unsigned long)rx.identifier, len);
      return false;
    }
    if (!positiveOrNegative(service, &rx.data[2], 6, pid)) return false;
    n.total = len;
    n.got = 6;
    memcpy(n.data, &rx.data[2], 6);
    n.nextSequence = 1;
    n.started = true;
    n.finished = false;
    n.invalid = !flowControl((uint8_t)(rx.identifier - 0x7E8));
    if (n.invalid) out.println("ISO-TP Flow Control could not be queued.");
    return true;
  }
  if (kind == 2 && n.started && !n.finished && !n.invalid) { // Consecutive frame
    if ((rx.data[0] & 0x0F) != n.nextSequence) {
      n.invalid = true;
      out.printf("ISO-TP sequence mismatch from 0x%lX\n", (unsigned long)rx.identifier);
      return false;
    }
    n.nextSequence = (n.nextSequence + 1) & 0x0F;
    uint16_t remain = n.total - n.got;
    uint16_t avail = rx.data_length_code - 1;
    uint16_t take = remain < avail ? remain : avail;
    memcpy(&n.data[n.got], &rx.data[1], take);
    n.got += take;
    if (n.got == n.total) n.finished = true;
    return true;
  }
  return false;
}

static int completedNodes() {
  int count = 0;
  for (int i = 0; i < 8; i++) if (nodes[i].finished && !nodes[i].invalid) count++;
  return count;
}

static void monitorBusFrame(const twai_message_t &m) {
  rawFrames++;
  if (rawFilter >= 0 && m.identifier != (uint32_t)rawFilter) return;
  if (rawExclude130 && !m.extd && m.identifier == 0x130) {rawSuppressed++;return;}
  if (millis() - rawLastSent < (1000UL / rawRate)) {rawSuppressed++;return;}
  rawLastSent = millis();
  char hx[25] = {};
  size_t pos = 0;
  for (int i = 0; i < m.data_length_code && i < 8; i++) {
    pos += snprintf(hx + pos, sizeof(hx)-pos, "%02X", m.data[i]);
  }
  out.printf("RAW,%lu,%lX,%s,%u,%s\n", (unsigned long)millis(),
    (unsigned long)m.identifier, m.extd ? "E" : "S",m.data_length_code,hx);
}

static void handleCANAlerts(bool &txFailure) {
  uint32_t alerts = 0;
  if (twai_read_alerts(&alerts, 0) != ESP_OK) return;
  if (alerts & TWAI_ALERT_TX_FAILED) txFailure = true;
  if (alerts & TWAI_ALERT_BUS_OFF) {
    out.println("[STOP] CAN BUS-OFF. Stop requests, inspect hardware.");
    paused = true;
    faultStop = true;
    out.println("ERROR,CAN_BUS_OFF");
    txFailure = true;
  }
  if (alerts & TWAI_ALERT_RX_QUEUE_FULL) out.println("[WARN] CAN RX queue full");
  if (alerts & TWAI_ALERT_BUS_ERROR) {
    // Errors may occur if the diagnostic gateway is sleeping or cables are loose.
    // Counters are available via 's'. Avoid a flood of console warnings.
  }
}

// Perform ONE standard read-only OBD request, using functional ID 0x7DF.
// Replies from all 0x7E8..0x7EF ECUs are retained separately.
// Request data: [service] or [service,pid] or [02,pid,frame 0].
static bool listenerOnline() {
  return serialSession || (bleConnected && bleSubscribed);
}

static int requestOBD(uint8_t service, int pid = -1, int freezeFrame = -1,
                      uint32_t maxWait = REQUEST_MAX_MS) {
  if (!listenerOnline() || faultStop || rawMonitor || !checkCAN()) return 0;
  while ((uint32_t)(millis() - lastRequestAt) < requestGap) { blePump(); delay(1); }
  clearNodes();
  twai_clear_receive_queue();
  uint32_t oldAlerts = 0;
  twai_read_alerts(&oldAlerts, 0);

  twai_message_t req = {};
  req.identifier = 0x7DF;
  req.data_length_code = 8;
  req.ss = 1; // One attempt; no endless retries on vehicle bus.
  uint8_t length = pid >= 0 ? 2 : 1;
  if (freezeFrame >= 0) length = 3;
  req.data[0] = length;
  req.data[1] = service;
  if (pid >= 0) req.data[2] = uint8_t(pid);
  if (freezeFrame >= 0) req.data[3] = uint8_t(freezeFrame);

  esp_err_t e = twai_transmit(&req, pdMS_TO_TICKS(60));
  lastRequestAt = millis();
  if (e != ESP_OK) {
    out.printf("[TX ERROR] cannot queue service=%02X pid=%02X err=%d\n",
        service, pid < 0 ? 0 : pid, (int)e);
    if (++txFailureStreak >= MAX_TX_FAILURES) {
      paused = true; faultStop = true; out.println("[STOP] Repeated TX errors. Live scan paused.");
    }
    return 0;
  }

  uint32_t started = millis();
  uint32_t lastReply = started;
  bool txFailed = false;
  bool hadFrame = false;
  bool hadComplete = false;
  while ((uint32_t)(millis() - started) < maxWait) {
    twai_message_t r = {};
    if (twai_receive(&r, pdMS_TO_TICKS(5)) == ESP_OK) {
      if (acceptIso(r, service, pid)) {
        hadFrame = true;
        lastReply = millis();
        if (completedNodes() > 0) hadComplete = true;
      }
    }
    handleCANAlerts(txFailed);
    blePump();
    if (faultStop || !listenerOnline()) break;
    // Allow late responders (BMW previously replied 0x7E8,0x7E9,0x7EF).
    if (hadComplete && (uint32_t)(millis() - lastReply) >= 120) break;
    // No reply expected after ~450ms for ordinary requests, even though
    // multi-frame queries are allowed a longer total timeout.
    if (!hadFrame && (uint32_t)(millis() - started) >= 480) break;
  }

  handleCANAlerts(txFailed);
  if (txFailed) {
    out.printf("[TX FAILED] service=%02X pid=%02X\n",
        service, pid < 0 ? 0 : pid);
    if (++txFailureStreak >= MAX_TX_FAILURES) {
      paused = true; faultStop = true;
      out.println("[STOP] Three consecutive CAN TX failures. Check bus and reset after repair.");
    }
  } else {
    txFailureStreak = 0;
  }
  return completedNodes();
}

static const IsoNode *getBestPositive(uint8_t service, int pid, uint16_t *ecuOut) {
  // Prefer the engine ECU 0x7E8; fall back to other responders.
  for (int i = 0; i < 8; i++) {
    const IsoNode &n = nodes[i];
    if (!n.finished || n.invalid || !positiveOrNegative(service, n.data, n.got, pid)) continue;
    if (n.data[0] == uint8_t(service + 0x40)) {
      if (ecuOut) *ecuOut = (uint16_t)(0x7E8 + i);
      return &n;
    }
  }
  return nullptr;
}

static uint16_t number16(const uint8_t* p) {
  return ((uint16_t)p[0] << 8) | p[1];
}

static void bytesToHex(const uint8_t *p, uint16_t n, char *out, size_t cap) {
  out[0] = 0;
  size_t pos = 0;
  for (uint16_t i = 0; i < n && pos + 4 < cap; i++) {
    int k = snprintf(out + pos, cap - pos, "%s%02X", i ? " " : "", p[i]);
    if (k < 0) break;
    pos += (size_t)k;
  }
}

static bool decodePID(uint8_t pid, const uint8_t *b, uint16_t n,
                      char *value, size_t sz, const char **unit) {
  *unit = "";
  double v = 0;
  int precision = 1;
  if (pid == 0x01 || pid == 0x41) {
    if (n < 4) return false;
    snprintf(value, sz, "MIL=%s DTC=%u readiness B/C/D=%02X/%02X/%02X",
        (b[0] & 0x80) ? "ON" : "OFF", b[0] & 0x7F, b[1], b[2], b[3]);
    return true;
  }
  if (pid == 0x03) {
    if (n < 2) return false;
    snprintf(value, sz, "Fuel system 1=0x%02X, system 2=0x%02X", b[0], b[1]);
    return true;
  }
  if (pid == 0x12 || pid == 0x13 || pid == 0x1C || pid == 0x51) {
    if (n < 1) return false;
    snprintf(value, sz, "Code 0x%02X", b[0]);
    return true;
  }
  if ((pid >= 0x24 && pid <= 0x2B) || (pid >= 0x34 && pid <= 0x3B)) {
    if (n < 4) return false;
    double lambda = number16(b) * (2.0 / 65536.0);
    double other = number16(b + 2);
    if (pid <= 0x2B) snprintf(value, sz, "lambda=%.3f, sensor=%.3f V", lambda, other * 8.0 / 65536.0);
    else snprintf(value, sz, "lambda=%.3f, sensor=%.3f mA", lambda, other / 256.0 - 128.0);
    return true;
  }
  switch (pid) {
    case 0x04: case 0x11: case 0x2C: case 0x2E: case 0x2F:
    case 0x45: case 0x47: case 0x48: case 0x49: case 0x4A:
    case 0x4B: case 0x4C: case 0x52:
      if (n < 1) return false;
      v = b[0] * 100.0 / 255.0; *unit = "%"; break;
    case 0x05: case 0x0F: case 0x46: case 0x5C:
      if (n < 1) return false;
      v = (int)b[0] - 40; *unit = "C"; precision = 0; break;
    case 0x06: case 0x07: case 0x08: case 0x09: case 0x2D:
      if (n < 1) return false;
      v = ((int)b[0] - 128) * 100.0 / 128.0; *unit = "%"; break;
    case 0x0A:
      if (n < 1) return false;
      v = b[0] * 3; *unit = "kPa"; precision = 0; break;
    case 0x0B: case 0x33:
      if (n < 1) return false;
      v = b[0]; *unit = "kPa"; precision = 0; break;
    case 0x0C:
      if (n < 2) return false;
      v = number16(b) / 4.0; *unit = "rpm"; precision = 0; break;
    case 0x0D:
      if (n < 1) return false;
      v = b[0]; *unit = "km/h"; precision = 0; break;
    case 0x0E:
      if (n < 1) return false;
      v = b[0] / 2.0 - 64; *unit = "deg"; break;
    case 0x10:
      if (n < 2) return false;
      v = number16(b) / 100.0; *unit = "g/s"; precision = 2; break;
    case 0x1F: case 0x21: case 0x31: case 0x4D: case 0x4E:
      if (n < 2) return false;
      v = number16(b); *unit = (pid == 0x1F ? "s" : (pid == 0x21 || pid == 0x31 ? "km" : "min"));
      precision = 0; break;
    case 0x22:
      if (n < 2) return false;
      v = number16(b) * 0.079; *unit = "kPa"; break;
    case 0x23:
      if (n < 2) return false;
      v = number16(b) * 10.0; *unit = "kPa"; precision = 0; break;
    case 0x30:
      if (n < 1) return false;
      v = b[0]; *unit = "cycles"; precision = 0; break;
    case 0x32:
      if (n < 2) return false;
      v = (int16_t)number16(b) / 4.0; *unit = "Pa"; break;
    case 0x3C: case 0x3D: case 0x3E: case 0x3F:
      if (n < 2) return false;
      v = number16(b) / 10.0 - 40.0; *unit = "C"; break;
    case 0x42:
      if (n < 2) return false;
      v = number16(b) / 1000.0; *unit = "V"; precision = 3; break;
    case 0x43:
      if (n < 2) return false;
      v = number16(b) * 100.0 / 255.0; *unit = "%"; break;
    case 0x44:
      if (n < 2) return false;
      v = number16(b) * (2.0 / 65536.0); *unit = "lambda"; precision = 3; break;
    case 0x5D:
      if (n < 2) return false;
      v = number16(b) / 128.0 - 210.0; *unit = "deg"; precision = 2; break;
    case 0x5E:
      if (n < 2) return false;
      v = number16(b) * 0.05; *unit = "L/h"; precision = 2; break;
    case 0x62:
      if (n < 1) return false;
      v = (int)b[0] - 125; *unit = "%"; precision = 0; break;
    case 0x63:
      if (n < 2) return false;
      v = number16(b); *unit = "Nm"; precision = 0; break;
    default: return false;
  }
  snprintf(value, sz, "%.*f", precision, v);
  return true;
}

// Mode 01 PID 01 readiness: supported=1, not-ready=1 for monitored test bits.
// The second readiness group differs for spark- vs compression-ignition engines.
static void printReadinessDetails(const uint8_t *b, uint16_t n) {
  if (n < 4) return;
  const bool compression = (b[1] & 0x08) != 0;
  out.printf("  I/M readiness: %s ignition; MIL=%s; stored emissions DTC count=%u\n",
      compression ? "compression" : "spark", (b[0] & 0x80) ? "ON" : "OFF", b[0] & 0x7F);
  static const char* continuous[] = {"Misfire", "Fuel system", "Components"};
  for (int k=0; k<3; ++k) {
    bool exists = (b[1] & (1U << k)) != 0;
    bool incomplete = (b[1] & (1U << (k+4))) != 0;
    out.printf("   %-22s : %s\n", continuous[k],
        !exists ? "N/A" : incomplete ? "NOT READY" : "READY");
  }
  static const char* spark[] = {
    "Catalyst", "Heated catalyst", "EVAP system", "Secondary air",
    "A/C refrigerant", "Oxygen sensor", "Oxygen heater", "EGR/VVT"
  };
  static const char* diesel[] = {
    "NMHC catalyst", "NOx/SCR", "Boost pressure", "Exhaust gas sensor",
    "PM filter", "EGR/VVT", "Reserved bit 6", "Reserved bit 7"
  };
  for (int k=0; k<8; ++k) {
    bool exists = (b[2] & (1U << k)) != 0;
    bool incomplete = (b[3] & (1U << k)) != 0;
    if (compression && k>=6) continue;
    out.printf("   %-22s : %s\n", compression ? diesel[k] : spark[k],
        !exists ? "N/A" : incomplete ? "NOT READY" : "READY");
  }
}

static void showPID(uint8_t pid, const char *name, uint8_t minBytes, bool freeze = false) {
  int replies = requestOBD(freeze ? 0x02 : 0x01, pid, freeze ? 0 : -1);
  if (faultStop || !listenerOnline()) return;
  if (!replies) {
    out.printf("0x%02X %-32s : No response\n", pid, name);
    out.printf("NOREPLY,%s,%02X\n", freeze ? "FREEZE" : "LIVE", pid);
    return;
  }
  uint16_t ecu;
  const IsoNode *n = getBestPositive(freeze ? 0x02 : 0x01, pid, &ecu);
  if (!n || n->got < (freeze ? 3 : 2)) {
    out.printf("0x%02X %-32s : No positive response\n", pid, name);
    out.printf("NOREPLY,%s,%02X\n", freeze ? "FREEZE" : "LIVE", pid);
    return;
  }
  size_t offset = freeze ? 3 : 2; // 42 PID frame#, or 41 PID.
  if (freeze && n->data[2] != 0) {
    out.printf("0x%02X %-32s : Other freeze frame #; skipped\n", pid, name);
    return;
  }
  uint16_t remaining = n->got - offset;
  if (remaining < minBytes) {
    out.printf("0x%02X %-32s : Short response (%u bytes)\n", pid, name, remaining);
    return;
  }
  char value[96];
  const char* unit = "";
  if (decodePID(pid, n->data + offset, remaining, value, sizeof(value), &unit)) {
    out.printf("0x%02X %-32s : %s %s  [ECU 0x%03X]\n", pid, name, value, unit, ecu);
    // Machine-readable records for future BLE / Android app transport.
    out.printf("DATA,%lu,%s,%02X,%03X,\"%s\",\"%s\"\n",
        (unsigned long)millis(), freeze ? "FREEZE" : "LIVE",
        pid, ecu, value, unit);
    if (!freeze && pid == 0x01) {
      out.printf("READINESS,%03X,%u,%u,%02X,%02X,%02X\n", ecu,
          (n->data[offset] & 0x80) ? 1:0, n->data[offset] & 0x7F,
          n->data[offset+1], n->data[offset+2], n->data[offset+3]);
      printReadinessDetails(n->data + offset, remaining);
    }
  } else {
    char hex[ISO_BUF_SIZE * 3 + 1];
    bytesToHex(n->data + offset, remaining, hex, sizeof(hex));
    out.printf("0x%02X %-32s : RAW %s  [ECU 0x%03X]\n", pid, name, hex, ecu);
    sendIsoBytes("PIDRAW", freeze ? 0x02 : 0x01, pid, ecu, n->data + offset, remaining);
  }
}

static void discoverPIDs() {
  if (faultStop || rawMonitor || !listenerOnline()) return;
  out.println("\n[DISCOVERY] Querying supported Mode 01 PID bitmaps from all responding ECUs...");
  memset(supported, 0, sizeof(supported));
  bool further = true;
  for (int base = 0x00; base <= 0xE0 && further && !faultStop && listenerOnline(); base += 0x20) {
    further = false;
    if (requestOBD(0x01, base) == 0) break;
    int responders = 0;
    for (int e = 0; e < 8; e++) {
      const IsoNode &n = nodes[e];
      if (!n.finished || n.got < 6 || n.data[0] != 0x41 || n.data[1] != base) continue;
      responders++;
      uint32_t bits = ((uint32_t)n.data[2] << 24) | ((uint32_t)n.data[3] << 16) |
                      ((uint32_t)n.data[4] << 8) | n.data[5];
      out.printf("CAP,%03X,%02X,%08lX\n", 0x7E8 + e, (unsigned)base, (unsigned long)bits);
      out.printf(" ECUID=0x%03X range %02X..%02X bitmap=%08lX\n", 0x7E8 + e,
          base+1, base+0x20, (unsigned long)bits);
      for (int k = 0; k < 32; k++) {
        int pid = base + k + 1;
        if (pid <= 255 && (bits & (1UL << (31 - k)))) supported[pid] = true;
      }
      if (bits & 1UL) further = true; // Last bit says next block supported.
    }
    if (responders == 0) break;
  }
  int count = 0;
  for (int pid = 1; pid < 256; pid++) if (supported[pid] && (pid % 0x20)) count++;
  discovered = count > 0;
  out.printf("[DISCOVERY] %d advertised PIDs across ECUs; valid=%s\n", count, discovered ? "YES" : "NO");
  out.printf("CAPEND,%d,%d\n", count, discovered ? 1 : 0);
}

static void liveSnapshot() {
  if (paused || rawMonitor || faultStop) return;
  if (!discovered) discoverPIDs();
  if (faultStop) return;
  out.printf("\n================ LIVE SNAPSHOT %lu ================\n", (unsigned long)++snapshotIndex);
  out.printf("BEGIN,LIVE,%lu,%lu\n", (unsigned long)snapshotIndex, (unsigned long)millis());
  out.println("ECU readings are standard OBD-II; absent values are not inferred.");
  int used = 0;
  for (size_t i = 0; i < LIVE_COUNT && !faultStop && listenerOnline(); i++) {
    const PidDesc &p = livePids[i];
    if (discovered && !supported[p.pid]) continue;
    if (profile == 2 && !customPIDs[p.pid]) continue;
    if (profile == 0 && !(p.pid == 0x01 || p.pid == 0x04 || p.pid == 0x05 || p.pid == 0x06 || p.pid == 0x07 || p.pid == 0x0B || p.pid == 0x0C || p.pid == 0x0D || p.pid == 0x0F || p.pid == 0x10 || p.pid == 0x11 || p.pid == 0x42 || p.pid == 0x5C)) continue;
    used++;
    showPID(p.pid, p.name, p.bytes);
  }
  out.printf("[SNAPSHOT] queried %d selected PIDs; timestamp=%lu ms\n", used, (unsigned long)millis());
  out.printf("END,LIVE,%lu,%d,%lu\n", (unsigned long)snapshotIndex, used, (unsigned long)millis());
  printStatus();
}

static void auditAllPIDs() {
  if (faultStop || rawMonitor) { out.println("ERROR,BUS_FAULT_OR_RAW"); return; }
  if (!discovered) discoverPIDs();
  out.println("\n[AUDIT] All advertised Mode 01 PIDs (up to 0xFF); RAW payload for unknown decoders.");
  int count = 0;
  for (int pid = 1; pid <= 0xFF && !faultStop && listenerOnline(); pid++) {
    if (!supported[pid] || (pid % 0x20) == 0) continue;
    char label[32];
    const char* name = nullptr;
    uint8_t minBytes = 1;
    for (size_t j = 0; j < LIVE_COUNT; j++) {
      if (livePids[j].pid == pid) { name = livePids[j].name; minBytes = livePids[j].bytes; break; }
    }
    if (!name) { snprintf(label, sizeof(label), "Unlisted standard PID 0x%02X", pid); name = label; }
    showPID(pid, name, minBytes);
    count++;
  }
  out.printf("[AUDIT] completed %d PID queries\n", count);
  out.printf("END,AUDIT,%d\n", count);
}

static void makeDTC(uint8_t A, uint8_t B, char outCode[6]) {
  static const char type[4] = {'P','C','B','U'};
  snprintf(outCode,6,"%c%u%X%X%X", type[A>>6],(A>>4)&3,A&15,B>>4,B&15);
}

static void dtcService(uint8_t service, const char *label) {
  out.printf("\n[DTC] %s, service 0x%02X\n", label, service);
  out.printf("BEGIN,DTC,%02X\n", service);
  if (!requestOBD(service, -1, -1, VIN_REQUEST_MAX_MS)) {
    out.println(" No response (unsupported/ECU sleeping/bus issue).");
    out.printf("NOREPLY,DTC,%02X\n",service);
    out.printf("END,DTC,%02X,0\n",service);return;
  }
  bool any = false;
  unsigned totalCodes=0;
  bool anyPositive = false;
  for (int e = 0; e < 8; e++) {
    const IsoNode &n = nodes[e];
    if (!n.finished || n.got < 1) continue;
    if (n.got >= 3 && n.data[0] == 0x7F && n.data[1] == service) {
      out.printf(" ECU 0x%03X negative response NRC=0x%02X\n", 0x7E8 + e, n.data[2]);
      continue;
    }
    if (n.data[0] != uint8_t(service + 0x40)) continue;
    anyPositive = true;
    out.printf(" ECU 0x%03X:\n", 0x7E8 + e);
    // ISO 15765-4 (CAN): response = service+0x40, DTC count, then 2 bytes/code.
    // Count must NOT be interpreted as the first DTC high byte.
    if (n.got < 2) {
      out.println(" malformed: missing DTC count");
      continue;
    }
    uint8_t count = n.data[1];
    uint16_t availablePairs = (n.got - 2) / 2;
    if (count > availablePairs) {
      out.printf(" truncated: count=%u but only %u pairs", count, availablePairs);
      count = (uint8_t)availablePairs;
    }
    bool found = false;
    for (uint16_t j = 0; j < count; j++) {
      uint8_t A = n.data[2 + 2*j], B = n.data[3 + 2*j];
      if (A == 0 && B == 0) continue;
      found = true; any = true;totalCodes++;
      char dc[6]; makeDTC(A,B,dc);
      out.printf("  %s\n", dc);
      out.printf("DTC,%02X,%03X,%s\n", service, 0x7E8 + e, dc);
    }
    if (!found) out.print(" none reported");
    out.println();
  }
  if (!anyPositive) out.println(" No positive DTC-list response from any ECU.");
  else if (!any) out.println(" No nonzero emission-related DTC pairs in positive responses.");
  out.printf("END,DTC,%02X,%u\n", service,totalCodes);
}

static void allDTCs() {
  if (faultStop || rawMonitor) return;
  out.println("\n=== EMISSIONS-RELATED DTC READ (NOT BMW ENHANCED ALL-MODULE SCAN) ===");
  dtcService(0x03, "Confirmed/stored");
  dtcService(0x07, "Pending");
  dtcService(0x0A, "Permanent");
  out.println("Reading codes does NOT clear them. Codes need a verified DTC database for descriptions.");
}

static void readVIN() {
  if (faultStop || rawMonitor) return;
  out.println("\n[VIN] Mode 09 PID 02 (ISO-TP)");
  if (!requestOBD(0x09, 0x02, -1, VIN_REQUEST_MAX_MS)) {
    out.println("VIN query: no completed positive response."); return;
  }
  bool printed = false;
  for (int e = 0; e < 8; e++) {
    const IsoNode &n = nodes[e];
    if (!n.finished || n.got < 4 || n.data[0] != 0x49 || n.data[1] != 0x02) continue;
    // Response commonly begins 49 02 01 followed by 17 ASCII VIN chars.
    uint16_t begin = (n.data[2] == 0x01) ? 3 : 2;
    char vin[32];
    size_t at = 0;
    for (uint16_t j = begin; j < n.got && at < 17; j++) {
      if (n.data[j] >= 0x20 && n.data[j] <= 0x7E) vin[at++] = (char)n.data[j];
    }
    vin[at] = 0;
    out.printf(" ECU 0x%03X VIN: %s (%u chars)\n", 0x7E8 + e, vin, (unsigned)at);
    out.printf("VIN,%03X,%s\n", 0x7E8 + e, vin);
    printed = true;
  }
  if (!printed) out.println("No decodable VIN. Vehicle may require a different supported service.");
}

static void freezeFrame() {
  if (faultStop || rawMonitor) return;
  out.println("\n[FREEZE] Standard Mode 02 frame #0, if stored by ECU");
  // Query the DTC associated with freeze-frame #0 first.
  if (requestOBD(0x02, 0x02, 0, VIN_REQUEST_MAX_MS)) {
    for (int e = 0; e < 8; e++) {
      const IsoNode &n = nodes[e];
      if (n.finished && n.got >= 5 && n.data[0] == 0x42 &&
          n.data[1] == 0x02 && n.data[2] == 0) {
        char dc[6]; makeDTC(n.data[3],n.data[4],dc);
        out.printf(" Freeze DTC from 0x%03X: %s\n", 0x7E8 + e, dc);
        out.printf("FREEZEDTC,%03X,%s\n", 0x7E8 + e, dc);
      }
    }
  }
  static const PidDesc freezePids[] = {
    {0x0C,"RPM at fault",2}, {0x0D,"Speed at fault",1},
    {0x05,"Coolant at fault",1}, {0x0B,"MAP at fault",1},
    {0x04,"Engine load at fault",1}, {0x0F,"Intake air at fault",1},
    {0x10,"MAF at fault",2}, {0x11,"Throttle at fault",1}
  };
  for (size_t i = 0; i < sizeof(freezePids)/sizeof(freezePids[0]) && !faultStop; i++) {
    showPID(freezePids[i].pid, freezePids[i].name, freezePids[i].bytes, true);
  }
}

static void mode06() {
  if (faultStop || rawMonitor) return;
  out.println("\n[MODE 06] Raw noncontinuous monitor results, ECU-specific scaling may apply.");
  if (!requestOBD(0x06, 0x00)) { out.println("Mode 06 bitmap not returned."); return; }
  uint32_t bits = 0;
  bool any = false;
  for (int e = 0; e < 8; e++) {
    const IsoNode &n = nodes[e];
    if (!n.finished || n.got < 6 || n.data[0] != 0x46 || n.data[1] != 0x00) continue;
    bits |= (uint32_t)n.data[2] << 24 | (uint32_t)n.data[3] << 16 |
            (uint32_t)n.data[4] << 8 | n.data[5];
    any = true;
  }
  if (!any) { out.println("Mode 06 bitmap absent."); return; }
  out.printf("Monitor bitmap 01..20 = 0x%08lX\n", (unsigned long)bits);
  int count = 0;
  for (int k = 0; k < 32 && count < 16 && !faultStop; k++) {
    if (!(bits & (1UL << (31-k)))) continue;
    uint8_t mid = k + 1;
    if (!requestOBD(0x06, mid, -1, VIN_REQUEST_MAX_MS)) continue;
    count++;
    for (int e = 0; e < 8; e++) {
      const IsoNode &n = nodes[e];
      if (!n.finished || n.got < 2 || n.data[0] != 0x46 || n.data[1] != mid) continue;
      out.printf(" MID=%02X ECU=0x%03X RAW=", mid, 0x7E8 + e);
      printRawPayload(n.data, n.got); out.println();
      sendIsoBytes("OBD", 0x06, mid, 0x7E8 + e, n.data, n.got);
    }
  }
  out.println("Mode 06 values are raw; do not label as pass/fail without MID/TID units and limits.");
  out.printf("END,MODE06,%d\n", count);
}


static bool autoStart = true;
static bool sessionAnnounced = false;

static void sendAck(const char* operation, bool ok=true) {
  out.printf("ACK,%s,%s,%lu\n", operation, ok?"OK":"FAIL", (unsigned long)millis());
}

static void sendInfo() {
  out.printf("INFO,5,BMW_X1_BLE,5.1,500000,GPIO4,GPIO5,NUS,READ_ONLY\n");
  out.printf("INFO,BLE_NAME,%s\n", BLE_NAME);
  out.printf("INFO,BLE,OPEN,NO_PASSKEY\n");
  out.printf("INFO,SETTINGS,period=%lu,gap=%lu,profile=%u,auto=%u,rawrate=%u,exclude130=%u,mirrorlog=%u\n",
    (unsigned long)requestedPeriod,(unsigned long)requestGap,profile,
    autoStart?1:0,rawRate,rawExclude130?1:0,mirrorHumanLogs?1:0);
  out.printf("INFO,SERVICES,01,02,03,06,07,09,0A\n");
  out.printf("INFO,CAPABILITIES,PID_SCAN,DTC,FREEZE,VIN,MODE06,MODE09,RAW_CAN,STATUS,NVS\n");
}

static void sendHelp() {
  out.println("HELP,HELLO | INFO | HELP | PING | STATUS");
  out.println("HELP,START | STOP | SCAN | AUDIT | DTC | VIN | FREEZE | MODE06");
  out.println("HELP,GET XX | READ SS [PID] [FRAME] | MODE09 XX | MODE06 XX");
  out.println("HELP,PROFILE FAST|FULL|CUSTOM | PIDS XX,YY,...");
  out.println("HELP,PERIOD milliseconds(3000..60000) | GAP milliseconds(75..350)");
  out.println("HELP,RAW ON|OFF | RAW ID ALL|HEX | RAW RATE 1..20 | RAW EXCLUDE 130|OFF");
  out.println("HELP,AUTO ON|OFF | LOG ON|OFF | SETTINGS | RESETFAULT (only if stopped)");
  out.println("HELP,All other diagnostic services (including clear/coding) are blocked");
  out.println("HELP,Serial monitor uses the same commands at 115200. No BLE passkey.");
}

static bool parseHexByte(const char *s, uint8_t &outByte) {
  if (!s || !*s || strlen(s)>2) return false;
  char *end = nullptr;
  unsigned long v = strtoul(s,&end,16);
  if (*end || v>255) return false;
  outByte = (uint8_t)v;return true;
}

static bool parseNumber(const char* s, uint32_t& v) {
  if (!s || !*s) return false;
  for (const char* p=s; *p; ++p) if (!isdigit((unsigned char)*p)) return false;
  v=strtoul(s,nullptr,10);return true;
}

static void persistCustomList() {
  String csv;
  for (int i=1;i<256;++i) if (customPIDs[i] && i%0x20) {
    char h[4];snprintf(h,sizeof(h),"%02X",i);
    if (csv.length()) csv+=',';
    csv+=h;
  }
  prefs.putString("pids",csv);
}

static bool loadCustomList(const char* csv) {
  bool selected[256]={};
  if (!csv || strlen(csv)>600) return false;
  char copy[602];strncpy(copy,csv,sizeof(copy)-1);copy[sizeof(copy)-1]=0;
  unsigned count=0;
  char *save=nullptr;
  for (char *tok=strtok_r(copy,",",&save);tok;tok=strtok_r(nullptr,",",&save)) {
    while (*tok==' ') tok++;
    uint8_t pid;
    if (!parseHexByte(tok,pid) || pid==0 || (pid%0x20)==0) return false;
    selected[pid]=true; count++;
    if (count>60) return false;
  }
  if (!count) return false;
  memcpy(customPIDs,selected,sizeof(selected));
  return true;
}

static void loadSettings() {
  prefs.begin("bmw_obd_ble",false);
  requestedPeriod=prefs.getUInt("period",15000);
  if (requestedPeriod<3000 || requestedPeriod>60000) requestedPeriod=15000;
  requestGap=prefs.getUInt("gap",100);
  if (requestGap<75 || requestGap>350) requestGap=100;
  profile=prefs.getUChar("profile",1);
  if (profile>2) profile=1;
  rawRate=prefs.getUChar("rawrate",10);
  if (rawRate<1 || rawRate>20) rawRate=10;
  autoStart=prefs.getBool("autostart",true);
  rawExclude130=prefs.getBool("exclude130",true);
  String saved=prefs.getString("pids", "");
  if (saved.length()) loadCustomList(saved.c_str());
  if (profile==2) {
    bool any=false; for(bool v:customPIDs) any|=v;
    if (!any) profile=1;
  }
}

static void genericRead(uint8_t service, int pid, int frame) {
  if (faultStop || rawMonitor) {out.println("ERROR,BUS_FAULT_OR_RAW");return;}
  // Restrict to standardized READ-ONLY OBD modes; do not add generic UDS TX.
  if (service!=0x01 && service!=0x02 && service!=0x03 && service!=0x06 &&
      service!=0x07 && service!=0x09 && service!=0x0A) {
    out.println("ERROR,SERVICE_NOT_ALLOWED"); return;
  }
  if ((service==0x03 || service==0x07 || service==0x0A) && pid>=0) {
    out.println("ERROR,SERVICE_HAS_NO_PID");return;
  }
  if ((service==0x01 || service==0x02 || service==0x06 || service==0x09) && pid<0) {
    out.println("ERROR,PID_REQUIRED");return;
  }
  if (service!=0x02 && frame>=0) {out.println("ERROR,FRAME_ONLY_MODE02");return;}
  out.printf("BEGIN,READ,%02X,%02X\n",service,pid<0?0:pid);
  int replies=requestOBD(service,pid,frame,1800);
  unsigned positive=0;
  for (int i=0;i<8;++i) {
    const IsoNode &n=nodes[i];
    if (!n.finished || n.invalid || n.got<1) continue;
    if (!positiveOrNegative(service,n.data,n.got,pid)) continue;
    if (n.data[0]==0x7F) {
      out.printf("ERROR,NRC,%02X,%03X,%02X\n",service,0x7E8+i,n.got>=3?n.data[2]:0);
      continue;
    }
    if (service==0x02 && frame>=0 && (n.got<3 || n.data[2]!=(uint8_t)frame)) continue;
    sendIsoBytes("OBD",service,pid,0x7E8+i,n.data,n.got);
    positive++;
  }
  if (!replies) out.printf("NOREPLY,READ,%02X,%02X\n",service,pid<0?0:pid);
  out.printf("END,READ,%02X,%u\n",service,positive);
}

static void processCommand(char* command) {
  // Incoming BLE writes: single ASCII command per write, not JSON.
  // All ISO-TP work runs here in Arduino loop; never from BT callback.
  for (char* p=command;*p;++p) {
    if (*p=='\r' || *p=='\n') {*p=0;break;}
    *p=(char)toupper((unsigned char)*p);
  }
  char* save=nullptr;
  char* action=strtok_r(command," \t",&save);
  if (!action) return;
  if (!strcmp(action,"HELLO") || !strcmp(action,"INFO") || !strcmp(action,"SETTINGS")) {
    sendInfo();return;
  }
  if (!strcmp(action,"HELP")) {sendHelp();return;}
  if (!strcmp(action,"PING")) {out.printf("PING,PONG,%lu\n",(unsigned long)millis());return;}
  if (!strcmp(action,"STATUS")) {printStatus();sendInfo();return;}
  if (!strcmp(action,"STOP")) {
    paused=true;rawMonitor=false;sendAck("STOP");return;
  }
  if (!strcmp(action,"START")) {
    if (faultStop || !checkCAN()) {out.println("ERROR,CAN_FAULT");return;}
    rawMonitor=false;paused=false;
    lastLiveAt=millis()-requestedPeriod;
    sendAck("START");return;
  }
  if (!strcmp(action,"SCAN")) {discoverPIDs();sendAck("SCAN",discovered);return;}
  if (!strcmp(action,"AUDIT")) {auditAllPIDs();sendAck("AUDIT",!faultStop);return;}
  if (!strcmp(action,"DTC")) {allDTCs();sendAck("DTC",!faultStop);return;}
  if (!strcmp(action,"VIN")) {readVIN();sendAck("VIN",!faultStop);return;}
  if (!strcmp(action,"FREEZE")) {freezeFrame();sendAck("FREEZE",!faultStop);return;}
  if (!strcmp(action,"MODE06")) {
    char* pidStr=strtok_r(nullptr," \t",&save);
    if (!pidStr) {mode06();sendAck("MODE06");return;}
    uint8_t pid;
    if (!parseHexByte(pidStr,pid)) {out.println("ERROR,BAD_PID");return;}
    genericRead(0x06,pid,-1);return;
  }
  if (!strcmp(action,"MODE09")) {
    char* pidStr=strtok_r(nullptr," \t",&save);
    uint8_t pid;
    if (!parseHexByte(pidStr,pid)) {out.println("ERROR,BAD_PID");return;}
    genericRead(0x09,pid,-1);return;
  }
  if (!strcmp(action,"GET")) {
    char* pidStr=strtok_r(nullptr," \t",&save);
    uint8_t pid;
    if (!parseHexByte(pidStr,pid)) {out.println("ERROR,BAD_PID");return;}
    const char* name="Standard OBD PID";uint8_t size=1;
    for(size_t i=0;i<LIVE_COUNT;++i) if(livePids[i].pid==pid) {
      name=livePids[i].name;size=livePids[i].bytes;break;
    }
    if (!faultStop && !rawMonitor) showPID(pid,name,size);
    else out.println("ERROR,BUS_FAULT_OR_RAW");
    return;
  }
  if (!strcmp(action,"READ")) {
    uint8_t service,pid=0;
    char* servStr=strtok_r(nullptr," \t",&save);
    char* pidStr=strtok_r(nullptr," \t",&save);
    char* frameStr=strtok_r(nullptr," \t",&save);
    if (!parseHexByte(servStr,service)) {out.println("ERROR,BAD_SERVICE");return;}
    int decodedPid=-1, frame=-1;
    if (pidStr) {
      if (!parseHexByte(pidStr,pid)) {out.println("ERROR,BAD_PID");return;}
      decodedPid=pid;
    }
    if(frameStr) {
      uint8_t ff;
      if(!parseHexByte(frameStr,ff) || ff>0x0F) {out.println("ERROR,BAD_FRAME");return;}
      frame=ff;
    }
    if(service==0x02 && frame<0) frame=0;
    genericRead(service,decodedPid,frame);return;
  }
  if (!strcmp(action,"PERIOD") || !strcmp(action,"GAP")) {
    char* ns=strtok_r(nullptr," \t",&save);
    uint32_t n;
    if (!parseNumber(ns,n)) {out.println("ERROR,BAD_NUMBER");return;}
    bool isPeriod=!strcmp(action,"PERIOD");
    if ((isPeriod && (n<3000 || n>60000)) || (!isPeriod && (n<75 || n>350))) {
      out.println("ERROR,VALUE_OUT_OF_RANGE");return;
    }
    if(isPeriod) {requestedPeriod=n;prefs.putUInt("period",n);}
    else {requestGap=n;prefs.putUInt("gap",n);}
    sendAck(action);return;
  }
  if (!strcmp(action,"PROFILE")) {
    char* arg=strtok_r(nullptr," \t",&save);
    if (!arg) {out.println("ERROR,BAD_PROFILE");return;}
    if (!strcmp(arg,"FAST")) profile=0;
    else if(!strcmp(arg,"FULL")) profile=1;
    else if(!strcmp(arg,"CUSTOM")) profile=2;
    else {out.println("ERROR,BAD_PROFILE");return;}
    prefs.putUChar("profile",profile);
    sendAck("PROFILE");return;
  }
  if (!strcmp(action,"PIDS")) {
    char* csv=strtok_r(nullptr," \t",&save);
    if (!loadCustomList(csv)) {out.println("ERROR,BAD_PIDS_LIST");return;}
    profile=2;
    persistCustomList();
    prefs.putUChar("profile",profile);
    sendAck("PIDS");return;
  }
  if (!strcmp(action,"AUTO") || !strcmp(action,"LOG")) {
    char* arg=strtok_r(nullptr," \t",&save);
    if(!arg || (strcmp(arg,"ON") && strcmp(arg,"OFF"))) {out.println("ERROR,USE_ON_OR_OFF");return;}
    bool enable=!strcmp(arg,"ON");
    if(!strcmp(action,"AUTO")) {autoStart=enable;prefs.putBool("autostart",enable);}
    else mirrorHumanLogs=enable;
    sendAck(action);return;
  }
  if (!strcmp(action,"RAW")) {
    char* sub=strtok_r(nullptr," \t",&save);
    if(!sub) {out.println("ERROR,BAD_RAW_COMMAND");return;}
    if(!strcmp(sub,"ON")) {
      if(faultStop){out.println("ERROR,BUS_FAULT");return;}
      rawMonitor=true;paused=true;rawLastSent=0;sendAck("RAW_ON");return;
    }
    if(!strcmp(sub,"OFF")) {
      rawMonitor=false;paused=true;sendAck("RAW_OFF");return;
    }
    if(!strcmp(sub,"RATE")) {
      uint32_t v;char* val=strtok_r(nullptr," \t",&save);
      if(!parseNumber(val,v) || v<1 || v>20) {out.println("ERROR,BAD_RAW_RATE");return;}
      rawRate=v;prefs.putUChar("rawrate",v);sendAck("RAW_RATE");return;
    }
    if(!strcmp(sub,"EXCLUDE")) {
      char* val=strtok_r(nullptr," \t",&save);
      if(!val) {out.println("ERROR,BAD_RAW_EXCLUDE");return;}
      if(!strcmp(val,"130"))rawExclude130=true;
      else if(!strcmp(val,"OFF"))rawExclude130=false;
      else {out.println("ERROR,BAD_RAW_EXCLUDE");return;}
      prefs.putBool("exclude130",rawExclude130);sendAck("RAW_EXCLUDE");return;
    }
    if(!strcmp(sub,"ID")) {
      char* val=strtok_r(nullptr," \t",&save);
      if(!val){out.println("ERROR,BAD_RAW_ID");return;}
      if(!strcmp(val,"ALL"))rawFilter=-1;
      else {
        char* end=nullptr;unsigned long id=strtoul(val,&end,16);
        if(*end || id>0x1FFFFFFF){out.println("ERROR,BAD_RAW_ID");return;}
        rawFilter=(int32_t)id;
        if(id==0x130)rawExclude130=false;
      }
      sendAck("RAW_ID");return;
    }
    out.println("ERROR,BAD_RAW_COMMAND");return;
  }
  if (!strcmp(action,"RESETFAULT")) {
    // Prevent clearing a real TWAI bus-off state using only software flags.
    twai_status_info_t st={};
    if (!canRunning || twai_get_status_info(&st)!=ESP_OK || st.state!=TWAI_STATE_RUNNING) {
      out.println("ERROR,POWER_CYCLE_AND_CHECK_CAN_BUS");return;
    }
    txFailureStreak=0;faultStop=false;paused=true;sendAck("RESETFAULT");return;
  }
  out.println("ERROR,UNKNOWN_COMMAND");
}

static char serialCmd[96];
static size_t serialCmdLen = 0;
static Stream* serialCmdPort = nullptr;

static void pollCommandStream(Stream& port) {
  if (serialCmdPort && serialCmdPort != &port) return;
  if (!port.available()) return;
  serialCmdPort = &port;
  while (port.available()) {
    char c = (char)port.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialCmd[serialCmdLen] = 0;
      serialCmdLen = 0;
      serialCmdPort = nullptr;
      if (serialCmd[0]) {
        serialSession = true;
        processCommand(serialCmd);
      }
      return;
    }
    if (serialCmdLen < sizeof(serialCmd) - 1) serialCmd[serialCmdLen++] = c;
  }
}

static void pollConsole() {
  pollCommandStream(Serial);
#if !ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  if (usbLogOn) pollCommandStream(UsbLog);
#endif
}

static void serialHeartbeat() {
  static uint32_t lastBeat = 0;
  if ((uint32_t)(millis() - lastBeat) < 2000) return;
  lastBeat = millis();
  out.printf("EVENT,BLE,%s,%u,%u,%u,%lu\n",
      bleConnected ? "CONNECTED" : (bleRadioUp ? "ADVERTISING" : "DOWN"),
      bleSubscribed ? 1U : 0U, canRunning ? 1U : 0U, paused ? 0U : 1U,
      (unsigned long)outDrops);
}

void setup() {
  Serial.begin(115200);
#if !ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  UsbLog.setTxTimeoutMs(5);
  UsbLog.begin(115200);
  usbLogOn = true;
#endif
  delay(200);
  // Wi-Fi is left uninitialized. Starting it, even to turn it off, fights the BLE radio.
  loadSettings();
  out.println("BMW X1 ESP32-S3 BLE CAN DIAGNOSTICS V5.1 / READ ONLY");
  out.println("Hardware GPIO4=TX, GPIO5=RX, 500kbps, R9 removed");
  out.println("Serial 115200. Type PING, STATUS, or START.");
  canRunning=initCAN();
  paused=true;
  faultStop=!canRunning;
  startBLE();
  out.println("nRF Connect: device H2E-BMW-OBD, no passkey. Subscribe to TX, write PING to RX.");
  lastLiveAt=millis();
}

void loop() {
  blePump();
  pollConsole();
  serialHeartbeat();
  if (disconnectPending) {
    disconnectPending=false;
    sessionAnnounced=false;
    if (!serialSession) { paused=true; rawMonitor=false; }
    resetOutputQueue();
    if (cmdQueue) xQueueReset(cmdQueue);
    if (bleRadioUp) BLEDevice::startAdvertising();
  }
  bool bleReady=bleConnected && bleSubscribed;
  if (!bleReady && !serialSession) {
    paused=true;rawMonitor=false;
    sessionAnnounced=false;
    // Keep CAN ACK-capable but do not transmit diagnostic requests with nobody listening.
    twai_message_t frame={};
    for(int k=0;k<64 && canRunning && twai_receive(&frame,0)==ESP_OK;++k){}
    delay(3);return;
  }
  if (bleReady && !sessionAnnounced) {
    sessionAnnounced=true;
    resetOutputQueue();
    sendInfo();
    sendHelp();
    if(autoStart && !faultStop){paused=false;lastLiveAt=millis()-requestedPeriod;}
  }
  ClientCommand c={};
  if (cmdQueue && xQueueReceive(cmdQueue,&c,0)==pdTRUE) {
    processCommand(c.text);
    blePump();
  }
  if (rawMonitor && canRunning) {
    twai_message_t frame={};
    for(int k=0;k<90 && twai_receive(&frame,0)==ESP_OK;++k) monitorBusFrame(frame);
    if ((uint32_t)(millis()-rawLastSummary)>=5000) {
      rawLastSummary=millis();
      out.printf("EVENT,RAW_STATS,%lu,%lu,%lu\n",(unsigned long)rawFrames,
       (unsigned long)rawSuppressed,(unsigned long)outDrops);
    }
  } else if(canRunning && !paused && !faultStop &&
      (uint32_t)(millis()-lastLiveAt)>=requestedPeriod) {
    lastLiveAt=millis();
    liveSnapshot();
  } else if(canRunning) {
    twai_message_t frame={};
    for(int k=0;k<64 && twai_receive(&frame,0)==ESP_OK;++k){}
    bool txFailure=false;
    handleCANAlerts(txFailure);
  }
  blePump();
  delay(2);
}