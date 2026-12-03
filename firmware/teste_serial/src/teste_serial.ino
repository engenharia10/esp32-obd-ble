/*
  ESP32-S3 / SN65HVD233 - BMW X1 OBD-II live dashboard (Serial)
  How2Electronics demonstration sketch

  Arduino IDE: ESP32 boards by Espressif Systems
  ESP32 GPIO4 -> SN65HVD233 D (CAN TX)
  ESP32 GPIO5 <- SN65HVD233 R (CAN RX)
  OBD pin 6 = CAN-H, 14 = CAN-L, 16 = +12V, 4 = GND

  Only standard, READ-ONLY OBD-II Mode 01 requests are sent.
  This version uses Classical CAN, standard 11-bit IDs at 500 kbps.
  Starts polling automatically. For stationary/parked testing only.

  Serial @ 115200: p=pause, g=go, d=rediscover PIDs, s=status, h=help
*/

#include <Arduino.h>
#include "driver/twai.h"

static const gpio_num_t CAN_TX = GPIO_NUM_4;
static const gpio_num_t CAN_RX = GPIO_NUM_5;
static const uint32_t SNAPSHOT_PERIOD_MS = 5000;
static const uint32_t RESPONSE_TIMEOUT_MS = 250;
static const uint32_t DISCOVERY_TIMEOUT_MS = 350;
static const uint32_t INTER_REQUEST_MS = 85;

struct Metric {
  uint8_t pid;
  uint8_t bytesNeeded;
  const char *name;
  const char *unit;
  uint8_t decimals;
  bool supported;
  bool valid;
  float value;
};

// 20 standard Mode 01 readings. The BMW may support only a subset.
Metric metrics[] = {
  {0x0C, 2, "Engine RPM",                 "rpm",  0, false, false, 0},
  {0x0D, 1, "Vehicle speed",              "km/h", 0, false, false, 0},
  {0x05, 1, "Coolant temperature",        "C",    0, false, false, 0},
  {0x0F, 1, "Intake air temperature",     "C",    0, false, false, 0},
  {0x46, 1, "Ambient air temperature",    "C",    0, false, false, 0},
  {0x5C, 1, "Engine oil temperature",     "C",    0, false, false, 0},
  {0x11, 1, "Throttle position",          "%",    1, false, false, 0},
  {0x49, 1, "Accelerator pedal pos D",    "%",    1, false, false, 0},
  {0x04, 1, "Calculated engine load",     "%",    1, false, false, 0},
  {0x43, 2, "Absolute engine load",       "%",    1, false, false, 0},
  {0x10, 2, "MAF air flow",               "g/s",  2, false, false, 0},
  {0x0B, 1, "Intake manifold pressure",   "kPa",  0, false, false, 0},
  {0x06, 1, "Short-term fuel trim B1",    "%",    1, false, false, 0},
  {0x07, 1, "Long-term fuel trim B1",     "%",    1, false, false, 0},
  {0x0E, 1, "Ignition timing advance",    "deg",  1, false, false, 0},
  {0x2F, 1, "Fuel tank level",            "%",    1, false, false, 0},
  {0x42, 2, "Control module voltage",    "V",    2, false, false, 0},
  {0x5E, 2, "Engine fuel rate",           "L/h",  2, false, false, 0},
  {0x1F, 2, "Engine run time",            "s",    0, false, false, 0},
  {0x33, 1, "Barometric pressure",        "kPa",  0, false, false, 0}
};

static const size_t METRIC_COUNT = sizeof(metrics) / sizeof(metrics[0]);
uint32_t supportedBits[3] = {0, 0, 0};
bool knownBits[3] = {false, false, false};
bool paused = false;
bool rescanRequested = true;
uint8_t consecutiveTxFailures = 0;
uint32_t snapshotNumber = 0;
uint32_t lastSnapshotStart = 0;

void printHelp() {
  Serial.println("Commands: p=pause  g=resume  d=rediscover  s=CAN status  h=help");
}

void processCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p' || c == 'P') {
      paused = true;
      Serial.println("[PAUSED] No more OBD requests. CAN controller remains in normal mode.");
    } else if (c == 'g' || c == 'G') {
      twai_status_info_t st;
      if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_RUNNING) {
        paused = false;
        consecutiveTxFailures = 0;
        lastSnapshotStart = millis() - SNAPSHOT_PERIOD_MS;
        Serial.println("[RUNNING] Live polling resumed.");
      } else {
        Serial.println("Cannot resume: CAN controller not running. Check wiring and reset the ESP32.");
      }
    } else if (c == 'd' || c == 'D') {
      rescanRequested = true;
      Serial.println("Supported-PID rediscovery requested.");
    } else if (c == 's' || c == 'S') {
      twai_status_info_t st;
      if (twai_get_status_info(&st) == ESP_OK) {
        Serial.printf("CAN: state=%d busErrors=%lu txFailed=%lu rxMissed=%lu txErr=%lu rxErr=%lu\n",
          (int)st.state, (unsigned long)st.bus_error_count,
          (unsigned long)st.tx_failed_count, (unsigned long)st.rx_missed_count,
          (unsigned long)st.tx_error_counter, (unsigned long)st.rx_error_counter);
      }
    } else if (c == 'h' || c == 'H') {
      printHelp();
    }
  }
}

// Query a single standard Mode 01 PID. Uses only 0x7DF functional addressing.
// Bitmaps: OR together all ECU answers (0x7E8..0x7EF).
// Live values: prefer 0x7E8 if present, otherwise the first valid responder.
bool queryPID(uint8_t pid, uint8_t minDataBytes, uint8_t result[4],
              uint32_t *bitmapUnion = nullptr) {
  if (paused) return false;

  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK || st.state != TWAI_STATE_RUNNING) {
    Serial.println("[STOP] TWAI not running; requests paused.");
    paused = true;
    return false;
  }

  // Drop previous replies and repetitive BMW 0x130 traffic.
  twai_clear_receive_queue();
  uint32_t oldAlerts = 0;
  twai_read_alerts(&oldAlerts, 0);

  twai_message_t tx = {};
  tx.identifier = 0x7DF;
  tx.extd = 0;
  tx.rtr = 0;
  tx.ss = 1;  // single shot: don't endlessly retry on failure
  tx.data_length_code = 8;
  tx.data[0] = 0x02;
  tx.data[1] = 0x01;
  tx.data[2] = pid;

  if (twai_transmit(&tx, pdMS_TO_TICKS(50)) != ESP_OK) {
    Serial.printf("[WARN] PID 0x%02X could not be queued\n", pid);
    if (++consecutiveTxFailures >= 3) {
      paused = true;
      Serial.println("[STOP] Repeated TX problems. Polling paused.");
    }
    return false;
  }

  bool got = false;
  uint8_t candidate[4] = {0};
  uint32_t candidateAt = 0;
  uint32_t preferredECU = 0;
  uint32_t unionMask = 0;
  uint32_t started = millis();
  const uint32_t maxWait = bitmapUnion ? DISCOVERY_TIMEOUT_MS : RESPONSE_TIMEOUT_MS;

  while ((uint32_t)(millis() - started) < maxWait) {
    twai_message_t rx = {};
    if (twai_receive(&rx, pdMS_TO_TICKS(5)) == ESP_OK) {
      if (rx.extd || rx.rtr || rx.identifier < 0x7E8 ||
          rx.identifier > 0x7EF || rx.data_length_code < 3) continue;

      // Only single-frame ISO-TP replies for these <= 4-byte PIDs.
      if ((rx.data[0] & 0xF0) != 0) continue;
      uint8_t payloadLen = rx.data[0] & 0x0F;
      if (payloadLen < (uint8_t)(minDataBytes + 2) ||
          rx.data_length_code < (uint8_t)(payloadLen + 1) ||
          rx.data[1] != 0x41 || rx.data[2] != pid) continue;

      uint8_t b[4] = {0};
      for (uint8_t i = 0; i < minDataBytes && i < 4; i++) b[i] = rx.data[3 + i];

      if (bitmapUnion != nullptr) {
        unionMask |= ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                     ((uint32_t)b[2] << 8) | b[3];
        got = true;
      } else {
        if (!got || rx.identifier == 0x7E8) {
          memcpy(candidate, b, 4);
          preferredECU = rx.identifier;
          candidateAt = millis();
          got = true;
        }
        if (rx.identifier == 0x7E8) break;
      }
    }
    // Wait briefly for ECU 0x7E8 after a valid fallback ECU response.
    if (bitmapUnion == nullptr && got &&
        preferredECU != 0x7E8 && (uint32_t)(millis() - candidateAt) >= 45) break;
  }

  uint32_t alerts = 0;
  bool txFailed = false;
  if (twai_read_alerts(&alerts, 0) == ESP_OK) {
    if (alerts & TWAI_ALERT_TX_FAILED) txFailed = true;
    if (alerts & TWAI_ALERT_BUS_OFF) {
      paused = true;
      Serial.println("[STOP] CAN BUS OFF; inspect hardware and reset after repair.");
    }
  }
  if (txFailed) {
    Serial.printf("[WARN] CAN TX failed on PID 0x%02X\n", pid);
    consecutiveTxFailures++;
  } else if (got || (alerts & TWAI_ALERT_TX_SUCCESS)) {
    consecutiveTxFailures = 0;
  }
  if (consecutiveTxFailures >= 3) {
    paused = true;
    Serial.println("[STOP] Three consecutive CAN TX failures. Polling paused.");
  }

  if (!got) return false;
  if (bitmapUnion != nullptr) *bitmapUnion = unionMask;
  else memcpy(result, candidate, 4);
  return true;
}

bool pidSupported(uint8_t pid) {
  if (pid == 0 || pid > 0x60) return false;
  uint8_t group = (pid - 1) / 32;
  uint8_t bit = 31 - ((pid - 1) % 32);
  return knownBits[group] && ((supportedBits[group] & (1UL << bit)) != 0);
}

void discoverPIDs() {
  rescanRequested = false;
  Serial.println("\nScanning supported OBD-II Mode 01 PIDs...");
  for (int group = 0; group < 3; group++) {
    supportedBits[group] = 0;
    knownBits[group] = false;
  }

  for (int group = 0; group < 3 && !paused; group++) {
    if (group > 0 && (!knownBits[group - 1] ||
        (supportedBits[group - 1] & 1UL) == 0)) break;

    uint8_t unused[4] = {0};
    uint32_t mask = 0;
    if (queryPID((uint8_t)(group * 0x20), 4, unused, &mask)) {
      knownBits[group] = true;
      supportedBits[group] = mask;
      Serial.printf("PIDs 0x%02X-0x%02X bitmap: 0x%08lX\n",
        group * 0x20 + 1, group * 0x20 + 0x20,
        (unsigned long)mask);
    } else {
      Serial.printf("No supported-PID response for group 0x%02X\n", group * 0x20);
      break;
    }
    delay(INTER_REQUEST_MS);
  }

  int count = 0;
  for (size_t i = 0; i < METRIC_COUNT; i++) {
    metrics[i].supported = pidSupported(metrics[i].pid);
    metrics[i].valid = false;
    if (metrics[i].supported) count++;
  }
  Serial.printf("%d of %u selected parameters advertised as supported.\n",
    count, (unsigned)METRIC_COUNT);
  if (count == 0) {
    paused = true;
    Serial.println("[STOP] No supported metrics detected. Check ignition and OBD connection.");
  }
}

float decodeValue(uint8_t pid, const uint8_t b[4]) {
  const float A = b[0];
  const float AB = (float)((uint16_t)b[0] << 8 | b[1]);
  switch (pid) {
    case 0x0C: return AB / 4.0f;                       // engine RPM
    case 0x0D: return A;                               // vehicle speed
    case 0x05: case 0x0F: case 0x46: case 0x5C:
      return A - 40.0f;                                // temperatures C
    case 0x11: case 0x49: case 0x04: case 0x2F:
      return A * 100.0f / 255.0f;                      // percent
    case 0x43: return AB * 100.0f / 255.0f;            // absolute load
    case 0x10: return AB / 100.0f;                     // MAF g/s
    case 0x0B: case 0x33: return A;                    // absolute pressure kPa
    case 0x06: case 0x07: return (A - 128.0f) * 100.0f / 128.0f;
    case 0x0E: return A / 2.0f - 64.0f;               // timing advance deg
    case 0x42: return AB / 1000.0f;                   // ECM voltage
    case 0x5E: return AB / 20.0f;                     // fuel rate L/h
    case 0x1F: return AB;                              // runtime seconds
    default: return 0;
  }
}

void pollAndPrint() {
  snapshotNumber++;
  uint32_t nowSec = millis() / 1000;
  int validCount = 0;

  for (size_t i = 0; i < METRIC_COUNT; i++) {
    processCommands();
    if (paused) return;
    Metric &m = metrics[i];
    m.valid = false; // never display stale data as current
    if (!m.supported) continue;
    uint8_t data[4] = {0};
    if (queryPID(m.pid, m.bytesNeeded, data)) {
      m.value = decodeValue(m.pid, data);
      m.valid = true;
      validCount++;
    }
    delay(INTER_REQUEST_MS); // rate-limit requests
  }

  Serial.printf("\n========== BMW X1 LIVE DATA #%lu | uptime %lu s ==========\n",
    (unsigned long)snapshotNumber, (unsigned long)nowSec);
  for (size_t i = 0; i < METRIC_COUNT; i++) {
    const Metric &m = metrics[i];
    Serial.printf("PID 0x%02X  %-28s : ", m.pid, m.name);
    if (!m.supported) Serial.println("Not supported");
    else if (!m.valid) Serial.println("No response this sweep");
    else {
      Serial.print(m.value, m.decimals);
      Serial.print(' ');
      Serial.println(m.unit);
    }
  }
  Serial.printf("Valid: %d/%u selected PIDs\n", validCount, (unsigned)METRIC_COUNT);
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) {
    Serial.printf("CAN: busErrors=%lu txFailed=%lu rxMissed=%lu txErr=%lu rxErr=%lu\n",
      (unsigned long)st.bus_error_count, (unsigned long)st.tx_failed_count,
      (unsigned long)st.rx_missed_count, (unsigned long)st.tx_error_counter,
      (unsigned long)st.rx_error_counter);
    if (st.state != TWAI_STATE_RUNNING) {
      paused = true;
      Serial.println("[STOP] CAN controller no longer running.");
    }
  }
  Serial.println("============================================================\n");
}

void setup() {
  Serial.begin(115200);
  delay(1300);
  Serial.println("\nESP32-S3 BMW X1: 20-PARAMETER LIVE OBD-II MONITOR");
  Serial.println("Classical CAN 500 kbps; GPIO4 TX, GPIO5 RX");
  Serial.println("Standard read-only Mode 01; no actuator/write commands.");
  printHelp();

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 128;
  g.tx_queue_len = 5;
  g.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_OFF;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK || twai_start() != ESP_OK) {
    paused = true;
    Serial.println("[FATAL] CAN initialization failed. Check ESP32 board selection.");
    return;
  }
  Serial.println("CAN initialized. Starting support scan...");
  lastSnapshotStart = millis() - SNAPSHOT_PERIOD_MS;
}

void loop() {
  processCommands();
  if (rescanRequested && !paused) {
    discoverPIDs();
    lastSnapshotStart = millis() - SNAPSHOT_PERIOD_MS;
  }
  if (!paused && (uint32_t)(millis() - lastSnapshotStart) >= SNAPSHOT_PERIOD_MS) {
    lastSnapshotStart = millis();
    pollAndPrint();
  }
  delay(10);
}