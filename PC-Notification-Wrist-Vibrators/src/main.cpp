/*
 * Wrist notification buzzer
 * Seeed XIAO nRF52840 + DRV2605L (I2C) + 10 mm ERM coin motor
 *
 * The PC writes one byte to the "buzz" BLE characteristic and the band plays a pattern.
 *
 *   Service   7a1e0001-5c3b-4c8e-9f2a-6b1d2c3e4f50
 *   Buzz chr  7a1e0002-5c3b-4c8e-9f2a-6b1d2c3e4f50   (write / write-without-response)
 *
 *   0x01                         notification: max strength, 0.5 s on / 0.1 s off, x3
 *   0x00                         stop
 *   0x02 cnt on10 off10 str      custom: cnt pulses, on/off in 10 ms units, strength 0..127
 *
 * Standard Battery Service (0x180F) reports battery %.
 *
 * USB serial test commands (115200): b = notification pattern, t = short tap,
 * s = stop, v = battery, i = status, h = help.
 *
 * Wiring: 3V3->VIN, GND->GND, D4->SDA, D5->SCL, OUT+/OUT- -> motor.
 */
#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <Adafruit_DRV2605.h>

// ---------------------------------------------------------------- settings
static const char*    DEVICE_NAME      = "WristBuzz";

// Notification pattern requested: max vibration, 0.5 s on, 0.1 s off, three times
static const uint8_t  NOTIFY_COUNT     = 3;
static const uint16_t NOTIFY_ON_MS     = 500;
static const uint16_t NOTIFY_OFF_MS    = 100;
static const uint8_t  MAX_STRENGTH     = 0x7F;   // full scale in signed RTP mode

// DRV2605L overdrive clamp, ERM open loop: V = OD_CLAMP * 21.59 mV.
// 0xFF asks for ~5.5 V, so the output is simply limited by the 3.3 V supply = maximum.
// Lower it (e.g. 0x8C = ~3.0 V) if the motor gets hot or is too loud.
static const uint8_t  OD_CLAMP         = 0xFF;

// BLE link: ask the PC for a slow connection to save battery.
// 100 ms interval, skip up to 4 events -> worst-case ~0.5 s from PC write to buzz.
static const uint16_t CONN_INTERVAL_MS = 100;
static const uint16_t CONN_LATENCY     = 4;
static const uint16_t CONN_TIMEOUT_MS  = 6000;

static const uint32_t BATTERY_PERIOD_MS = 60000;

// ---------------------------------------------------------------- BLE objects
// 128-bit UUIDs, least-significant byte first
static const uint8_t SVC_UUID[16] = {0x50, 0x4f, 0x3e, 0x2c, 0x1d, 0x6b, 0x2a, 0x9f,
                                     0x8e, 0x4c, 0x3b, 0x5c, 0x01, 0x00, 0x1e, 0x7a};
static const uint8_t CHR_UUID[16] = {0x50, 0x4f, 0x3e, 0x2c, 0x1d, 0x6b, 0x2a, 0x9f,
                                     0x8e, 0x4c, 0x3b, 0x5c, 0x02, 0x00, 0x1e, 0x7a};

BLEService        buzzSvc(SVC_UUID);
BLECharacteristic buzzChr(CHR_UUID);
BLEDis            bledis;
BLEBas            blebas;

Adafruit_DRV2605  drv;
bool              drvOk = false;

// ---------------------------------------------------------------- patterns
struct Pattern {
  uint8_t  count;     // 0 = stop
  uint16_t onMs;
  uint16_t offMs;
  uint8_t  strength;  // 0..127
};

static const Pattern NOTIFY_PATTERN = {NOTIFY_COUNT, NOTIFY_ON_MS, NOTIFY_OFF_MS, MAX_STRENGTH};
static const Pattern TAP_PATTERN    = {1, 150, 0, MAX_STRENGTH};
static const Pattern STOP_PATTERN   = {0, 0, 0, 0};

// BLE callbacks run in the Bluefruit task; they only queue a pattern, loop() plays it.
static QueueHandle_t patternQueue;

static volatile uint16_t connHandle = BLE_CONN_HANDLE_INVALID;
static volatile uint32_t connectedAt = 0;
static volatile bool     connParamsRequested = false;
static uint32_t          lastBatteryMs = 0;

static void queuePattern(const Pattern& p) {
  xQueueOverwrite(patternQueue, &p);   // newest command wins
}

// ---------------------------------------------------------------- motor
static void motorWake() {
  if (!drvOk) return;
  drv.writeRegister8(DRV2605_REG_MODE, DRV2605_MODE_REALTIME);  // clears STANDBY bit
  drv.setRealtimeValue(0);
}

static void motorSleep() {
  if (!drvOk) return;
  drv.setRealtimeValue(0);
  drv.writeRegister8(DRV2605_REG_MODE, 0x40 | DRV2605_MODE_REALTIME);  // STANDBY
}

static void motorSet(uint8_t strength) {
  if (!drvOk) return;
  drv.setRealtimeValue(strength > 0x7F ? 0x7F : strength);
}

static void handleSerial();

// Wait ms, but return early (true) if a new pattern arrives (BLE or serial); it is written to *next.
static bool waitInterruptible(uint32_t ms, Pattern* next) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    uint32_t left = ms - (millis() - start);
    if (xQueueReceive(patternQueue, next, pdMS_TO_TICKS(left < 20 ? left : 20)) == pdTRUE) return true;
    handleSerial();   // serial commands queue a pattern, picked up on the next pass
  }
  return false;
}

// Plays p. Returns true if it was interrupted by a new pattern (stored in *next).
static bool playPattern(const Pattern& p, Pattern* next) {
  if (p.count == 0) {
    motorSleep();
    return false;
  }
  motorWake();
  for (uint8_t i = 0; i < p.count; i++) {
    motorSet(p.strength);
    if (waitInterruptible(p.onMs, next)) { motorSleep(); return true; }
    motorSet(0);
    if (i + 1 < p.count && waitInterruptible(p.offMs, next)) { motorSleep(); return true; }
  }
  motorSleep();
  return false;
}

static bool setupDrv() {
  if (!drv.begin()) return false;          // also selects ERM + open loop
  drv.useERM();
  drv.writeRegister8(DRV2605_REG_OVERDRIVE, 0);
  drv.writeRegister8(0x17, OD_CLAMP);      // OD_CLAMP register
  uint8_t c3 = drv.readRegister8(DRV2605_REG_CONTROL3);
  c3 |= 0x20;                              // ERM_OPEN_LOOP
  c3 &= ~0x08;                             // DATA_FORMAT_RTP = signed (0x7F = full forward)
  drv.writeRegister8(DRV2605_REG_CONTROL3, c3);
  drv.setMode(DRV2605_MODE_REALTIME);
  motorSleep();
  return true;
}

// ---------------------------------------------------------------- battery
// XIAO: VBAT -> 1M / 510k divider -> P0.31, low side switched by P0.14 (VBAT_ENABLE).
// P0.14 is kept LOW all the time: if it is HIGH, P0.31 sees the full battery voltage.
static uint16_t readBatteryMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_VBAT);
  float adc = sum / 8.0f;
  return (uint16_t)(adc * 3600.0f / 4095.0f * (1510.0f / 510.0f));
}

static uint8_t batteryPercent(uint16_t mv) {
  // rough LiPo discharge curve at light load
  static const uint16_t MV[]  = {3300, 3500, 3600, 3700, 3750, 3800, 3900, 4000, 4100, 4200};
  static const uint8_t  PCT[] = {   0,    5,   10,   20,   30,   45,   60,   75,   90,  100};
  if (mv <= MV[0]) return 0;
  for (int i = 1; i < 10; i++) {
    if (mv <= MV[i]) return PCT[i - 1] + (uint32_t)(mv - MV[i - 1]) * (PCT[i] - PCT[i - 1]) / (MV[i] - MV[i - 1]);
  }
  return 100;
}

static void updateBattery() {
  uint16_t mv = readBatteryMv();
  blebas.write(batteryPercent(mv));
}

// ---------------------------------------------------------------- BLE callbacks
static void onBuzzWrite(uint16_t, BLECharacteristic*, uint8_t* data, uint16_t len) {
  if (len == 0) return;
  switch (data[0]) {
    case 0x00: queuePattern(STOP_PATTERN); break;
    case 0x01: queuePattern(NOTIFY_PATTERN); break;
    case 0x02:
      if (len >= 5) {
        Pattern p = {data[1], (uint16_t)(data[2] * 10), (uint16_t)(data[3] * 10), data[4]};
        if (p.count > 10) p.count = 10;
        queuePattern(p);
      }
      break;
    default: break;
  }
}

static void onConnect(uint16_t conn) {
  connHandle = conn;
  connectedAt = millis();
  connParamsRequested = false;
}

static void onDisconnect(uint16_t, uint8_t reason) {
  connHandle = BLE_CONN_HANDLE_INVALID;
  queuePattern(STOP_PATTERN);
  (void)reason;
}

static void setupBle() {
  Bluefruit.autoConnLed(false);            // no blue LED: saves power
  Bluefruit.configPrphBandwidth(BANDWIDTH_LOW);
  Bluefruit.begin();
  Bluefruit.setTxPower(0);                 // dBm; raise to 4 if range is poor
  Bluefruit.setName(DEVICE_NAME);
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);
  Bluefruit.Periph.setConnIntervalMS(CONN_INTERVAL_MS, CONN_INTERVAL_MS + 25);
  Bluefruit.Periph.setConnSlaveLatency(CONN_LATENCY);
  Bluefruit.Periph.setConnSupervisionTimeoutMS(CONN_TIMEOUT_MS);

  bledis.setManufacturer("Chula HW project");
  bledis.setModel("WristBuzz v1");
  bledis.begin();

  blebas.begin();

  buzzSvc.begin();
  buzzChr.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  buzzChr.setPermission(SECMODE_NO_ACCESS, SECMODE_OPEN);
  buzzChr.setMaxLen(8);
  buzzChr.setWriteCallback(onBuzzWrite);
  buzzChr.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(buzzSvc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 1636);   // 20 ms fast, ~1 s slow (0.625 ms units)
  Bluefruit.Advertising.setFastTimeout(30);      // fast for 30 s, then slow
  Bluefruit.Advertising.start(0);                // advertise forever
}

// After the PC has finished service discovery, ask for the slow, low-power link.
static void maybeRequestConnParams() {
  uint16_t conn = connHandle;
  if (conn == BLE_CONN_HANDLE_INVALID || connParamsRequested) return;
  if (millis() - connectedAt < 5000) return;
  connParamsRequested = true;
  ble_gap_conn_params_t prm = {
    .min_conn_interval = (uint16_t)(CONN_INTERVAL_MS * 4 / 5),         // 1.25 ms units
    .max_conn_interval = (uint16_t)((CONN_INTERVAL_MS + 25) * 4 / 5),
    .slave_latency     = CONN_LATENCY,
    .conn_sup_timeout  = (uint16_t)(CONN_TIMEOUT_MS / 10),
  };
  sd_ble_gap_conn_param_update(conn, &prm);
}

// ---------------------------------------------------------------- serial test
static void printHelp() {
  Serial.println(F("Commands: b=notification buzz  t=short tap  s=stop  v=battery  i=status  h=help"));
}

static void printStatus() {
  Serial.printf("DRV2605L: %s", drvOk ? "OK" : "NOT FOUND");
  if (drvOk) Serial.printf("  (status reg 0x%02X)", drv.readRegister8(DRV2605_REG_STATUS));
  Serial.println();
  uint16_t conn = connHandle;
  if (conn != BLE_CONN_HANDLE_INVALID) {
    BLEConnection* c = Bluefruit.Connection(conn);
    if (c) {
      Serial.printf("BLE: connected, interval %.2f ms, latency %u, timeout %u ms\n",
                    c->getConnectionInterval() * 1.25f, c->getSlaveLatency(), c->getSupervisionTimeout() * 10);
    } else {
      Serial.println("BLE: connected");
    }
  } else {
    Serial.println("BLE: advertising");
  }
  uint16_t mv = readBatteryMv();
  Serial.printf("Battery: %u mV (%u%%)\n", mv, batteryPercent(mv));
}

static void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    switch (ch) {
      case 'b': Serial.println("buzz: notification pattern"); queuePattern(NOTIFY_PATTERN); break;
      case 't': Serial.println("buzz: tap");                  queuePattern(TAP_PATTERN);    break;
      case 's': Serial.println("stop");                       queuePattern(STOP_PATTERN);   break;
      case 'v': { uint16_t mv = readBatteryMv(); Serial.printf("Battery: %u mV (%u%%)\n", mv, batteryPercent(mv)); } break;
      case 'i': printStatus(); break;
      case 'h': case '?': printHelp(); break;
      default: break;
    }
  }
}

// ---------------------------------------------------------------- main
void setup() {
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);
  analogReference(AR_DEFAULT);   // 3.6 V full scale
  analogReadResolution(12);
  analogSampleTime(40);          // us; the 1M/510k divider is high impedance, 3 us default reads wrong

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);   // short wait so boot messages show

  patternQueue = xQueueCreate(1, sizeof(Pattern));

  Wire.begin();
  drvOk = setupDrv();
  setupBle();
  updateBattery();
  lastBatteryMs = millis();

  Serial.println("\nWristBuzz firmware");
  printStatus();
  printHelp();

  if (drvOk) queuePattern(TAP_PATTERN);   // short buzz at boot = motor + driver work
}

void loop() {
  Pattern p;
  // Sleeps here (FreeRTOS idle -> CPU off) until a pattern arrives or 50 ms pass.
  if (xQueueReceive(patternQueue, &p, pdMS_TO_TICKS(50)) == pdTRUE) {
    Pattern next;
    while (playPattern(p, &next)) p = next;
  }

  handleSerial();
  maybeRequestConnParams();

  if (millis() - lastBatteryMs > BATTERY_PERIOD_MS) {
    lastBatteryMs = millis();
    updateBattery();
  }
}
