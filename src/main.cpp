// =============================================================================
// Apex GPS timer: XIAO ESP32-C6 + u-blox M10 on I2C (SDA=D4/GPIO22, SCL=D5/GPIO23)
//
// Sends every GPS solution to the phone app over the board's own Wi-Fi, and to USB:
//   G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,
//     hacc_m,vacc_m,sacc_mps,pdop,utc_ms
// Compared with XIAO-C6-GPS-IMU: adds vertical speed (road slope) and UTC time,
// starts in the fast mode, keeps the chosen mode across power cycles, updates over
// Wi-Fi, and leaves out the IMU stream, which the app doesn't need.
// =============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <Update.h>
#include <WebServer.h>
#include <Wire.h>

#include "config.h"
#include "wifi_host.h"

static const uint8_t  PIN_SDA = 22, PIN_SCL = 23;
static const uint8_t  GPS_ADDR = 0x42;
// Fast: GPS satellites only, 18 Hz (the M10's limit for one system). Normal: all systems, 10 Hz.
static const uint8_t  HZ_FAST = 18, HZ_NORMAL = 10;
static const uint16_t WAIT_MS = 300;
static const uint32_t RETRY_MS = 5000, SILENCE_MS = 5000;

static const uint32_t GNSS_KEYS[] = {UBLOX_CFG_SIGNAL_GAL_ENA, UBLOX_CFG_SIGNAL_BDS_ENA,
                                     UBLOX_CFG_SIGNAL_GLO_ENA, UBLOX_CFG_SIGNAL_QZSS_ENA};
static uint8_t gnssDefault[4] = {1, 1, 0, 1};

static SFE_UBLOX_GNSS gnss;
static Preferences prefs;
static WebServer web(80);
static bool wifiOk = false, gpsOk = false, fast = true, knowDefaults = false;
static uint8_t rateHz = HZ_FAST;
static uint16_t i2cKhz = 100;
static uint32_t lastTryMs = 0, lastPvtMs = 0, statMs = 0, statGps = 0, statLoopUs = 0;
static char line[240];

static void emit(const char *s) {
  size_t n = strlen(s);
  // Plugged into a PC that isn't reading, a full USB buffer would hold up the whole loop: drop the line.
  if (!Serial || (size_t)Serial.availableForWrite() >= n) Serial.write((const uint8_t *)s, n);
  WifiHost::write(s, n);
}

static void printHeader() {
  emit("#cols G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,hacc_m,vacc_m,sacc_mps,pdop,utc_ms\n");
  snprintf(line, sizeof(line), "# cfg fw=" APEX_FW " gps_hz=%u gnss=%s gps=%s i2c_khz=%u\n", rateHz, fast ? "gps_only" : "all", gpsOk ? "ok" : "missing", i2cKhz);
  emit(line);
}

// ---------------------------------------------------------------- GPS set-up
// Everything goes to the receiver's RAM only; a power cycle restores its defaults.
static bool applyGnss(bool gpsOnly) {
  bool ok = gnss.newCfgValset(VAL_LAYER_RAM);
  for (int i = 0; i < 4; i++) ok &= gnss.addCfgValset8(GNSS_KEYS[i], gpsOnly ? 0 : gnssDefault[i]);
  return gnss.sendCfgValset(WAIT_MS) && ok;
}

// An ACK can time out while the receiver re-acquires even though the change was made: ask it.
static void readBack() {
  uint8_t hz = 0, gal = 1, bds = 1;
  if (gnss.getNavigationFrequency(&hz, VAL_LAYER_RAM, WAIT_MS) && hz) rateHz = hz;
  if (gnss.getVal8(UBLOX_CFG_SIGNAL_GAL_ENA, &gal, VAL_LAYER_RAM, WAIT_MS) &&
      gnss.getVal8(UBLOX_CFG_SIGNAL_BDS_ENA, &bds, VAL_LAYER_RAM, WAIT_MS))
    fast = !gal && !bds;
}

// Drop systems before raising the rate; lower the rate before adding them back.
static void setMode(bool wantFast) {
  const uint8_t hz = wantFast ? HZ_FAST : HZ_NORMAL;
  for (int attempt = 0; attempt < 3; attempt++) {
    bool ok = wantFast ? applyGnss(true) && gnss.setNavigationFrequency(hz, VAL_LAYER_RAM, WAIT_MS)
                       : gnss.setNavigationFrequency(hz, VAL_LAYER_RAM, WAIT_MS) && applyGnss(false);
    if (ok) { fast = wantFast; rateHz = hz; break; }
  }
  readBack();
  if (fast != wantFast || rateHz != hz) emit("# WARN gps mode change incomplete, try again\n");
}

static void setupGps() {
  lastTryMs = millis();
  gpsOk = false;
  Wire.beginTransmission(GPS_ADDR);
  if (Wire.endTransmission() || !gnss.begin(Wire, GPS_ADDR, WAIT_MS)) { emit("# ERROR gps not found\n"); return; }
  gnss.setI2CTransactionSize(128);
  // The receiver's own set of systems, read once before we change it. After an ESP32-only
  // restart the receiver may still be GPS-only: then keep the built-in list.
  if (!knowDefaults) {
    uint8_t v[4];
    bool ok = true;
    for (int i = 0; i < 4; i++) ok = ok && gnss.getVal8(GNSS_KEYS[i], &v[i], VAL_LAYER_RAM, WAIT_MS);
    if (ok) { knowDefaults = true; if (v[0] || v[1] || v[2]) memcpy(gnssDefault, v, sizeof(v)); }
  }
  bool ok = gnss.setI2COutput(COM_TYPE_UBX, VAL_LAYER_RAM, WAIT_MS);
  setMode(fast);
  ok &= gnss.setDynamicModel(DYN_MODEL_AUTOMOTIVE, VAL_LAYER_RAM, WAIT_MS);
  ok &= gnss.setAutoPVT(true, VAL_LAYER_RAM, WAIT_MS);
  emit(ok ? "# gps ok\n" : "# WARN gps answered but some settings failed\n");
  gpsOk = true;
  lastPvtMs = millis();
}

// ---------------------------------------------------------------- GPS data
static int fmtDeg7(char *b, size_t n, int32_t v) {
  uint32_t a = v < 0 ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
  return snprintf(b, n, "%s%lu.%07lu", v < 0 ? "-" : "", (unsigned long)(a / 10000000UL), (unsigned long)(a % 10000000UL));
}

// Days since 1970-01-01 of a calendar date.
static int64_t daysOf(int y, int m, int d) {
  y -= m <= 2;
  const int era = y / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return (int64_t)era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}

static int64_t utcMs(const UBX_NAV_PVT_data_t &d) {
  if (!d.valid.bits.validDate || !d.valid.bits.validTime || !d.valid.bits.fullyResolved) return 0;
  return ((daysOf(d.year, d.month, d.day) * 24 + d.hour) * 60 + d.min) * 60000LL + d.sec * 1000LL + (d.nano >= 0 ? d.nano + 500000 : d.nano - 500000) / 1000000;
}

static void pollGps(uint32_t now) {
  if (!gpsOk) { if (now - lastTryMs >= RETRY_MS) { setupGps(); printHeader(); } return; }
  gnss.checkUblox();
  if (gnss.getPVT(0)) {                       // auto-PVT: only says whether there is a new one
    const uint32_t t = micros();
    const UBX_NAV_PVT_data_t &d = gnss.packetUBXNAVPVT->data;
    gnss.packetUBXNAVPVT->moduleQueried.moduleQueried1.all = 0;
    gnss.packetUBXNAVPVT->moduleQueried.moduleQueried2.all = 0;
    lastPvtMs = now;
    statGps++;
    char lat[16], lon[16];
    fmtDeg7(lat, sizeof(lat), d.lat);
    fmtDeg7(lon, sizeof(lon), d.lon);
    // a solution the receiver itself doesn't trust is reported as no fix
    snprintf(line, sizeof(line), "G,%lu,%lu,%u,%u,%s,%s,%.2f,%.3f,%.2f,%.3f,%.2f,%.2f,%.3f,%.2f,%lld\n",
             (unsigned long)t, (unsigned long)d.iTOW, d.flags.bits.gnssFixOK ? d.fixType : 0, d.numSV, lat, lon,
             d.hMSL / 1000.0, d.gSpeed / 1000.0, d.headMot / 1e5, d.velD / 1000.0,
             d.hAcc / 1000.0, d.vAcc / 1000.0, d.sAcc / 1000.0, d.pDOP / 100.0, (long long)utcMs(d));
    emit(line);
  } else if (now - lastPvtMs >= SILENCE_MS) {
    emit("# WARN gps silent, starting it again\n");
    setupGps();
    printHeader();
  }
}

// ---------------------------------------------------------------- commands: h header, F fast, N normal
static void onCmd(char c) {
  if (c == 'h') printHeader();
  else if (c == 'F' || c == 'N') {
    const bool want = c == 'F';
    prefs.putBool("fast", want);
    if (gpsOk) setMode(want); else fast = want;
    printHeader();
  }
}

// ---------------------------------------------------------------- update over Wi-Fi: http://192.168.4.1/
static const char PAGE[] =
    "<!doctype html><meta name=viewport content='width=device-width'><title>Apex</title>"
    "<body style='font-family:sans-serif;max-width:420px;margin:40px auto;padding:0 16px'>"
    "<h2>Apex GPS timer</h2><p>Firmware " APEX_FW "</p><form method=post action=/update enctype=multipart/form-data>"
    "<input type=file name=f accept=.bin required><p><button>Install update</button></form>"
    "<p>Choose firmware.bin and keep the power on until it says done.";
static bool updStarted = false, updOk = false;

static void setupWeb() {
  web.on("/", HTTP_GET, [] { web.send(200, "text/html", PAGE); });
  web.on("/update", HTTP_POST,
    [] {
      web.sendHeader("Connection", "close");
      if (updOk) { web.send(200, "text/plain", "Done. The board is restarting."); delay(500); ESP.restart(); }
      else web.send(500, "text/plain", String("Update failed: ") + (updStarted ? Update.errorString() : "no file") + ". The old firmware is still in place.");
      updStarted = false;
    },
    [] {
      HTTPUpload &u = web.upload();
      if (u.status == UPLOAD_FILE_START) { updOk = false; updStarted = true; Update.begin(UPDATE_SIZE_UNKNOWN); }
      else if (u.status == UPLOAD_FILE_WRITE) { if (Update.isRunning()) Update.write(u.buf, u.currentSize); }
      else if (u.status == UPLOAD_FILE_END) updOk = Update.isRunning() && Update.end(true);
      else if (u.status == UPLOAD_FILE_ABORTED) Update.abort();
    });
  web.begin();
}

// ----------------------------------------------------------------
void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(921600);
  Serial.setTxTimeoutMs(1);          // not 0: the core's retry counter then wraps and it waits forever
  prefs.begin("apex", false);
  fast = prefs.getBool("fast", true);
  rateHz = fast ? HZ_FAST : HZ_NORMAL;

  // External pull-ups on the bus allow 400 kHz; without them the internal ones only manage 100 kHz.
  pinMode(PIN_SDA, INPUT_PULLDOWN);
  pinMode(PIN_SCL, INPUT_PULLDOWN);
  // A restart in the middle of a transfer leaves the receiver holding a line low: clock it free first.
  bool pullups = false;
  for (int i = 0; i < 20 && !pullups; i++) {
    delayMicroseconds(200);
    pullups = digitalRead(PIN_SDA) && digitalRead(PIN_SCL);
    if (pullups) break;
    pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(10);
    pinMode(PIN_SCL, INPUT_PULLDOWN);
  }
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  i2cKhz = pullups ? 400 : 100;
  Wire.begin(PIN_SDA, PIN_SCL, i2cKhz * 1000UL);
  Wire.setTimeOut(20);

  wifiOk = WifiHost::begin();
  if (wifiOk) setupWeb();
  emit(wifiOk ? "# boot " APEX_FW " wifi=" APEX_SSID "\n" : "# ERROR wifi start failed\n");
  if (!pullups) emit("# WARN i2c has no external pull-ups, running slowly\n");
  setupGps();
  printHeader();
  statMs = millis();
}

void loop() {
  const uint32_t t0 = micros(), now = millis();
  while (Serial.available()) onCmd((char)Serial.read());
  pollGps(now);
  if (wifiOk) {
    WifiHost::poll(onCmd);
    if (WifiHost::takeNewClient()) printHeader();
    web.handleClient();
  }
  if (now - statMs >= 1000) {
    statMs += 1000;
    snprintf(line, sizeof(line), "# stat gps_hz=%lu loop_max_us=%lu\n", (unsigned long)statGps, (unsigned long)statLoopUs);
    emit(line);
    WifiHost::statLine(line, sizeof(line));
    emit(line);
    statGps = statLoopUs = 0;
  }
  const uint32_t dt = micros() - t0;
  if (dt > statLoopUs) statLoopUs = dt;
  delay(1);
}