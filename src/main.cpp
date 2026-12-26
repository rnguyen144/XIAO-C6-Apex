// =============================================================================
// Apex GPS timer: XIAO ESP32-C6 + u-blox M10 on I2C (SDA=D4/GPIO22, SCL=D5/GPIO23)
//
// Sends every GPS solution to the phone app over the board's own Wi-Fi, and to USB:
//   G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,
//     hacc_m,vacc_m,sacc_mps,pdop,utc_ms,vel_north_mps,vel_east_mps,corrected
// and the motion sensor, about 100 times a second (the app puts the two together):
//   I,t_us,ax,ay,az,gx,gy,gz            m/s2, deg/s, sensor axes, same clock as G lines
// and what the OBD board reads from the car, if there is one (XIAO-C6-Apex-OBD), on the same clock:
//   O,t_us,tx,request,answer            hex
// Compared with XIAO-C6-GPS-IMU: adds vertical speed (road slope) and UTC time,
// starts with GPS + Galileo, keeps the chosen mode across power cycles, updates over
// Wi-Fi, and passes satellite orbit data from the app on to the receiver.
// =============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

#include "config.h"
#include "imu.h"
#include "wifi_host.h"

static const uint8_t  PIN_SDA = 22, PIN_SCL = 23;
static const uint8_t  GPS_ADDR = 0x42;
// The receiver's limits (SAM-M10Q data sheet, table 1 and 2): one system 18 Hz, GPS + Galileo 10 Hz,
// all four only 5 Hz. Asked for more it falls behind and drops messages.
// Fast: GPS only, 18 Hz. Normal: GPS + Galileo, 10 Hz.
static const uint8_t  HZ_FAST = 18, HZ_NORMAL = 10;
// Without a fix the search takes all the receiver's time, and at full rate it can't even report what it
// hears. So it searches slowly and goes to full rate once it has a steady fix.
static const uint8_t  HZ_SEARCH = 2;
static const uint32_t STEADY_MS = 2000, LOST_MS = 30000;
static const uint16_t WAIT_MS = 300;
static const uint32_t RETRY_MS = 5000, SILENCE_MS = 5000;

static const uint32_t GNSS_KEYS[] = {UBLOX_CFG_SIGNAL_GAL_ENA, UBLOX_CFG_SIGNAL_BDS_ENA,
                                     UBLOX_CFG_SIGNAL_GLO_ENA, UBLOX_CFG_SIGNAL_QZSS_ENA};
static const uint8_t GNSS_NORMAL[4] = {1, 0, 0, 1}, GNSS_FAST[4] = {0, 0, 0, 0};

static SFE_UBLOX_GNSS gnss;
static Preferences prefs;
static WebServer web(80);
static bool wifiOk = false, gpsOk = false, fast = true, searching = false;
static uint8_t rateHz = HZ_FAST;
static uint16_t i2cKhz = 100;
static uint32_t lastTryMs = 0, lastPvtMs = 0, fixMs = 0, noFixMs = 0, statMs = 0, statGps = 0, statLoopUs = 0;
static char line[240];
static const char *imuName = "none";

static void emit(const char *s) {
  size_t n = strlen(s);
  // Plugged into a PC that isn't reading, a full USB buffer would hold up the whole loop: drop the line.
  if (!Serial || (size_t)Serial.availableForWrite() >= n) Serial.write((const uint8_t *)s, n);
  WifiHost::write(s, n);
}

static void printHeader() {
  emit("#cols G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,hacc_m,vacc_m,sacc_mps,pdop,utc_ms,vel_north_mps,vel_east_mps,corrected\n");
  emit("#cols I,t_us,ax,ay,az,gx,gy,gz\n");
  emit("#cols O,t_us,tx,request,answer\n");
  snprintf(line, sizeof(line), "# cfg fw=" APEX_FW " gps_hz=%u gnss=%s gps=%s i2c_khz=%u searching=%d imu=%s\n", rateHz, fast ? "gps_only" : "gps_galileo", gpsOk ? "ok" : "missing", i2cKhz, searching, imuName);
  emit(line);
}

// ---------------------------------------------------------------- GPS set-up
// Everything goes to the receiver's RAM only; a power cycle restores its defaults.
static bool gnssIs(const uint8_t *want) {
  uint8_t v;
  for (int i = 0; i < 4; i++) if (!gnss.getVal8(GNSS_KEYS[i], &v, VAL_LAYER_RAM, WAIT_MS) || v != want[i]) return false;
  return true;
}
// Changing the systems makes the receiver start its search again, so only when they differ.
static bool applyGnss(bool gpsOnly) {
  const uint8_t *want = gpsOnly ? GNSS_FAST : GNSS_NORMAL;
  if (gnssIs(want)) return true;
  bool ok = gnss.newCfgValset(VAL_LAYER_RAM);
  for (int i = 0; i < 4; i++) ok &= gnss.addCfgValset8(GNSS_KEYS[i], want[i]);
  ok = gnss.sendCfgValset(WAIT_MS) && ok;
  delay(500);                                  // it doesn't answer while it restarts
  return ok || gnssIs(want);
}

// An ACK can time out while the receiver re-acquires even though the change was made: ask it.
static void readBack() {
  uint8_t hz = 0, gal = 1;
  if (gnss.getNavigationFrequency(&hz, VAL_LAYER_RAM, WAIT_MS) && hz) rateHz = hz;
  if (gnss.getVal8(UBLOX_CFG_SIGNAL_GAL_ENA, &gal, VAL_LAYER_RAM, WAIT_MS)) fast = !gal;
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

// One setting, tried again when its answer got lost among the position messages.
template <typename F> static bool setting(const char *what, F f) {
  for (int i = 0; i < 4; i++) if (f()) return true;
  snprintf(line, sizeof(line), "# WARN gps setting failed: %s\n", what);
  emit(line);
  return false;
}

// Satellite reports ("# sky") are off in a fast drive: the receiver has no time to spare there.
static void setSearching(bool on) {
  searching = on;
  setting("rate", [] { return gnss.setNavigationFrequency(searching ? HZ_SEARCH : rateHz, VAL_LAYER_RAM, WAIT_MS); });
  setting("satellite messages", [] { return gnss.setAutoNAVSATrate(searching ? 4 : fast ? 0 : 20, false, VAL_LAYER_RAM, WAIT_MS); });
  fixMs = noFixMs = millis();
}

static void setupGps() {
  lastTryMs = millis();
  gpsOk = false;
  Wire.beginTransmission(GPS_ADDR);
  if (Wire.endTransmission() || !gnss.begin(Wire, GPS_ADDR, WAIT_MS)) { emit("# ERROR gps not found\n"); return; }
  gnss.setI2CTransactionSize(128);
  bool ok = setting("output", [] { return gnss.setI2COutput(COM_TYPE_UBX, VAL_LAYER_RAM, WAIT_MS); });
  setMode(fast);
  ok &= setting("car mode", [] { return gnss.setDynamicModel(DYN_MODEL_AUTOMOTIVE, VAL_LAYER_RAM, WAIT_MS); });
  ok &= setting("position messages", [] { return gnss.setAutoPVT(true, VAL_LAYER_RAM, WAIT_MS); });
  setting("ack", [] { return gnss.setAckAiding(1, VAL_LAYER_RAM, WAIT_MS); });
  setSearching(true);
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

// What the receiver hears, whether or not it can use it: satellites heard and used, the strongest
// signals (system, number, dB-Hz; * = used) and the radio's own state. Good signals are 35 to 50.
static void skyLine(bool haveFix) {
  static UBX_MON_RF_data_t rf = {};
  static bool haveRf = false;
  if (!haveFix) haveRf = gnss.getRFinformation(&rf, WAIT_MS);         // a poll waits, so never during a drive
  UBX_NAV_SAT_data_t &d = gnss.packetUBXNAVSAT->data;
  const int n = d.header.numSvs;
  int seen = 0, used = 0, top[8], nTop = 0;
  for (int i = 0; i < n; i++) {
    if (d.blocks[i].flags.bits.svUsed) used++;
    if (!d.blocks[i].cno) continue;
    seen++;
    int k = nTop < 8 ? nTop++ : 8;
    while (k > 0 && d.blocks[top[k - 1]].cno < d.blocks[i].cno) { if (k < 8) top[k] = top[k - 1]; k--; }
    if (k < 8) top[k] = i;
  }
  int at = snprintf(line, sizeof(line), "# sky seen=%d used=%d top=", seen, used);
  for (int i = 0; i < nTop; i++) {
    const UBX_NAV_SAT_block_t &b = d.blocks[top[i]];
    at += snprintf(line + at, sizeof(line) - at, "%s%c%u:%u%s", i ? "," : "", b.gnssId < 7 ? "GSEBIQR"[b.gnssId] : '?', b.svId, b.cno, b.flags.bits.svUsed ? "*" : "");
  }
  if (haveRf) at += snprintf(line + at, sizeof(line) - at, " noise=%u agc=%u jam=%u ant=%u", rf.blocks[0].noisePerMS, rf.blocks[0].agcCnt, rf.blocks[0].jamInd, rf.blocks[0].antStatus);
  snprintf(line + at, sizeof(line) - at, "\n");
  emit(line);
  gnss.flushNAVSAT();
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
    snprintf(line, sizeof(line), "G,%lu,%lu,%u,%u,%s,%s,%.2f,%.3f,%.2f,%.3f,%.2f,%.2f,%.3f,%.2f,%lld,%.3f,%.3f,%u\n",
             (unsigned long)t, (unsigned long)d.iTOW, d.flags.bits.gnssFixOK ? d.fixType : 0, d.numSV, lat, lon,
             d.hMSL / 1000.0, d.gSpeed / 1000.0, d.headMot / 1e5, d.velD / 1000.0,
             d.hAcc / 1000.0, d.vAcc / 1000.0, d.sAcc / 1000.0, d.pDOP / 100.0, (long long)utcMs(d),
             d.velN / 1000.0, d.velE / 1000.0, d.flags.bits.diffSoln);
    emit(line);
    if (gnss.packetUBXNAVSAT && gnss.packetUBXNAVSAT->moduleQueried) skyLine(d.flags.bits.gnssFixOK);
    const bool fixed = d.flags.bits.gnssFixOK && d.fixType >= 3;
    (fixed ? fixMs : noFixMs) = now;            // when there last was, and wasn't, a fix
    if (searching && fixed && now - noFixMs >= STEADY_MS) setSearching(false);
    else if (!searching && !fixed && now - fixMs >= LOST_MS) setSearching(true);
  } else if (now - lastPvtMs >= SILENCE_MS) {
    emit("# WARN gps silent, starting it again\n");
    setupGps();
    printHeader();
  }
}

static void imuLine(const Imu::Reading &r) {
  snprintf(line, sizeof(line), "I,%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n", (unsigned long)r.t, r.a[0], r.a[1], r.a[2], r.g[0], r.g[1], r.g[2]);
  emit(line);
}

// ---------------------------------------------------------------- satellite data from the app
// "U<hex>\n" is one UBX-MGA message (orbits, clock, rough place, time). Anything else is refused, so this
// can't change settings. The receiver says for each one whether it took it.
static uint16_t aidOk = 0, aidBad = 0;
static void aid(const char *hex, size_t n) {
  static uint8_t b[110];
  const size_t len = n / 2;
  bool ok = gpsOk && !(n & 1) && len >= 12 && len <= sizeof(b);
  for (size_t i = 0; ok && i < len; i++) {
    const char h[3] = {hex[2 * i], hex[2 * i + 1], 0};
    ok = isxdigit(h[0]) && isxdigit(h[1]);
    b[i] = (uint8_t)strtoul(h, nullptr, 16);
  }
  ok = ok && b[2] == UBX_CLASS_MGA && (size_t)(b[4] | (b[5] << 8)) + 8 == len;
  if (ok) {
    if (gnss.packetUBXMGAACK) gnss.packetUBXMGAACK->tail = gnss.packetUBXMGAACK->head;
    const uint8_t before = gnss.packetUBXMGAACK ? gnss.packetUBXMGAACK->tail : 0;
    ok = gnss.pushAssistNowData(b, len, SFE_UBLOX_MGA_ASSIST_ACK_YES, 400) == len && gnss.packetUBXMGAACK;
    if (ok) {
      const uint8_t at = gnss.packetUBXMGAACK->tail;
      const auto &a = gnss.packetUBXMGAACK->data[(at + UBX_MGA_ACK_DATA0_RINGBUFFER_LEN - 1) % UBX_MGA_ACK_DATA0_RINGBUFFER_LEN];
      ok = at != before && a.msgId == b[3] && a.type == 1 && a.infoCode == SFE_UBLOX_MGA_ACK_INFOCODE_ACCEPTED;
    }
  }
  ok ? aidOk++ : aidBad++;
  lastPvtMs = millis();                  // positions pause while it takes these in: not a fault
  snprintf(line, sizeof(line), "# aid ok=%u bad=%u\n", aidOk, aidBad);
  emit(line);
}

// Forget everything and search from nothing, as after months without power. Settings are kept.
static void coldStart() {
  uint8_t m[] = {0xB5, 0x62, 0x06, 0x04, 4, 0, 0xFF, 0xFF, 0x02, 0, 0, 0};
  for (size_t i = 2; i < sizeof(m) - 2; i++) { m[10] += m[i]; m[11] += m[10]; }
  gnss.pushRawData(m, sizeof(m));
  emit("# cold start\n");
  lastPvtMs = millis();
  setSearching(true);
}

// ---------------------------------------------------------------- the OBD board
// It joins our network and talks UDP. Its answers say how long ago they began, which puts them on this
// board's clock; commands from the app that start with X go to it as they are.
static WiFiUDP car;
static IPAddress carIp;
static uint16_t carPort = 0;
static void pollCar() {
  static char in[1500], out[1500];
  for (int k = 0; k < 8 && car.parsePacket() > 0; k++) {
    const uint32_t now = micros();
    const int n = car.read(in, sizeof(in) - 1);
    if (n <= 0) continue;
    in[n] = 0;
    carIp = car.remoteIP();
    carPort = car.remotePort();
    for (char *save, *l = strtok_r(in, "\n", &save); l; l = strtok_r(nullptr, "\n", &save)) {
      if (l[0] == 'O' && l[1] == ',') {
        char *rest;
        const uint32_t age = strtoul(l + 2, &rest, 10);
        if (*rest != ',') continue;
        snprintf(out, sizeof(out), "O,%lu%s\n", (unsigned long)(now - age), rest);
      } else if (!strncmp(l, "# car", 5)) snprintf(out, sizeof(out), "%s\n", l);
      else continue;
      emit(out);
    }
  }
}
static void toCar(const char *s, size_t n) {
  if (!carPort) { emit("# car none\n"); return; }
  car.beginPacket(carIp, carPort);
  car.write((const uint8_t *)s, n);
  car.endPacket();
}

// ---------------------------------------------------------------- the camera board
// Also UDP. Its lines go to the app, lines from the app that start with V go to it. When it wants to host the network,
// for the live picture, it asks "yield" and this board joins it instead.
static WiFiUDP cam;
static IPAddress camIp;
static uint16_t camPort = 0;
static uint32_t camMs = 0, camPingMs = 0;
static void sendCam(const IPAddress &ip, uint16_t port, const char *s, size_t n) { if (cam.beginPacket(ip, port)) { cam.write((const uint8_t *)s, n); cam.endPacket(); } }
static void pollCam(uint32_t now) {
  static char in[600];
  for (int k = 0; k < 4 && cam.parsePacket() > 0; k++) {
    const int n = cam.read(in, sizeof(in) - 2);
    if (n < 6 || strncmp(in, "# cam", 5)) continue;
    in[n] = 0;
    in[strcspn(in, "\r\n")] = 0;
    camIp = cam.remoteIP(); camPort = cam.remotePort(); camMs = now;
    if (!strcmp(in, "# cam yield")) {
      for (int i = 0; i < 3; i++) sendCam(camIp, camPort, "yield", 5);
      WifiHost::changeRole(true, 300);
      continue;
    }
    strcat(in, "\n");
    emit(in);
  }
  // so that it knows this board is there
  if (now - camPingMs >= 1000) {
    camPingMs = now;
    if (WifiHost::guest()) { if (WiFi.status() == WL_CONNECTED) sendCam(IPAddress(APEX_CAM_IP), APEX_CAM_PORT, "p", 1); }
    else if (camPort && now - camMs < 10000) sendCam(camIp, camPort, "p", 1);
  }
}
static void toCam(const char *s, size_t n) {
  if (!camPort || millis() - camMs > 6000) { emit("# cam none\n"); return; }
  sendCam(camIp, camPort, s, n);
  if (n > 6 && !strncmp(s + n - 6, ",host0", 6) && WifiHost::guest()) { sendCam(camIp, camPort, s, n); WifiHost::changeRole(false, 400); }
}

// ---------------------------------------------------------------- commands: X... to the OBD board, V... to the camera board, h header, F fast, N normal, C cold start
static void onCmd(char c) {
  static char hex[224];
  static int nHex = -1;                       // -1: not inside a "U" line
  static uint32_t hexMs = 0;
  if (nHex >= 0 && millis() - hexMs > 2000) nHex = -1;       // it was cut off
  if (nHex >= 0) {
    if (c == '\n') { aid(hex, nHex); nHex = -1; }
    else if (nHex < (int)sizeof(hex)) { hex[nHex++] = c; hexMs = millis(); }
    return;
  }
  static char xs[1450];
  static int nX = -1;                         // -1: not inside an "X" line
  static uint32_t xMs = 0;
  if (nX >= 0 && millis() - xMs > 2000) nX = -1;
  if (nX >= 0) {
    xMs = millis();
    if (c == '\n') { if (nX < (int)sizeof(xs)) toCar(xs, nX); nX = -1; }
    else if (nX < (int)sizeof(xs)) xs[nX++] = c;
    return;
  }
  if (c == 'X') { nX = 0; xMs = millis(); return; }
  static char vs[100];
  static int nV = -1;                         // -1: not inside a "V" line
  static uint32_t vMs = 0;
  if (nV >= 0 && millis() - vMs > 2000) nV = -1;
  if (nV >= 0) {
    vMs = millis();
    if (c == '\n') { if (nV < (int)sizeof(vs)) toCam(vs, nV); nV = -1; }
    else if (nV < (int)sizeof(vs)) vs[nV++] = c;
    return;
  }
  if (c == 'V') { nV = 0; vMs = millis(); return; }
#ifdef APEX_LAB
  // "K<key hex>=<value>\n" changes any receiver setting (RAM only), for comparing settings at the desk
  static char lab[40];
  static int nLab = -1;
  if (nLab >= 0) {
    if (c != '\n') { if (nLab < (int)sizeof(lab) - 1) lab[nLab++] = c; return; }
    lab[nLab] = 0; nLab = -1;
    const char *eq = strchr(lab, '=');
    if (eq) {
      const uint32_t key = strtoul(lab, nullptr, 16);
      const long v = strtol(eq + 1, nullptr, 0);
      bool ok = false;
      for (int i = 0; i < 4 && !ok; i++) ok = (key >> 28) <= 2 ? gnss.setVal8(key, v, VAL_LAYER_RAM, WAIT_MS) : (key >> 28) == 3 ? gnss.setVal16(key, v, VAL_LAYER_RAM, WAIT_MS) : gnss.setVal32(key, v, VAL_LAYER_RAM, WAIT_MS);
      uint8_t now8 = 0;
      const bool got = (key >> 28) <= 2 && gnss.getVal8(key, &now8, VAL_LAYER_RAM, WAIT_MS);
      snprintf(line, sizeof(line), "# lab %08lx=%ld ok=%d reads=%d\n", (unsigned long)key, v, ok, got ? now8 : -1);
      emit(line);
    }
    return;
  }
  if (c == 'K') { nLab = 0; return; }
#endif
  if (c == 'U') { nHex = 0; hexMs = millis(); return; }
  if (c == 'C' && gpsOk) { aidOk = aidBad = 0; coldStart(); return; }
  if (c == 'h') printHeader();
  else if (c == 'F' || c == 'N') {
    const bool want = c == 'F';
    prefs.putBool("fast", want);
    if (gpsOk) { setMode(want); setSearching(true); lastPvtMs = millis(); } else fast = want;
    printHeader();
  }
}

// ---------------------------------------------------------------- update over Wi-Fi: http://192.168.77.1/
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
  Serial.setRxBufferSize(1024);      // satellite data comes in lines of up to 170 characters
  Serial.begin(921600);
  Serial.setTxTimeoutMs(1);          // not 0: the core's retry counter then wraps and it waits forever
  prefs.begin("apex", false);
  fast = prefs.getBool("fast", false);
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
  if (wifiOk) { setupWeb(); car.begin(APEX_CAR_PORT); cam.begin(APEX_CAM_PORT); }
  emit(wifiOk ? "# boot " APEX_FW " wifi=" APEX_SSID "\n" : "# ERROR wifi start failed\n");
  if (!pullups) emit("# WARN i2c has no external pull-ups, running slowly\n");
  imuName = Imu::begin();
  setupGps();
  printHeader();
  statMs = millis();
}

void loop() {
  const uint32_t t0 = micros(), now = millis();
  while (Serial.available()) onCmd((char)Serial.read());
  Imu::poll(imuLine);
  pollGps(now);
  if (wifiOk) {
    WifiHost::poll(onCmd);
    if (WifiHost::takeNewClient()) printHeader();
    web.handleClient();
    pollCar();
    pollCam(now);
  }
  if (now - statMs >= 1000) {
    statMs += 1000;
    snprintf(line, sizeof(line), "# stat gps_hz=%lu imu_hz=%lu imu_lost=%lu loop_max_us=%lu\n", (unsigned long)statGps, (unsigned long)Imu::takeCount(), (unsigned long)Imu::takeLost(), (unsigned long)statLoopUs);
    emit(line);
    WifiHost::statLine(line, sizeof(line));
    emit(line);
    statGps = statLoopUs = 0;
  }
  const uint32_t dt = micros() - t0;
  if (dt > statLoopUs) statLoopUs = dt;
  delay(1);
}