#include "imu.h"

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

namespace Imu {

static const float G0 = 9.80665f;
static enum { NONE, LSM, MPU } kind = NONE;
static uint32_t count = 0, lost = 0;

// ---------------------------------------------------------------- averaging
static const int MEAN_LSM = 5, MEAN_MPU = 2;       // 469 / 5 = 94 Hz, 200 / 2 = 100 Hz
static double sumT = 0;
static float sum[6];
static int nSum = 0;
static uint32_t t0 = 0;

static void dropMean() { nSum = 0; }
static void addSample(uint32_t t, const float *v, int mean, void (*on)(const Reading &)) {
  if (!nSum) { t0 = t; sumT = 0; memset(sum, 0, sizeof(sum)); }
  sumT += (int32_t)(t - t0);
  for (int i = 0; i < 6; i++) sum[i] += v[i];
  if (++nSum < mean) return;
  Reading r;
  r.t = t0 + (uint32_t)(sumT / nSum);
  for (int i = 0; i < 3; i++) { r.a[i] = sum[i] / nSum; r.g[i] = sum[i + 3] / nSum; }
  nSum = 0;
  count++;
  on(r);
}

// ---------------------------------------------------------------- LSM6DSV: SCK D8, MISO D9, MOSI D10, CS D7
static const uint8_t SCK_ = 19, MISO_ = 20, MOSI_ = 18, CS_ = 17;
static const SPISettings spi(8000000, MSBFIRST, SPI_MODE3);
static const int WORDS = 512;                       // 4.5 KB FIFO, 7 bytes a word: 0.27 s at 480 Hz
static float lsmPeriod = 1e6f / 480;
static uint8_t buf[WORDS * 7];
static int16_t rows[WORDS][6];

static void lsmWrite(uint8_t reg, uint8_t v) {
  SPI.beginTransaction(spi);
  digitalWrite(CS_, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(v);
  digitalWrite(CS_, HIGH);
  SPI.endTransaction();
}
static void lsmRead(uint8_t reg, uint8_t *b, size_t n) {
  SPI.beginTransaction(spi);
  digitalWrite(CS_, LOW);
  SPI.transfer(reg | 0x80);
  memset(b, 0, n);
  SPI.transferBytes(b, b, n);
  digitalWrite(CS_, HIGH);
  SPI.endTransaction();
}
static uint8_t lsmRead8(uint8_t reg) { uint8_t v; lsmRead(reg, &v, 1); return v; }

static bool lsmBegin() {
  pinMode(CS_, OUTPUT);
  digitalWrite(CS_, HIGH);
  SPI.begin(SCK_, MISO_, MOSI_, -1);
  delay(2);
  if (lsmRead8(0x0F) != 0x70) { SPI.end(); return false; }
  lsmWrite(0x12, 0x01);                             // reset
  const uint32_t t = millis();
  while ((lsmRead8(0x12) & 0x01) && millis() - t < 50) delay(1);
  lsmWrite(0x12, 0x44);                             // whole readings only, address counts up
  lsmWrite(0x15, 0x03);                             // +-1000 deg/s
  lsmWrite(0x17, 0x02);                             // +-8 g
  lsmPeriod = 1e6f / (480 * (1 + 0.0013f * (int8_t)lsmRead8(0x4F)));   // its real rate
  lsmWrite(0x0A, 0x00);
  lsmWrite(0x09, 0x88);                             // both sensors into the FIFO at 480 Hz
  lsmWrite(0x10, 0x08);
  lsmWrite(0x11, 0x08);
  lsmWrite(0x0A, 0x06);                             // FIFO on, oldest dropped when full
  return true;
}

static void lsmPoll(void (*on)(const Reading &)) {
  uint8_t st[2];
  lsmRead(0x1B, st, 2);
  const uint32_t tRead = micros();
  int words = st[0] | ((st[1] & 0x01) << 8);
  if (st[1] & 0x08) { lost++; dropMean(); }
  if (!words) return;
  lsmRead(0x78, buf, (size_t)words * 7);
  static int16_t g[3];
  static bool haveG = false;
  int n = 0;
  for (int w = 0; w < words; w++) {
    const uint8_t *p = buf + w * 7;
    int16_t v[3];
    for (int i = 0; i < 3; i++) v[i] = (int16_t)((p[2 + 2 * i] << 8) | p[1 + 2 * i]);
    if (p[0] >> 3 == 0x01) { memcpy(g, v, sizeof(g)); haveG = true; }
    else if (p[0] >> 3 == 0x02 && haveG) { memcpy(rows[n], v, sizeof(v)); memcpy(rows[n] + 3, g, sizeof(g)); n++; }
  }
  if (!n) return;
  // Samples are exactly one period apart; the clock is only nudged towards the read time, which jitters.
  static double tLast = -1;
  double tNew = tLast + n * (double)lsmPeriod;
  const double err = (double)(int32_t)(tRead - (uint32_t)(uint64_t)tNew);
  if (tLast < 0 || fabs(err) > 20000) { tNew = tRead; dropMean(); } else tNew += 0.02 * err;
  tLast = tNew;
  for (int i = 0; i < n; i++) {
    float v[6];
    for (int k = 0; k < 3; k++) { v[k] = rows[i][k] * 0.000244f * G0; v[k + 3] = rows[i][k + 3] * 0.035f; }
    addSample((uint32_t)(int64_t)(tNew - (n - 1 - i) * (double)lsmPeriod), v, MEAN_LSM, on);
  }
}

// ---------------------------------------------------------------- MPU6050 at 200 Hz, 44 Hz filter
static uint8_t addr = 0;
static const int MPU_ROW = 14, MPU_PERIOD = 5000;

static bool mpuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}
static bool mpuRead(uint8_t reg, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) || Wire.requestFrom(addr, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
static void mpuReset() { mpuWrite(0x6A, 0x04); mpuWrite(0x6A, 0x40); dropMean(); }

static bool mpuBegin() {
  for (uint8_t a = 0x68; a <= 0x69 && !addr; a++) { Wire.beginTransmission(a); if (!Wire.endTransmission()) addr = a; }
  if (!addr) return false;
  bool ok = mpuWrite(0x6B, 0x01);                   // awake
  delay(10);
  ok &= mpuWrite(0x1A, 0x03) && mpuWrite(0x19, 4) && mpuWrite(0x1B, 0x10) && mpuWrite(0x1C, 0x10) && mpuWrite(0x23, 0xF8);
  mpuReset();
  return ok;
}

static void mpuPoll(void (*on)(const Reading &)) {
  static uint32_t last = 0;
  if (millis() - last < 10) return;                 // leave the bus to the GPS
  last = millis();
  uint8_t c[2], b[9 * MPU_ROW];
  if (!mpuRead(0x72, c, 2)) return;
  const uint32_t tRead = micros();
  const int bytes = (c[0] << 8) | c[1];
  if (bytes >= 1024 - MPU_ROW) { lost++; mpuReset(); return; }
  const int n = bytes / MPU_ROW;
  for (int done = 0; done < n;) {
    const int k = min(n - done, 9);
    if (!mpuRead(0x74, b, k * MPU_ROW)) { lost++; mpuReset(); return; }
    for (int i = 0; i < k; i++) {
      const uint8_t *p = b + i * MPU_ROW;
      auto w = [&](int j) { return (int16_t)((p[2 * j] << 8) | p[2 * j + 1]); };
      const float v[6] = {w(0) * G0 / 4096, w(1) * G0 / 4096, w(2) * G0 / 4096, w(4) / 32.8f, w(5) / 32.8f, w(6) / 32.8f};
      addSample(tRead - (uint32_t)(n - 1 - done - i) * MPU_PERIOD, v, MEAN_MPU, on);
    }
    done += k;
  }
}

// ----------------------------------------------------------------
const char *begin() {
  kind = lsmBegin() ? LSM : mpuBegin() ? MPU : NONE;
  return kind == LSM ? "lsm6dsv" : kind == MPU ? "mpu6050" : "none";
}
void poll(void (*on)(const Reading &)) {
  if (kind == LSM) lsmPoll(on);
  else if (kind == MPU) mpuPoll(on);
}
uint32_t takeCount() { const uint32_t n = count; count = 0; return n; }
uint32_t takeLost() { const uint32_t n = lost; lost = 0; return n; }

}  // namespace Imu
