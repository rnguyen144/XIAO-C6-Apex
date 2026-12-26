// wifi_host.cpp - see wifi_host.h. Taken from XIAO-C6-GPS-IMU (same protocol,
// one client at a time: a new one replaces the old).
#include "wifi_host.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <errno.h>
#include <esp_wifi.h>
#include <fcntl.h>
#include <lwip/sockets.h>
#include <mbedtls/base64.h>
#include <mbedtls/sha1.h>
#include <unistd.h>

#include "config.h"

// Lower than the 20 dBm default because the
// GPS antenna is a few centimetres from this radio.
#ifndef APEX_TX_POWER
#define APEX_TX_POWER WIFI_POWER_11dBm
#endif

namespace WifiHost {

static const uint32_t FLUSH_US = 20000;  // send at least every 20 ms
static const size_t   HDR = 4;           // room for the WebSocket frame header

// Output chunk, built at buf+HDR so the frame header can go in front of it.
static uint8_t  buf[HDR + 4096];
static size_t   len = 0;
static uint32_t lastFlushUs = 0;
static uint8_t  pending[sizeof(buf)];  // rest of a partly sent frame
static size_t   pendingLen = 0;

static int      listenFd = -1, fd = -1;
static bool     open_ = false, fresh = false;
static uint32_t acceptMs = 0;
static char     req[1024];
static size_t   reqLen = 0;
static uint8_t  in[1600];       // the list for the OBD board is one message of up to 1400 characters
static size_t   inLen = 0;

static uint32_t sentBytes = 0, dropBytes = 0;

static void closeClient() {
  if (fd >= 0) close(fd);
  fd = -1;
  open_ = false;
  reqLen = inLen = pendingLen = len = 0;
}

// ---- the network: ours, or the camera board's
static const uint32_t JOIN_MS = 15000;     // how long to look for the camera board's network before opening our own
static Preferences role;
static bool     saved = false, isGuest = false, wasUp = false, change = false, changeTo = false;
static uint32_t lostMs = 0, tryMs = 0, changeMs = 0;
static uint8_t  tries = 0;

static void hostNet() {
  if (isGuest) WiFi.disconnect();
  isGuest = false;
  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(APEX_TX_POWER);
  const IPAddress ip(APEX_IP);
  WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0), IPAddress(192, 168, 77, 10));   // .2 belongs to the camera board
  WiFi.softAP(APEX_SSID, APEX_PASS, APEX_CHANNEL, 0, 5);   // phone, OBD board, camera board, a PC
  WiFi.setTxPower(APEX_TX_POWER);  // softAP() can reset it
  esp_wifi_set_ps(WIFI_PS_NONE);
}
static void tryJoin() {
  tryMs = millis();
  WiFi.disconnect();
  // the camera's own network can pull it to another channel, so every second try looks on all
  if (tries++ % 2) WiFi.begin(APEX_SSID, APEX_PASS); else WiFi.begin(APEX_SSID, APEX_PASS, APEX_CHANNEL);
  WiFi.setTxPower(APEX_TX_POWER);
}
static void guestNet() {
  isGuest = true;
  wasUp = false;
  tries = 0;
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);
  WiFi.config(IPAddress(APEX_IP), IPAddress(APEX_CAM_IP), IPAddress(255, 255, 255, 0));
  esp_wifi_set_ps(WIFI_PS_NONE);
  lostMs = millis();
  tryJoin();
}
static void save(bool g) { if (g != saved) { saved = g; role.putBool("guest", g); } }
bool guest() { return isGuest; }
void changeRole(bool g, uint32_t inMs) { save(g); if (g != isGuest) { change = true; changeTo = g; changeMs = millis() + inMs; } }
static void pollRole() {
  const uint32_t now = millis();
  if (change && (int32_t)(now - changeMs) >= 0) { change = false; closeClient(); if (changeTo) guestNet(); else hostNet(); return; }
  if (!isGuest) return;
  const bool up = WiFi.status() == WL_CONNECTED;
  if (up) { wasUp = true; lostMs = now; return; }
  if (wasUp) { wasUp = false; tries = 0; tryJoin(); }
  if (now - lostMs > JOIN_MS) { closeClient(); save(false); hostNet(); }
  else if (now - tryMs > 5000) tryJoin();
}

bool begin() {
  WiFi.persistent(false);
  role.begin("apexnet", false);
  saved = role.getBool("guest", false);
  if (saved) guestNet(); else hostNet();

  listenFd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(listenFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  struct sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(APEX_WS_PORT);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(listenFd, (struct sockaddr*)&a, sizeof(a)) < 0 || listen(listenFd, 1) < 0) {
    close(listenFd);
    listenFd = -1;
    return false;
  }
  fcntl(listenFd, F_SETFL, fcntl(listenFd, F_GETFL, 0) | O_NONBLOCK);
  lastFlushUs = micros();
  return true;
}

// Send what's left of a partly sent frame. True when nothing is pending.
static bool flushPending() {
  if (!pendingLen) return true;
  int n = send(fd, pending, pendingLen, MSG_DONTWAIT);
  if (n > 0) {
    memmove(pending, pending + n, pendingLen - n);
    pendingLen -= n;
    sentBytes += n;
  } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
    closeClient();
    return false;
  }
  return pendingLen == 0;
}

// Send the chunk as one text frame. Never blocks: if Wi-Fi can't keep up the
// chunk is dropped (counted), whole lines only.
static void flush() {
  lastFlushUs = micros();
  if (!len) return;
  const size_t n0 = len;
  len = 0;
  if (!open_) return;
  if (!flushPending()) {  // a frame must go out whole before the next one starts
    if (open_) dropBytes += n0;
    return;
  }
  uint8_t* f;
  size_t total;
  if (n0 < 126) {
    f = buf + HDR - 2;
    f[1] = (uint8_t)n0;
    total = n0 + 2;
  } else {
    f = buf;
    f[1] = 126;
    f[2] = (uint8_t)(n0 >> 8);
    f[3] = (uint8_t)n0;
    total = n0 + 4;
  }
  f[0] = 0x81;  // FIN + text
  int n = send(fd, f, total, MSG_DONTWAIT);
  if (n == (int)total) {
    sentBytes += total;
    return;
  }
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) dropBytes += n0;  // nothing went out
    else closeClient();
    return;
  }
  sentBytes += n;
  memcpy(pending, f + n, total - n);
  pendingLen = total - n;
}

void write(const char* s, size_t n) {
  if (!open_) return;
  if (len + n > sizeof(buf) - HDR) flush();
  if (n > sizeof(buf) - HDR) return;
  memcpy(buf + HDR + len, s, n);
  len += n;
}

static void handshake() {
  const char* key = nullptr;
  for (char* p = req; *p; p++)
    if (strncasecmp(p, "sec-websocket-key:", 18) == 0) {
      key = p + 18;
      break;
    }
  if (!key) {
    static const char bad[] = "HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n";
    send(fd, bad, sizeof(bad) - 1, MSG_DONTWAIT);
    closeClient();
    return;
  }
  while (*key == ' ') key++;
  size_t kl = 0;
  while (key[kl] && key[kl] != '\r' && key[kl] != '\n' && key[kl] != ' ') kl++;
  char cat[128];
  int cl = snprintf(cat, sizeof(cat), "%.*s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", (int)kl, key);
  unsigned char sha[20];
  mbedtls_sha1((const unsigned char*)cat, cl, sha);
  unsigned char acc[32];
  size_t al = 0;
  mbedtls_base64_encode(acc, sizeof(acc), &al, sha, sizeof(sha));
  char resp[160];
  int rl = snprintf(resp, sizeof(resp),
                    "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                    "Sec-WebSocket-Accept: %.*s\r\n\r\n",
                    (int)al, acc);
  if (send(fd, resp, rl, MSG_DONTWAIT) != rl) {
    closeClient();
    return;
  }
  open_ = true;
  fresh = true;
  inLen = len = 0;
}

// Client frames are masked; text frames carry command characters.
static void readFrames(void (*onCmd)(char)) {
  while (inLen >= 2) {
    const uint8_t op = in[0] & 0x0F;
    size_t n = in[1] & 0x7F, hl = 2;
    const bool masked = in[1] & 0x80;
    if (n == 126) {
      if (inLen < 4) return;
      n = ((size_t)in[2] << 8) | in[3];
      hl = 4;
    } else if (n == 127) {
      closeClient();  // commands are short; a huge frame isn't ours
      return;
    }
    if (masked) hl += 4;
    if (hl + n > sizeof(in)) {
      closeClient();
      return;
    }
    if (inLen < hl + n) return;  // wait for the rest
    uint8_t* pl = in + hl;
    if (masked)
      for (size_t i = 0; i < n; i++) pl[i] ^= in[hl - 4 + (i & 3)];
    if (op == 0x1 || op == 0x0) {
      for (size_t i = 0; i < n; i++) onCmd((char)pl[i]);
    } else if (op == 0x8) {
      closeClient();
      return;
    } else if (op == 0x9 && n <= 125 && pendingLen == 0) {  // ping -> pong, never inside a data frame
      uint8_t pong[2 + 125];
      pong[0] = 0x8A;
      pong[1] = (uint8_t)n;
      memcpy(pong + 2, pl, n);
      send(fd, pong, 2 + n, MSG_DONTWAIT);
    }
    memmove(in, in + hl + n, inLen - hl - n);
    inLen -= hl + n;
  }
}

void poll(void (*onCmd)(char)) {
  if (listenFd < 0) return;
  pollRole();
  int c = accept(listenFd, nullptr, nullptr);
  if (c >= 0) {  // a new client replaces the old one
    closeClient();
    fd = c;
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    acceptMs = millis();
  }
  if (fd < 0) return;
  if (!open_) {
    int n = recv(fd, req + reqLen, sizeof(req) - 1 - reqLen, MSG_DONTWAIT);
    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
      closeClient();
      return;
    }
    if (n > 0) {
      reqLen += n;
      req[reqLen] = 0;
      if (strstr(req, "\r\n\r\n")) handshake();
      else if (reqLen >= sizeof(req) - 1) closeClient();
    }
    if (fd >= 0 && !open_ && millis() - acceptMs > 3000) closeClient();  // never finished the request
    return;
  }
  int n = recv(fd, in + inLen, sizeof(in) - inLen, MSG_DONTWAIT);
  if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
    closeClient();
    return;
  }
  if (n > 0) {
    inLen += n;
    readFrames(onCmd);
    if (fd < 0) return;
  }
  flushPending();
  if (open_ && micros() - lastFlushUs >= FLUSH_US) flush();
}

bool takeNewClient() {
  bool f = fresh;
  fresh = false;
  return f;
}

void statLine(char* out, size_t n) {
  snprintf(out, n, "# wifi role=%s stations=%u app=%d kBps=%lu drop_kBps=%lu\n", isGuest ? "guest" : "host", (unsigned)WiFi.softAPgetStationNum(),
           open_ ? 1 : 0, (unsigned long)(sentBytes / 1024), (unsigned long)(dropBytes / 1024));
  sentBytes = dropBytes = 0;
}

}  // namespace WifiHost
