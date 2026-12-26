// wifi_host.h - the board's own Wi-Fi network and the WebSocket stream to the app.
// ws://192.168.77.1:81/ sends the same text lines as USB. Text sent back is commands.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace WifiHost {
bool begin();                              // start the network and server
void write(const char* s, size_t len);     // queue output (dropped when no app is connected)
void poll(void (*onCmd)(char));            // call every loop
// The camera board has to host the network itself when it passes a live picture on. This board then joins it, still
// as 192.168.77.1, and takes over again when that network is gone. Remembered through a power cut, but only while
// that network is found: the camera board asks again when it is back.
void changeRole(bool guest, uint32_t inMs);
bool guest();                              // joined, or trying to join, the camera board's network
bool takeNewClient();                      // true once after an app connects
void statLine(char* buf, size_t n);        // "# wifi ..." once a second
}