// wifi_host.h - the board's own Wi-Fi network and the WebSocket stream to the app.
// ws://192.168.77.1:81/ sends the same text lines as USB. Text sent back is commands.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace WifiHost {
bool begin();                              // start the network and server
void write(const char* s, size_t len);     // queue output (dropped when no app is connected)
void poll(void (*onCmd)(char));            // call every loop
bool takeNewClient();                      // true once after an app connects
void statLine(char* buf, size_t n);        // "# wifi ..." once a second
}