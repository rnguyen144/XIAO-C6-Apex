# XIAO-C6-Apex

Firmware for the GPS board of the [Apex](https://github.com/rnguyen144/apex-timer) phone app: a Seeed XIAO ESP32-C6
with a u-blox M10 (SAM-M10Q). It stands apart from XIAO-C6-GPS-IMU, which stays as it is, and runs on the same board.

Compared with that firmware: vertical speed (for road slope) and UTC time in every line, starts in the fast mode,
remembers the mode, updates over Wi-Fi, and doesn't use the IMU.

**Runs on the board (1.0.2):** the GPS is found, streams at 18 Hz and 10 Hz, and the mode survives a restart, all checked over USB.
Not yet checked: a phone connecting over Wi-Fi, an update over Wi-Fi, a drive.

## Wiring

| XIAO | GPS |
|---|---|
| 3V3, GND | VCC, GND |
| D4 / GPIO22 | SDA |
| D5 / GPIO23 | SCL |

With 4.7 kΩ pull-ups on SDA and SCL the bus runs at 400 kHz. Without them it runs at 100 kHz and prints a warning.

## Build and flash

    pio run -t upload
    pio device monitor

The first flash is over USB. If the board doesn't show up: hold BOOT, tap RESET, release BOOT. After that you can join the
board's Wi-Fi, open http://192.168.4.1/ and send `.pio/build/xiao_c6/firmware.bin`.

## Wi-Fi

Network **Apex**, password **apextimer1** (`src/config.h`), WebSocket `ws://192.168.4.1:81/`.
It uses channel 11 and address 192.168.4.1, the same address as the other boards: run only one host at a time. Anyone with the
password can also update the firmware, so change it if that matters.

## Output

The same on USB (921600 baud) and Wi-Fi:

    G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,hacc_m,vacc_m,sacc_mps,pdop,utc_ms

`fix` is 0 when the receiver doesn't trust its own solution; `utc_ms` is 0 until it knows the time. Lines that start with `#` are status.

| Command | |
|---|---|
| `F` | Fast: GPS satellites only, 18 Hz (default) |
| `N` | All satellite systems, 10 Hz |
| `h` | Print the column names and settings |
