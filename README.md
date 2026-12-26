# XIAO-C6-Apex

Firmware for the GPS board of the [Apex](https://github.com/rnguyen144/apex-timer) phone app: a Seeed XIAO ESP32-C6
with a u-blox M10 (SAM-M10Q). It stands apart from XIAO-C6-GPS-IMU, which stays as it is, and runs on the same board.

Compared with that firmware: vertical speed (for road slope) and UTC time in every line, starts in the fast mode,
remembers the mode, updates over Wi-Fi, sends the motion sensor at 94 readings a second instead of 469, and
takes satellite orbit data from the app for a quicker first fix. The app puts GPS and motion sensor together.

**Runs on the board (1.2.0):** 3D fix by a window, full rate with it, motion sensor without a lost reading, satellite
data over USB and Wi-Fi. Not yet checked: a drive, the MPU6050.

## Wiring

| XIAO | GPS |
|---|---|
| 3V3, GND | VCC, GND |
| D4 / GPIO22 | SDA |
| D5 / GPIO23 | SCL |

Motion sensor: an ST LSM6DSV on SPI (CS D7, SCK D8, MISO D9, MOSI D10), or an MPU6050 on the GPS's two wires. The first
one found is used; without one the rest still works.

With 4.7 kΩ pull-ups on SDA and SCL the bus runs at 400 kHz. Without them it runs at 100 kHz and prints a warning.

## Build and flash

    pio run -t upload
    pio device monitor

The first flash is over USB. If the board doesn't show up: hold BOOT, tap RESET, release BOOT. After that you can join the
board's Wi-Fi, open http://192.168.77.1/ and send `.pio/build/xiao_c6/firmware.bin`.

## Wi-Fi

Network **Apex**, password **apextimer1** (`src/config.h`), WebSocket `ws://192.168.77.1:81/`.
It uses channel 11 and address 192.168.77.1. The other boards use 192.168.4.1, and so do eero home routers. Anyone with the
password can also update the firmware, so change it if that matters.

## Output

The same on USB (921600 baud) and Wi-Fi:

    G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,hacc_m,vacc_m,sacc_mps,pdop,utc_ms

`fix` is 0 when the receiver doesn't trust its own solution; `utc_ms` is 0 until it knows the time.

    I,t_us,ax,ay,az,gx,gy,gz

is the motion sensor in m/s² and deg/s, in its own axes, with the time in the middle of the five readings averaged. `t_us` is the
same clock in both; a G line is stamped when the board gets it, some 50 ms after the moment it is about. Lines that start with `#` are status.

Without a fix the receiver runs at 2 Hz, which leaves it time to search; it goes to full rate after 2 s of steady fix.
Meanwhile this line says what it hears (`*` = used; 35 to 50 dB-Hz is good, under 25 is too weak):

    # sky seen=4 used=0 top=G13:21,G12:18,G11:16,G18:15 noise=83 agc=5022 jam=8 ant=2

The receiver's limits are 18 Hz with one satellite system, 10 Hz with GPS and Galileo and 5 Hz with all four
(SAM-M10Q data sheet). `hacc` is the receiver's own estimate: it doesn't know about reflections, so beside
buildings or indoors the position can wander by many times that. The app holds the map position while the speed is zero.

| Command | |
|---|---|
| `F` | Fast: GPS satellites only, 18 Hz (default) |
| `N` | GPS and Galileo, 10 Hz |
| `h` | Print the column names and settings |
| `C` | Cold start: the receiver forgets everything and searches from nothing |
| `U<hex>` + newline | One UBX-MGA message (orbit, time, place) for the receiver. Other messages are refused. Wait for `# aid ok= bad=` before the next |

Satellite data from a PC: `node --no-warnings tools/orbits.mjs COM3` in [apex-timer](https://github.com/rnguyen144/apex-timer).
