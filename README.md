# XIAO-C6-Apex

Firmware for the GPS board of the [Apex](https://github.com/rnguyen144/apex-timer) phone app: a Seeed XIAO ESP32-C6
with a u-blox M10 (SAM-M10Q). It stands apart from XIAO-C6-GPS-IMU, which stays as it is, and runs on the same board.

Compared with that firmware: vertical speed (for road slope) and UTC time in every line, starts with GPS and Galileo at 10 Hz,
remembers the mode, updates over Wi-Fi, sends the motion sensor at 94 readings a second instead of 469, and
takes satellite orbit data from the app for a quicker first fix. The app puts GPS and motion sensor together.

**Runs on the board (1.4.0):** 3D fix by a window, full rate with it, motion sensor without a lost reading, satellite
data over USB and Wi-Fi, car values passed on at 30 a second with a PC in place of the OBD board. Not yet checked: a drive, the MPU6050, the real OBD board.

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
board's Wi-Fi and update it from the Apex app (Setup, Firmware), or open http://192.168.77.1/ and send `.pio/build/xiao_c6/firmware.bin`.

A file for another kind of board is refused. New firmware counts as good after 15 s with its Wi-Fi up; if it crashes or loses power
before that, the next start brings the old one back. `id=` in the `# cfg` line is the end of the serial number and tells boards apart.

## Wi-Fi

Network **Apex**, password **apextimer1** (`src/config.h`), WebSocket `ws://192.168.77.1:81/`.
It uses channel 11 and address 192.168.77.1; .2 is kept for the camera board. The other boards use 192.168.4.1, and so do eero home routers. Anyone with the
password can also update the firmware, so change it if that matters.

## Output

The same on USB (921600 baud) and Wi-Fi:

    G,t_us,itow_ms,fix,sats,lat,lon,alt_m,speed_mps,heading_deg,vel_down_mps,hacc_m,vacc_m,sacc_mps,pdop,utc_ms,vel_north_mps,vel_east_mps,corrected

`corrected` is 1 while correction signals (WAAS, EGNOS) are in use. `fix` is 0 when the receiver doesn't trust its own solution; `utc_ms` is 0 until it knows the time.

    I,t_us,ax,ay,az,gx,gy,gz

is the motion sensor in m/s² and deg/s, in its own axes, with the time in the middle of the five readings averaged. `t_us` is the
same clock in both; a G line is stamped when the board gets it, some 50 ms after the moment it is about. Lines that start with `#` are status.

With an OBD board ([XIAO-C6-Apex-OBD](https://github.com/rnguyen144/XIAO-C6-Apex-OBD)) on the same Wi-Fi, what it reads from the car comes too, on the same clock:

    O,t_us,tx,request,answer
    # car fw=obd-1.0.0 state=ok bus=500/11 rate=46 items=6 cfg=ccbc1640 err=0 ecu=7E8

With a camera board ([XIAO-C6-Apex-CAM](https://github.com/rnguyen144/XIAO-C6-Apex-CAM)) its state comes too, as `# cam ...`. For the live
picture that board has to host the network itself. It then asks this one to join it (`yield`), and this board keeps its
address, so nothing changes for the app and the OBD board. When that network is gone for 15 s, this board opens its own again.

Without a fix the receiver runs at 2 Hz, which leaves it time to search; it goes to full rate after 2 s of steady fix.
Meanwhile this line says what it hears (`*` = used; 35 to 50 dB-Hz is good, under 25 is too weak):

    # sky seen=4 used=0 top=G13:21,G12:18,G11:16,G18:15 noise=83 agc=5022 jam=8 ant=2

The receiver's limits are 18 Hz with one satellite system, 10 Hz with GPS and Galileo and 5 Hz with all four
(SAM-M10Q data sheet). `hacc` is the receiver's own estimate: it doesn't know about reflections, so beside
buildings or indoors the position can wander by many times that. The app holds the map position while the speed is zero.

| Command | |
|---|---|
| `F` | Fast: GPS satellites only, 18 Hz |
| `N` | GPS and Galileo, 10 Hz (default) |
| `h` | Print the column names and settings |
| `C` | Cold start: the receiver forgets everything and searches from nothing |
| `X<text>` + newline | Passes the text on to the OBD board: `P...` its list of values, `Q...` a single question |
| `V<n>,<command>` + newline | Passes a command on to the camera board: `on`, `rec1`, `rec0`... |
| `U<hex>` + newline | One UBX-MGA message (orbit, time, place) for the receiver. Other messages are refused. Wait for `# aid ok= bad=` before the next |

### Comparing receiver settings

`pio run -e lab -t upload` adds a command, `K<key hex>=<value>` + newline, that changes any receiver setting until the next restart.
With the board still by a window (weak signals, 40 s each, 25 December 2026), the speed it reported was off by (rms):

| Setting | Error |
|---|---|
| GPS + Galileo, car mode | 0.37 and 0.57 m/s in two tries |
| GPS only at 18 Hz, car mode | 0.58 m/s |
| All four systems, car mode | 0.55 m/s |
| GPS + Galileo, "portable" mode | 0.60 m/s |
| GPS + Galileo, "airborne 4 g" mode | 3.9 m/s |

So the car mode stays. The motion sensor fills in between readings, so in the simulation 10 Hz times runs as well as 18 Hz.

Satellite data from a PC: `node --no-warnings tools/orbits.mjs COM3` in [apex-timer](https://github.com/rnguyen144/apex-timer).
