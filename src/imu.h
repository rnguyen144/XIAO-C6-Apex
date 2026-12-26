// imu.h - the motion sensor: ST LSM6DSV on SPI, or MPU6050 on the GPS's I2C bus, whichever is there.
// Read through the sensor's own FIFO, so nothing is lost while the GPS is being read, and averaged
// down to about 100 readings a second. Register set-up taken from XIAO-C6-GPS-IMU.
#pragma once
#include <stdint.h>

namespace Imu {
struct Reading { uint32_t t; float a[3], g[3]; };   // micros() at the middle, m/s2, deg/s (sensor axes)
const char *begin();                                // after Wire.begin(); its name, "none" when not found
void poll(void (*on)(const Reading &));             // call every loop
uint32_t takeCount();                               // readings since the last call
uint32_t takeLost();                                // FIFO overflows since the last call
}
