// Register-level I2C drivers for the five chips on the bus.
// Every read returns false if the chip does not answer, so the control
// code can fall back safely instead of acting on garbage.
#pragma once
#include <stdint.h>

namespace hw {

void i2cBegin(uint8_t sda, uint8_t scl);

// DS3231 real-time clock (stores UTC)
bool rtcRead(int64_t& unixUtc);
bool rtcWrite(int64_t unixUtc);

// MPU-6050 accelerometer: angle between panel normal and vertical = tilt
bool tiltBegin();
bool tiltRead(double& tiltDeg);

// AS5600 magnetic angle sensor on the azimuth column
bool azimuthRead(double& azDeg);

// ADS1115: four LDR voltages, normalised to 0–1
bool ldrRead(double& east, double& west, double& top, double& bottom);

// INA226 power monitors: bus voltage (V) and current (A) through a shunt
bool inaBegin(uint8_t addr);
bool inaRead(uint8_t addr, double shuntOhm, double& volts, double& amps);

}  // namespace hw
