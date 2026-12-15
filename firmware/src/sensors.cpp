#include "sensors.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

namespace hw {

// ---------------------------------------------------------------------
//  I2C helpers
// ---------------------------------------------------------------------
void i2cBegin(uint8_t sda, uint8_t scl) {
  Wire.begin(sda, scl);
  Wire.setClock(100000);
  Wire.setTimeOut(20);   // ms: a stuck chip must not freeze the control loop
}

static bool writeReg8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool writeReg16(uint8_t addr, uint8_t reg, uint16_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool readReg16(uint8_t addr, uint8_t reg, uint16_t& val) {
  uint8_t b[2];
  if (!readRegs(addr, reg, b, 2)) return false;
  val = ((uint16_t)b[0] << 8) | b[1];
  return true;
}

// ---------------------------------------------------------------------
//  DS3231 — time registers 0x00–0x06 in BCD
// ---------------------------------------------------------------------
static uint8_t bcd2bin(uint8_t v) { return (v & 0x0F) + 10 * (v >> 4); }
static uint8_t bin2bcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

// Days since 1970-01-01 for a civil date (Howard Hinnant's algorithm)
static int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

static void civilFromDays(int64_t z, int& y, unsigned& m, unsigned& d) {
  z += 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = (unsigned)(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp < 10 ? mp + 3 : mp - 9;
  y = (int)(yoe + era * 400) + (m <= 2);
}

bool rtcRead(int64_t& unixUtc) {
  uint8_t r[7];
  if (!readRegs(ADDR_DS3231, 0x00, r, 7)) return false;
  const int sec = bcd2bin(r[0] & 0x7F), min = bcd2bin(r[1] & 0x7F), hour = bcd2bin(r[2] & 0x3F);
  const unsigned day = bcd2bin(r[4] & 0x3F), month = bcd2bin(r[5] & 0x1F);
  const int year = 2000 + bcd2bin(r[6]);
  if (month < 1 || month > 12 || day < 1 || day > 31) return false;
  unixUtc = daysFromCivil(year, month, day) * 86400 + hour * 3600 + min * 60 + sec;
  return year >= 2024;   // a reset RTC starts in 2000: not trustworthy
}

bool rtcWrite(int64_t t) {
  int y; unsigned m, d;
  civilFromDays(t / 86400, y, m, d);
  const int64_t s = t % 86400;
  Wire.beginTransmission(ADDR_DS3231);
  Wire.write(0x00);
  Wire.write(bin2bcd(s % 60));
  Wire.write(bin2bcd((s / 60) % 60));
  Wire.write(bin2bcd(s / 3600));          // 24-hour mode
  Wire.write(bin2bcd(((t / 86400) + 4) % 7 + 1));   // weekday 1–7 (1970-01-01 was a Thursday)
  Wire.write(bin2bcd(d));
  Wire.write(bin2bcd(m));
  Wire.write(bin2bcd(y - 2000));
  return Wire.endTransmission() == 0;
}

// ---------------------------------------------------------------------
//  MPU-6050 — accelerometer only, ±2 g, low-pass 21 Hz
// ---------------------------------------------------------------------
bool tiltBegin() {
  return writeReg8(ADDR_MPU6050, 0x6B, 0x00) &&   // wake up
         writeReg8(ADDR_MPU6050, 0x1A, 0x04) &&   // DLPF 21 Hz
         writeReg8(ADDR_MPU6050, 0x1C, 0x00);     // ±2 g
}

bool tiltRead(double& tiltDeg) {
  uint8_t b[6];
  if (!readRegs(ADDR_MPU6050, 0x3B, b, 6)) return false;
  const double ax = (int16_t)((b[0] << 8) | b[1]);
  const double ay = (int16_t)((b[2] << 8) | b[3]);
  const double az = (int16_t)((b[4] << 8) | b[5]);
  const double g = sqrt(ax * ax + ay * ay + az * az);
  if (g < 8000 || g > 24000) return false;   // ±2 g scale: 16384 = 1 g; reject shocks/faults
  tiltDeg = atan2(sqrt(ax * ax + ay * ay), az) * 180.0 / M_PI + TILT_SENSOR_OFFSET_DEG;
  return true;
}

// ---------------------------------------------------------------------
//  AS5600 — 12-bit raw angle (0x0C/0x0D), status 0x0B bit 5 = magnet detected
// ---------------------------------------------------------------------
bool azimuthRead(double& azDeg) {
  uint8_t st;
  if (!readRegs(ADDR_AS5600, 0x0B, &st, 1) || !(st & 0x20)) return false;
  uint16_t raw;
  if (!readReg16(ADDR_AS5600, 0x0C, raw)) return false;
  double a = AZ_SENSOR_SIGN * (raw & 0x0FFF) * 360.0 / 4096.0 + AZ_SENSOR_OFFSET_DEG;
  a = fmod(a, 360.0);
  azDeg = a < 0 ? a + 360.0 : a;
  return true;
}

// ---------------------------------------------------------------------
//  ADS1115 — single-shot, single-ended, ±4.096 V, 128 SPS
// ---------------------------------------------------------------------
static bool adsReadVolts(uint8_t ch, double& v) {
  const uint16_t cfg = 0x8000                       // start a conversion
                     | (uint16_t)((0x4 + ch) << 12) // AINx vs GND
                     | 0x0200                       // PGA ±4.096 V
                     | 0x0100                       // single-shot
                     | 0x0080                       // 128 SPS
                     | 0x0003;                      // comparator off
  if (!writeReg16(ADDR_ADS1115, 0x01, cfg)) return false;
  delay(9);                                         // 1/128 s conversion
  uint16_t raw;
  if (!readReg16(ADDR_ADS1115, 0x00, raw)) return false;
  v = (int16_t)raw * 4.096 / 32768.0;
  return true;
}

bool ldrRead(double& east, double& west, double& top, double& bottom) {
  double v[4];
  const uint8_t ch[4] = {LDR_CH_EAST, LDR_CH_WEST, LDR_CH_TOP, LDR_CH_BOTTOM};
  for (int i = 0; i < 4; i++) {
    if (!adsReadVolts(ch[i], v[i])) return false;
    v[i] = constrain(v[i] / LDR_FULL_SCALE_V, 0.0, 1.0);
  }
  east = v[0]; west = v[1]; top = v[2]; bottom = v[3];
  return true;
}

// ---------------------------------------------------------------------
//  INA226 — bus voltage 1.25 mV/bit (0x02), shunt voltage 2.5 µV/bit (0x01)
// ---------------------------------------------------------------------
bool inaBegin(uint8_t addr) {
  // averaging 16, conversion 1.1 ms, continuous shunt + bus
  return writeReg16(addr, 0x00, 0x4527);
}

bool inaRead(uint8_t addr, double shuntOhm, double& volts, double& amps) {
  uint16_t bus, sh;
  if (!readReg16(addr, 0x02, bus) || !readReg16(addr, 0x01, sh)) return false;
  volts = bus * 1.25e-3;
  amps = (int16_t)sh * 2.5e-6 / shuntOhm;
  return true;
}

}  // namespace hw
