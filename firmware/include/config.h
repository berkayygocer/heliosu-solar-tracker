// =====================================================================
//  HelioSu — hardware configuration (ESP32 DevKitC)
//  Pins, I2C addresses and sensor calibration. Control thresholds live
//  in TrackerConfig / IrrigationConfig (lib/heliosu) and are set in main.
// =====================================================================
#pragma once
#include <stdint.h>

// ---------- Wi-Fi monitoring (leave SSID empty to run without Wi-Fi) ----------
#define WIFI_SSID ""
#define WIFI_PASS ""

// ---------- Site ----------
constexpr double SITE_LAT = 41.03;   // Davutpaşa campus, İstanbul
constexpr double SITE_LON = 28.89;
constexpr int    UTC_OFFSET_H = 3;   // Türkiye (no daylight saving)

// ---------- I2C bus ----------
constexpr uint8_t PIN_SDA = 21;
constexpr uint8_t PIN_SCL = 22;
constexpr uint8_t ADDR_DS3231  = 0x68;  // real-time clock (keeps UTC)
constexpr uint8_t ADDR_MPU6050 = 0x69;  // tilt inclinometer, AD0 tied HIGH (0x68 is the RTC)
constexpr uint8_t ADDR_ADS1115 = 0x48;  // 4 × LDR, 16-bit ADC
constexpr uint8_t ADDR_INA_BAT = 0x40;  // battery current / voltage
constexpr uint8_t ADDR_INA_PV  = 0x41;  // charger output = PV power
constexpr uint8_t ADDR_AS5600  = 0x36;  // azimuth magnetic angle sensor

// ---------- Drives (2 × BTS7960 H-bridge, 24 V) ----------
constexpr uint8_t PIN_AZ_RPWM   = 25;   // + = clockwise seen from above (east -> south -> west)
constexpr uint8_t PIN_AZ_LPWM   = 26;
constexpr uint8_t PIN_AZ_EN     = 27;   // R_EN + L_EN; LOW = driver off (standby, saves power)
constexpr uint8_t PIN_TILT_RPWM = 32;   // + = actuator extends = more tilt
constexpr uint8_t PIN_TILT_LPWM = 33;
constexpr uint8_t PIN_TILT_EN   = 14;
constexpr uint32_t PWM_FREQ_HZ  = 20000; // above hearing
constexpr uint8_t  PWM_BITS     = 10;
constexpr int AZ_MOTOR_SIGN   = +1;     // flip to -1 if the axis runs the wrong way
constexpr int TILT_MOTOR_SIGN = +1;

// ---------- End switches (normally closed to GND: a broken wire reads as "pressed") ----------
constexpr uint8_t PIN_AZ_MIN   = 16;
constexpr uint8_t PIN_AZ_MAX   = 17;
constexpr uint8_t PIN_TILT_MIN = 18;
constexpr uint8_t PIN_TILT_MAX = 19;

// ---------- Other I/O ----------
constexpr uint8_t PIN_ANEMOMETER = 23;  // reed contact to GND, interrupt on falling edge
constexpr uint8_t PIN_SOIL       = 36;  // capacitive soil sensor, ADC1 (works with Wi-Fi on)
constexpr uint8_t PIN_PUMP       = 13;  // logic-level MOSFET gate (IRLZ44N), flyback diode on the pump
constexpr uint8_t PIN_BUTTON     = 4;   // to GND: short press = reset fault
constexpr uint8_t PIN_LED        = 2;   // on-board LED

// ---------- Sensor calibration ----------
// Azimuth: AS5600 reads the column angle; offset so that 180° = facing south
constexpr double AZ_SENSOR_OFFSET_DEG = 0.0;
constexpr int    AZ_SENSOR_SIGN       = +1;
// Tilt: MPU-6050 on the panel frame, its Z axis along the panel normal
constexpr double TILT_SENSOR_OFFSET_DEG = 0.0;
// Anemometer: wind speed per pulse per second (typical cup anemometer)
constexpr double ANEMO_MS_PER_HZ = 0.667;
// Soil sensor: two-point calibration with oven-dried samples (target ±0.03 m³/m³)
constexpr int    SOIL_RAW_A = 2850;  constexpr double SOIL_VWC_A = 0.05;
constexpr int    SOIL_RAW_B = 1350;  constexpr double SOIL_VWC_B = 0.40;
// LDR dividers: LDR to 3.3 V, 10 kΩ to GND; ADS1115 channels
constexpr uint8_t LDR_CH_EAST = 0, LDR_CH_WEST = 1, LDR_CH_TOP = 2, LDR_CH_BOTTOM = 3;
constexpr double  LDR_FULL_SCALE_V = 3.3;
// Current shunts read by the INA226s (75 mV at 50 A)
constexpr double SHUNT_BAT_OHM = 0.0015;
constexpr double SHUNT_PV_OHM  = 0.0015;
constexpr int    BAT_CURRENT_SIGN = +1;  // + = charging; flip if the shunt is reversed

// ---------- Timing ----------
constexpr uint32_t AXIS_PERIOD_MS    = 50;    // 20 Hz position loop
constexpr uint32_t CONTROL_PERIOD_MS = 1000;  // sensors, tracker, pump
constexpr uint32_t LOG_PERIOD_MS     = 10000;
constexpr uint32_t WATCHDOG_S        = 8;
