// =====================================================================
//  HelioSu — dual-axis solar tracker with smart drip irrigation (ESP32)
//
//  Two loops, both driven by millis():
//    20 Hz  axis loop     angle sensors -> AxisController -> BTS7960 PWM
//     1 Hz  control loop  RTC, wind, battery, LDRs, soil -> Tracker,
//                         IrrigationController -> targets, pump
//  All decisions are made by the hardware-independent core library
//  (lib/heliosu), which is unit-tested and simulated on a PC.
// =====================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_task_wdt.h>
#include <time.h>
#include "config.h"
#include "heliosu.h"
#include "sensors.h"

using namespace heliosu;

// ---------------------------------------------------------------------
//  Core objects
// ---------------------------------------------------------------------
static TrackerConfig makeTrackerConfig() {
  TrackerConfig c;
  c.latitudeDeg = SITE_LAT;
  c.longitudeDeg = SITE_LON;
  return c;
}
static AxisConfig makeAzConfig() {
  AxisConfig c;
  c.softMinDeg = 60;  c.softMaxDeg = 300;
  c.stallTimeS = 6;                       // slew drive is slow
  return c;
}
static AxisConfig makeTiltConfig() {
  AxisConfig c;
  c.softMinDeg = 0;   c.softMaxDeg = 80;
  return c;
}
static IrrigationConfig makeIrrigationConfig() {
  IrrigationConfig c;
  c.utcOffsetH = UTC_OFFSET_H;
  return c;
}

Tracker tracker(makeTrackerConfig());
AxisController azAxis(makeAzConfig()), tiltAxis(makeTiltConfig());
IrrigationController irrigation(makeIrrigationConfig());
SocEstimator battery;
WindMeter wind(ANEMO_MS_PER_HZ);
WebServer server(80);

// ---------------------------------------------------------------------
//  Measured state (shared by the loops and the web page)
// ---------------------------------------------------------------------
struct State {
  int64_t utc = 0;
  bool rtcOk = false, azOk = false, tiltOk = false, ldrOk = false, batOk = false, pvOk = false;
  double az = 180, tilt = 0;
  double batV = 0, batA = 0, pvV = 0, pvA = 0, pvW = 0;
  double vwc = 0;
  double azDuty = 0, tiltDuty = 0;
  bool pump = false;
  bool resetRequest = false;
  uint32_t uptimeS = 0;
} st;

// ---------------------------------------------------------------------
//  Anemometer pulses (interrupt)
// ---------------------------------------------------------------------
static volatile uint32_t anemoPulses = 0;
static volatile uint32_t anemoLastUs = 0;

void IRAM_ATTR onAnemometer() {
  const uint32_t now = micros();
  if (now - anemoLastUs > 2000) {          // 2 ms debounce (reed contact)
    anemoPulses++;
    anemoLastUs = now;
  }
}

// ---------------------------------------------------------------------
//  Motors: BTS7960 = two PWM inputs, one per direction
// ---------------------------------------------------------------------
static void pwmAttach(uint8_t pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ_HZ, PWM_BITS);
#else
  static uint8_t nextChannel = 0;
  ledcSetup(nextChannel, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(pin, nextChannel++);
#endif
}

static void pwmWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// channel numbers follow the pwmAttach order in setup()
static void driveMotor(double duty, uint8_t pinR, uint8_t chR, uint8_t pinL, uint8_t chL, uint8_t pinEn) {
  const uint32_t maxDuty = (1u << PWM_BITS) - 1;
  const uint32_t d = (uint32_t)(fabs(duty) * maxDuty);
  digitalWrite(pinEn, d > 0 ? HIGH : LOW);  // driver off when idle: no standby current
  pwmWrite(pinR, chR, duty > 0 ? d : 0);
  pwmWrite(pinL, chL, duty < 0 ? d : 0);
}

static void motorsOff() {
  driveMotor(0, PIN_AZ_RPWM, 0, PIN_AZ_LPWM, 1, PIN_AZ_EN);
  driveMotor(0, PIN_TILT_RPWM, 2, PIN_TILT_LPWM, 3, PIN_TILT_EN);
}

// NC switches to GND with pull-up: HIGH = pressed or wire broken
static bool limit(uint8_t pin) { return digitalRead(pin) == HIGH; }

// ---------------------------------------------------------------------
//  Soil moisture: two-point calibration of the capacitive sensor
// ---------------------------------------------------------------------
static double readSoilVwc() {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_SOIL);
  const double raw = sum / 16.0;
  return SOIL_VWC_A + (raw - SOIL_RAW_A) * (SOIL_VWC_B - SOIL_VWC_A) / (double)(SOIL_RAW_B - SOIL_RAW_A);
}

// ---------------------------------------------------------------------
//  20 Hz: axis position loop
// ---------------------------------------------------------------------
static void axisLoop(double dt) {
  double a, t;
  st.azOk = hw::azimuthRead(a);
  if (st.azOk) st.az = a;
  st.tiltOk = hw::tiltRead(t);
  if (st.tiltOk) st.tilt = 0.8 * st.tilt + 0.2 * t;   // low-pass: panel vibration

  const TrackerOutputs& o = tracker.out();
  double az = 0, ti = 0;

  // Even in FAULT (e.g. the azimuth drive stalled) a storm must flatten the array.
  const bool storm = wind.mean60() >= 14.0 || wind.gust3() >= 20.0;
  if (o.mode == Mode::Fault && storm && tiltAxis.fault() == AxisFault::None) {
    if (st.tiltOk) ti = tiltAxis.update(0, st.tilt, limit(PIN_TILT_MIN), limit(PIN_TILT_MAX), dt);
    else           ti = limit(PIN_TILT_MIN) ? 0 : -1.0;
  } else if (o.motorsEnabled) {
    if (st.azOk)
      az = azAxis.update(o.azTargetDeg, st.az, limit(PIN_AZ_MIN), limit(PIN_AZ_MAX), dt);

    if (st.tiltOk) {
      ti = tiltAxis.update(o.tiltTargetDeg, st.tilt, limit(PIN_TILT_MIN), limit(PIN_TILT_MAX), dt);
    } else if (o.mode == Mode::WindStow || o.mode == Mode::Night) {
      // Tilt sensor lost: stow blind, retract until the bottom end switch
      ti = limit(PIN_TILT_MIN) ? 0 : -1.0;
    }
  }
  st.azDuty = az;
  st.tiltDuty = ti;
  driveMotor(AZ_MOTOR_SIGN * az, PIN_AZ_RPWM, 0, PIN_AZ_LPWM, 1, PIN_AZ_EN);
  driveMotor(TILT_MOTOR_SIGN * ti, PIN_TILT_RPWM, 2, PIN_TILT_LPWM, 3, PIN_TILT_EN);
}

// ---------------------------------------------------------------------
//  1 Hz: control loop
// ---------------------------------------------------------------------
static void controlLoop() {
  st.uptimeS++;

  // Time: the RTC is the reference; without it the tracker cannot work
  int64_t t;
  st.rtcOk = hw::rtcRead(t);
  if (st.rtcOk) st.utc = t; else st.utc += 1;

  // Wind: pulses of the last second
  noInterrupts();
  const uint32_t pulses = anemoPulses;
  anemoPulses = 0;
  interrupts();
  wind.addSecond(pulses);

  // Battery and PV
  double v, a;
  st.batOk = hw::inaRead(ADDR_INA_BAT, SHUNT_BAT_OHM, v, a);
  if (st.batOk) { st.batV = v; st.batA = BAT_CURRENT_SIGN * a; battery.update(st.batV, st.batA, 1.0); }
  st.pvOk = hw::inaRead(ADDR_INA_PV, SHUNT_PV_OHM, v, a);
  if (st.pvOk) { st.pvV = v; st.pvA = a; st.pvW = v * a; } else st.pvW = 0;

  // Tracker
  TrackerInputs in;
  in.unixUtc = st.utc;
  in.windMean60 = wind.mean60();
  in.windGust3 = wind.gust3();
  in.socPct = battery.soc();
  in.azMeasuredDeg = st.az;
  in.tiltMeasuredDeg = st.tilt;
  in.ldr.valid = hw::ldrRead(in.ldr.east, in.ldr.west, in.ldr.top, in.ldr.bottom);
  st.ldrOk = in.ldr.valid;
  in.axisFault = azAxis.fault() != AxisFault::None || tiltAxis.fault() != AxisFault::None ||
                 !st.rtcOk || !st.azOk;      // no tilt sensor is handled by the blind stow
  in.resetFault = st.resetRequest;
  if (st.resetRequest) { azAxis.clearFault(); tiltAxis.clearFault(); st.resetRequest = false; }
  const TrackerOutputs& o = tracker.update(in, 1.0);

  // Irrigation (tracker can veto: fault, low battery)
  st.vwc = readSoilVwc();
  const bool pumpWanted = irrigation.update(st.vwc, battery.soc(), st.pvW, st.utc, 1.0);
  st.pump = pumpWanted && o.pumpAllowed;
  digitalWrite(PIN_PUMP, st.pump ? HIGH : LOW);

  // LED: steady = tracking, slow blink = night/stow, fast blink = fault
  const bool led = o.mode == Mode::Track ? true
                 : o.mode == Mode::Fault ? (st.uptimeS % 2) : (st.uptimeS % 4 == 0);
  digitalWrite(PIN_LED, led);
}

// ---------------------------------------------------------------------
//  Wi-Fi monitoring: GET /status (JSON), POST /reset (clear a fault)
// ---------------------------------------------------------------------
static void handleStatus() {
  const TrackerOutputs& o = tracker.out();
  char buf[900];
  snprintf(buf, sizeof(buf),
           "{\"utc\":%lld,\"mode\":\"%s\","
           "\"sun\":{\"az\":%.2f,\"el\":%.2f},"
           "\"target\":{\"az\":%.2f,\"tilt\":%.2f},\"ldr_offset\":{\"az\":%.2f,\"tilt\":%.2f},"
           "\"panel\":{\"az\":%.2f,\"tilt\":%.2f},"
           "\"wind\":{\"mean60\":%.1f,\"gust3\":%.1f},"
           "\"battery\":{\"soc\":%.1f,\"v\":%.2f,\"a\":%.2f},\"pv_w\":%.0f,"
           "\"soil_vwc\":%.3f,\"pump\":%s,\"pump_reason\":\"%s\",\"pump_today_min\":%.0f,"
           "\"stow_test_s\":%.0f,"
           "\"sensors\":{\"rtc\":%d,\"az\":%d,\"tilt\":%d,\"ldr\":%d,\"bat\":%d,\"pv\":%d},"
           "\"uptime_s\":%lu}",
           (long long)st.utc, modeName(o.mode), o.sun.azimuthDeg, o.sun.elevationDeg,
           o.azTargetDeg, o.tiltTargetDeg, o.azOffsetDeg, o.tiltOffsetDeg, st.az, st.tilt,
           wind.mean60(), wind.gust3(), battery.soc(), st.batV, st.batA, st.pvW,
           st.vwc, st.pump ? "true" : "false", pumpReasonText(irrigation.reason()), irrigation.runTodayS() / 60,
           tracker.lastStowTestS(),
           st.rtcOk, st.azOk, st.tiltOk, st.ldrOk, st.batOk, st.pvOk, (unsigned long)st.uptimeS);
  server.send(200, "application/json", buf);
}

static void handleReset() {
  st.resetRequest = true;
  server.send(200, "text/plain", "fault reset requested\n");
}

static void wifiBegin() {
  if (strlen(WIFI_SSID) == 0) return;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true);                     // modem sleep: keeps self-consumption low
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  configTime(0, 0, "pool.ntp.org", "time.google.com");   // UTC from NTP when online
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/reset", HTTP_POST, handleReset);
  server.begin();
}

// Once a day, correct the RTC from NTP if Wi-Fi is up
static void ntpSync() {
  static uint32_t lastSyncS = 0;
  if (WiFi.status() != WL_CONNECTED) return;
  if (lastSyncS != 0 && st.uptimeS - lastSyncS < 86400) return;
  const time_t now = time(nullptr);
  if (now > 1700000000) {                  // NTP has answered
    hw::rtcWrite((int64_t)now);
    lastSyncS = st.uptimeS;
    Serial.printf("# RTC set from NTP: %ld\n", (long)now);
  }
}

// ---------------------------------------------------------------------
//  Button: short press = reset fault
// ---------------------------------------------------------------------
static void checkButton() {
  static bool last = HIGH;
  static uint32_t changed = 0;
  const bool now = digitalRead(PIN_BUTTON);
  if (now != last && millis() - changed > 40) {
    changed = millis();
    last = now;
    if (now == LOW) st.resetRequest = true;
  }
}

// ---------------------------------------------------------------------
//  setup / loop
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  // Outputs first, all off
  const uint8_t outputs[] = {PIN_AZ_EN, PIN_TILT_EN, PIN_PUMP, PIN_LED};
  for (uint8_t p : outputs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmAttach(PIN_AZ_RPWM);   // channel 0
  pwmAttach(PIN_AZ_LPWM);   // channel 1
  pwmAttach(PIN_TILT_RPWM); // channel 2
  pwmAttach(PIN_TILT_LPWM); // channel 3
  motorsOff();

  const uint8_t inputs[] = {PIN_AZ_MIN, PIN_AZ_MAX, PIN_TILT_MIN, PIN_TILT_MAX, PIN_BUTTON, PIN_ANEMOMETER};
  for (uint8_t p : inputs) pinMode(p, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ANEMOMETER), onAnemometer, FALLING);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL, ADC_11db);

  hw::i2cBegin(PIN_SDA, PIN_SCL);
  hw::tiltBegin();
  hw::inaBegin(ADDR_INA_BAT);
  hw::inaBegin(ADDR_INA_PV);

  // Battery: start from the resting voltage, then count amp-hours
  double v, a;
  if (hw::inaRead(ADDR_INA_BAT, SHUNT_BAT_OHM, v, a)) battery.initFromRestVoltage(v);

  int64_t t;
  if (hw::rtcRead(t)) st.utc = t;
  double ang;
  if (hw::tiltRead(ang)) st.tilt = ang;

  wifiBegin();

  // Hardware watchdog: a hung loop restarts the controller
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdt = {WATCHDOG_S * 1000, 0, true};
  esp_task_wdt_reconfigure(&wdt);
#else
  esp_task_wdt_init(WATCHDOG_S, true);
#endif
  esp_task_wdt_add(NULL);

  Serial.println("# HelioSu tracker started");
}

void loop() {
  static uint32_t nextAxis = 0, nextControl = 0, nextLog = 0;
  const uint32_t now = millis();

  if ((int32_t)(now - nextAxis) >= 0) {
    nextAxis = now + AXIS_PERIOD_MS;
    axisLoop(AXIS_PERIOD_MS / 1000.0);
  }
  if ((int32_t)(now - nextControl) >= 0) {
    nextControl = now + CONTROL_PERIOD_MS;
    controlLoop();
    ntpSync();
  }
  if ((int32_t)(now - nextLog) >= 0) {
    nextLog = now + LOG_PERIOD_MS;
    const TrackerOutputs& o = tracker.out();
    Serial.printf("%-11s sun %6.1f/%5.1f  tgt %6.1f/%5.1f  pan %6.1f/%5.1f  wind %4.1f  soc %5.1f  vwc %.3f  pump %d\n",
                  modeName(o.mode), o.sun.azimuthDeg, o.sun.elevationDeg, o.azTargetDeg, o.tiltTargetDeg,
                  st.az, st.tilt, wind.mean60(), battery.soc(), st.vwc, st.pump);
  }

  checkButton();
  server.handleClient();
  esp_task_wdt_reset();
}
