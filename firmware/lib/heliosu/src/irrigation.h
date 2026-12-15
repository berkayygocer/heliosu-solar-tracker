// Drip-irrigation pump rules: water only when the soil needs it and the
// energy allows it.
//
// Soil (FAO-56, tomato on loam): field capacity 0.30, wilting point 0.14,
// allowed depletion p = 0.4  ->  start at 0.30 - 0.4 x 0.16 = 0.24 m³/m³,
// keep running until the soil is refilled to 0.28 m³/m³.
//
// Battery: below 30 % no pumping; 30–50 % only while the PV array alone
// covers the pump; above 50 % the pump may also run from the battery.
#pragma once
#include <stdint.h>

namespace heliosu {

struct IrrigationConfig {
  double startVwc      = 0.24;   // m³/m³: pump on below this
  double stopVwc       = 0.28;   // m³/m³: pump off at/above this
  double minValidVwc   = 0.02;   // outside this range the sensor is faulty
  double maxValidVwc   = 0.60;
  double socOff        = 30;     // %: below = no pumping
  double socBattery    = 50;     // %: above = pump may use the battery
  double pumpPowerW    = 120;    // pump draw, to compare with the PV power
  double maxRunS       = 20 * 60;   // one run at most 20 min
  double minOffS       = 10 * 60;   // then rest 10 min (soil sensor catches up)
  double dailyMaxRunS  = 120 * 60;  // daily water limit
  int    utcOffsetH    = 3;         // local day for the daily limit (Türkiye)
};

enum class PumpReason : uint8_t {
  Off_SoilWet, On_SoilDry, On_Refilling, Off_LowBattery, Off_NotEnoughPv,
  Off_RunLimit, Off_Resting, Off_DailyLimit, Off_SensorFault
};

const char* pumpReasonText(PumpReason r);

class IrrigationController {
 public:
  explicit IrrigationController(const IrrigationConfig& c = IrrigationConfig()) : c_(c) {}

  bool update(double vwc, double socPct, double pvPowerW, int64_t unixUtc, double dtS);

  bool pumpOn() const { return on_; }
  PumpReason reason() const { return reason_; }
  double runTodayS() const { return runToday_; }

 private:
  IrrigationConfig c_;
  bool on_ = false, wantWater_ = false;
  PumpReason reason_ = PumpReason::Off_SoilWet;
  double runS_ = 0, offS_ = 1e9, runToday_ = 0;
  int64_t day_ = -1;
};

}  // namespace heliosu
