#include "irrigation.h"

namespace heliosu {

const char* pumpReasonText(PumpReason r) {
  switch (r) {
    case PumpReason::Off_SoilWet:     return "soil wet";
    case PumpReason::On_SoilDry:      return "soil dry";
    case PumpReason::On_Refilling:    return "refilling";
    case PumpReason::Off_LowBattery:  return "battery low";
    case PumpReason::Off_NotEnoughPv: return "waiting for sun";
    case PumpReason::Off_RunLimit:    return "run limit";
    case PumpReason::Off_Resting:     return "resting";
    case PumpReason::Off_DailyLimit:  return "daily limit";
    case PumpReason::Off_SensorFault: return "soil sensor fault";
  }
  return "?";
}

bool IrrigationController::update(double vwc, double soc, double pvW, int64_t utc, double dt) {
  // New local day: reset the daily water budget
  const int64_t day = (utc + (int64_t)c_.utcOffsetH * 3600) / 86400;
  if (day != day_) { day_ = day; runToday_ = 0; }

  // Bookkeeping for the time spent in the previous state
  if (on_) { runS_ += dt; runToday_ += dt; } else { offS_ += dt; }

  // Soil need with hysteresis: dry below start, satisfied at stop
  const bool sensorOk = vwc >= c_.minValidVwc && vwc <= c_.maxValidVwc;
  if (sensorOk) {
    if (vwc < c_.startVwc) wantWater_ = true;
    else if (vwc >= c_.stopVwc) wantWater_ = false;
  }

  // Energy rule
  const bool energyOk = soc >= c_.socBattery || (soc >= c_.socOff && pvW >= c_.pumpPowerW);

  // Decide, most important reason first
  bool on = false;
  if (!sensorOk)                           reason_ = PumpReason::Off_SensorFault;
  else if (!wantWater_)                    reason_ = PumpReason::Off_SoilWet;
  else if (soc < c_.socOff)                reason_ = PumpReason::Off_LowBattery;
  else if (!energyOk)                      reason_ = PumpReason::Off_NotEnoughPv;
  else if (runToday_ >= c_.dailyMaxRunS)   reason_ = PumpReason::Off_DailyLimit;
  else if (on_ && runS_ >= c_.maxRunS)     reason_ = PumpReason::Off_RunLimit;
  else if (!on_ && offS_ < c_.minOffS)     reason_ = PumpReason::Off_Resting;
  else {
    on = true;
    reason_ = vwc < c_.startVwc ? PumpReason::On_SoilDry : PumpReason::On_Refilling;
  }

  if (on && !on_) runS_ = 0;
  if (!on && on_) offS_ = 0;
  on_ = on;
  return on_;
}

}  // namespace heliosu
