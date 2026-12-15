// Tracker: decides where the array should point, in priority order
//
//   FAULT       an axis stalled or hit an end switch   -> motors off, wait for reset
//   WIND_STOW   1-min mean >= 14 m/s or 3-s gust >= 20  -> tilt flat (0°), within 90 s
//               released after 15 min below 9 m/s
//   LOW_BATTERY SoC < 20 %                              -> no tracking, no pump; the
//               battery keeps a reserve for one stow movement (stow still overrides)
//   NIGHT       sun below the horizon                   -> flat and facing east for the morning
//   STOW_TEST   once a week in calm weather             -> drive to stow, time it, resume
//   TRACK       sun position from the clock every minute, corrected by 4 LDRs
#pragma once
#include <stdint.h>
#include "sun_position.h"

namespace heliosu {

enum class Mode : uint8_t { Track, Night, WindStow, LowBattery, StowTest, Fault };
const char* modeName(Mode m);

struct TrackerConfig {
  double latitudeDeg  = 41.03;   // Davutpaşa campus, İstanbul (test plot)
  double longitudeDeg = 28.89;

  double azMinDeg = 60, azMaxDeg = 300;   // worm-gear slew drive range
  double tiltMinDeg = 0, tiltMaxDeg = 80; // linear actuator range (0 = flat)

  double nightAzimuthDeg  = 90;   // face east overnight
  double nightBelowElDeg  = -1;   // enter NIGHT below this sun elevation
  double dayAboveElDeg    = 2;    // leave NIGHT above this

  double stowWindMs       = 14;   // 1-min mean
  double stowGustMs       = 20;   // 3-s gust (instant trigger)
  double releaseWindMs    = 9;
  double releaseHoldS     = 15 * 60;
  double stowTiltDeg      = 0;

  double lowSocOn  = 20;          // %
  double lowSocOff = 25;          // % (hysteresis)

  double targetPeriodS    = 60;   // new target every minute
  double moveThresholdDeg = 1.0;  // move only if the estimated error exceeds 1°

  // Light-sensor correction: e = (A - B) / (A + B)
  double ldrMinSum      = 0.4;    // sum of a sensor pair (0–2) needed to trust it (clouds)
  double ldrDegPerUnit  = 20;     // estimated pointing error in degrees per unit of e
  double ldrMaxOffsetDeg = 5;     // the correction never exceeds ±5°
  double ldrGain        = 0.5;    // apply half of the measured error each minute
  double ldrDeadbandDeg = 0.3;    // ignore smaller errors (sensor noise)

  double stowTestEveryS   = 7 * 86400.0;
  double stowTestMaxWindMs = 5;
  double stowTestMinSoc   = 50;
  double stowTestLimitS   = 90;   // pass if stow is reached within 90 s
};

struct LdrReading {
  double east = 0, west = 0, top = 0, bottom = 0;  // normalised 0–1
  bool valid = false;
};

struct TrackerInputs {
  int64_t unixUtc = 0;
  double windMean60 = 0, windGust3 = 0;
  double socPct = 100;
  LdrReading ldr;
  double azMeasuredDeg = 180, tiltMeasuredDeg = 0;
  bool axisFault = false;
  bool resetFault = false;
};

struct TrackerOutputs {
  Mode mode = Mode::Night;
  SunPosition sun = {0, 0, 90};
  double azTargetDeg = 90, tiltTargetDeg = 0;
  bool motorsEnabled = false;   // false: hold position, motors off
  bool pumpAllowed = false;     // tracker-level veto (fault / low battery)
  double azOffsetDeg = 0, tiltOffsetDeg = 0;  // current LDR correction
};

class Tracker {
 public:
  explicit Tracker(const TrackerConfig& c = TrackerConfig()) : c_(c) {}
  const TrackerOutputs& update(const TrackerInputs& in, double dtS);
  const TrackerOutputs& out() const { return o_; }

  // Result of the last weekly stow test (seconds to reach stow, <0 = none yet)
  double lastStowTestS() const { return lastTestS_; }
  bool lastStowTestPassed() const { return lastTestS_ >= 0 && lastTestS_ <= c_.stowTestLimitS; }

 private:
  void trackTarget(const TrackerInputs& in);
  static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

  TrackerConfig c_;
  TrackerOutputs o_;
  bool windStow_ = false, lowBatt_ = false, night_ = true, fault_ = false, testing_ = false;
  double calmS_ = 0, sinceTargetS_ = 1e9, testS_ = 0, lastTestS_ = -1;
  int64_t lastTestUtc_ = 0;
  double baseAz_ = 180, baseTilt_ = 0;
};

}  // namespace heliosu
