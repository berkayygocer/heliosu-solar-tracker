#include "tracker.h"
#include <math.h>

namespace heliosu {

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Track:      return "TRACK";
    case Mode::Night:      return "NIGHT";
    case Mode::WindStow:   return "WIND_STOW";
    case Mode::LowBattery: return "LOW_BATTERY";
    case Mode::StowTest:   return "STOW_TEST";
    case Mode::Fault:      return "FAULT";
  }
  return "?";
}

// Sun-pointing target plus the light-sensor correction
void Tracker::trackTarget(const TrackerInputs& in) {
  // Panel normal points at the sun: azimuth = sun azimuth, tilt = sun zenith
  baseAz_ = clamp(o_.sun.azimuthDeg, c_.azMinDeg, c_.azMaxDeg);
  baseTilt_ = clamp(o_.sun.zenithDeg, c_.tiltMinDeg, c_.tiltMaxDeg);

  // LDR correction, only when the panel has reached the previous target
  // (otherwise the sensors measure the movement, not the pointing error)
  const bool settled = fabs(in.azMeasuredDeg - o_.azTargetDeg) < c_.moveThresholdDeg &&
                       fabs(in.tiltMeasuredDeg - o_.tiltTargetDeg) < c_.moveThresholdDeg;
  if (in.ldr.valid && settled) {
    const double ew = in.ldr.east + in.ldr.west;
    const double tb = in.ldr.top + in.ldr.bottom;
    if (ew >= c_.ldrMinSum) {
      // East brighter -> the sun is further east (smaller azimuth) than the panel
      const double errDeg = c_.ldrDegPerUnit * (in.ldr.east - in.ldr.west) / ew;
      if (fabs(errDeg) > c_.ldrDeadbandDeg) o_.azOffsetDeg -= c_.ldrGain * errDeg;
    }
    if (tb >= c_.ldrMinSum) {
      // Top brighter -> the sun is higher than the panel normal -> less tilt
      const double errDeg = c_.ldrDegPerUnit * (in.ldr.top - in.ldr.bottom) / tb;
      if (fabs(errDeg) > c_.ldrDeadbandDeg) o_.tiltOffsetDeg -= c_.ldrGain * errDeg;
    }
    o_.azOffsetDeg = clamp(o_.azOffsetDeg, -c_.ldrMaxOffsetDeg, c_.ldrMaxOffsetDeg);
    o_.tiltOffsetDeg = clamp(o_.tiltOffsetDeg, -c_.ldrMaxOffsetDeg, c_.ldrMaxOffsetDeg);
  }

  o_.azTargetDeg = clamp(baseAz_ + o_.azOffsetDeg, c_.azMinDeg, c_.azMaxDeg);
  o_.tiltTargetDeg = clamp(baseTilt_ + o_.tiltOffsetDeg, c_.tiltMinDeg, c_.tiltMaxDeg);
}

const TrackerOutputs& Tracker::update(const TrackerInputs& in, double dt) {
  o_.sun = sunPosition(in.unixUtc, c_.latitudeDeg, c_.longitudeDeg);
  sinceTargetS_ += dt;
  if (lastTestUtc_ == 0) lastTestUtc_ = in.unixUtc;   // first stow test one week after power-up

  // ---- latch conditions (each with its own hysteresis)
  if (in.axisFault) fault_ = true;
  if (in.resetFault && !in.axisFault) fault_ = false;

  if (in.windMean60 >= c_.stowWindMs || in.windGust3 >= c_.stowGustMs) { windStow_ = true; calmS_ = 0; }
  if (windStow_) {
    calmS_ = in.windMean60 < c_.releaseWindMs ? calmS_ + dt : 0;
    if (calmS_ >= c_.releaseHoldS) windStow_ = false;
  }

  if (in.socPct < c_.lowSocOn) lowBatt_ = true;
  if (in.socPct >= c_.lowSocOff) lowBatt_ = false;

  if (o_.sun.elevationDeg < c_.nightBelowElDeg) night_ = true;
  if (o_.sun.elevationDeg > c_.dayAboveElDeg) night_ = false;

  // Weekly stow test: start in calm, sunny, well-charged conditions
  if (!testing_ && !night_ && !windStow_ && !lowBatt_ && !fault_ &&
      in.windMean60 < c_.stowTestMaxWindMs && in.socPct >= c_.stowTestMinSoc &&
      (double)(in.unixUtc - lastTestUtc_) >= c_.stowTestEveryS &&
      in.tiltMeasuredDeg > c_.stowTiltDeg + 10) {   // must have somewhere to move
    testing_ = true;
    testS_ = 0;
  }

  // ---- pick the mode, highest priority first
  Mode prev = o_.mode;
  if (fault_)          o_.mode = Mode::Fault;
  else if (windStow_)  o_.mode = Mode::WindStow;
  else if (lowBatt_)   o_.mode = Mode::LowBattery;
  else if (night_)     o_.mode = Mode::Night;
  else if (testing_)   o_.mode = Mode::StowTest;
  else                 o_.mode = Mode::Track;
  if (testing_ && o_.mode != Mode::StowTest) testing_ = false;  // interrupted: try again later

  // ---- targets per mode
  switch (o_.mode) {
    case Mode::Fault:
    case Mode::LowBattery:
      o_.motorsEnabled = false;          // hold (self-locking drives)
      break;

    case Mode::WindStow:
      o_.motorsEnabled = true;
      o_.tiltTargetDeg = c_.stowTiltDeg; // flat; azimuth stays where it is
      o_.azTargetDeg = in.azMeasuredDeg;
      break;

    case Mode::Night:
      o_.motorsEnabled = true;
      o_.tiltTargetDeg = c_.stowTiltDeg;
      o_.azTargetDeg = c_.nightAzimuthDeg;
      break;

    case Mode::StowTest:
      o_.motorsEnabled = true;
      o_.tiltTargetDeg = c_.stowTiltDeg;
      o_.azTargetDeg = in.azMeasuredDeg;
      testS_ += dt;
      if (in.tiltMeasuredDeg <= c_.stowTiltDeg + 1.0 || testS_ > 3 * c_.stowTestLimitS) {
        lastTestS_ = testS_;             // > limit means the test failed
        lastTestUtc_ = in.unixUtc;
        testing_ = false;
        sinceTargetS_ = 1e9;             // resume tracking at once
      }
      break;

    case Mode::Track:
      o_.motorsEnabled = true;
      if (prev != Mode::Track || sinceTargetS_ >= c_.targetPeriodS) {
        sinceTargetS_ = 0;
        trackTarget(in);
      }
      break;
  }

  o_.pumpAllowed = o_.mode != Mode::Fault && o_.mode != Mode::LowBattery;
  return o_;
}

}  // namespace heliosu
