// Position controller for one axis (azimuth slew drive or tilt actuator).
//
// Both drives are slow DC motors behind self-locking gears, so the axis
// holds its position with the motor off. The controller therefore only
// runs the motor when the error is large enough, slows down near the
// target, and stops with a small hysteresis band to avoid hunting.
// It also refuses to push into a limit switch and detects a stalled drive.
#pragma once

namespace heliosu {

struct AxisConfig {
  double softMinDeg   = 0;
  double softMaxDeg   = 80;
  double startBandDeg = 1.0;   // start moving when |error| > this
  double stopBandDeg  = 0.3;   // stop when |error| < this
  double slowZoneDeg  = 5.0;   // ramp down the duty inside this zone
  double minDuty      = 0.35;  // below this the motor does not turn under load
  double maxDuty      = 1.0;
  double stallTimeS   = 5.0;   // driving for this long ...
  double stallMoveDeg = 0.2;   // ... with less movement than this = stall
};

enum class AxisFault { None, Stall, LimitSwitch };

class AxisController {
 public:
  explicit AxisController(const AxisConfig& c) : c_(c) {}

  // Returns the motor duty -1…+1 (+ = towards larger angles).
  // limitLow/limitHigh: end switches (true = pressed or wire broken).
  double update(double targetDeg, double measuredDeg, bool limitLow, bool limitHigh, double dtS);

  bool moving() const { return moving_; }
  AxisFault fault() const { return fault_; }
  void clearFault() { fault_ = AxisFault::None; stallT_ = 0; }
  double clampTarget(double t) const { return t < c_.softMinDeg ? c_.softMinDeg : (t > c_.softMaxDeg ? c_.softMaxDeg : t); }

 private:
  AxisConfig c_;
  bool moving_ = false;
  AxisFault fault_ = AxisFault::None;
  double stallT_ = 0, stallRef_ = 0;
};

}  // namespace heliosu
