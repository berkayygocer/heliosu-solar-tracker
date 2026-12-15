#include "axis.h"
#include <math.h>

namespace heliosu {

double AxisController::update(double target, double measured, bool limitLow, bool limitHigh, double dt) {
  if (fault_ != AxisFault::None) { moving_ = false; return 0; }

  const double err = clampTarget(target) - measured;
  const double aerr = fabs(err);

  // Hysteresis: start above startBand, keep going until inside stopBand
  if (!moving_ && aerr > c_.startBandDeg) { moving_ = true; stallT_ = 0; stallRef_ = measured; }
  if (moving_ && aerr < c_.stopBandDeg) moving_ = false;
  if (!moving_) return 0;

  // Never drive into a pressed end switch. If the target is the end of the
  // travel anyway (e.g. tilt 0° for a stow), the switch means "arrived".
  // Otherwise the angle sensor disagrees with the switch: that is a fault.
  if ((err < 0 && limitLow) || (err > 0 && limitHigh)) {
    moving_ = false;
    const double t = clampTarget(target);
    const bool targetAtEnd = (err < 0 && t <= c_.softMinDeg + c_.startBandDeg) ||
                             (err > 0 && t >= c_.softMaxDeg - c_.startBandDeg);
    if (!targetAtEnd) fault_ = AxisFault::LimitSwitch;
    return 0;
  }

  // Duty: full speed far away, linear ramp to minDuty inside the slow zone
  double duty = c_.maxDuty;
  if (aerr < c_.slowZoneDeg) duty = c_.minDuty + (c_.maxDuty - c_.minDuty) * aerr / c_.slowZoneDeg;

  // Stall detection
  stallT_ += dt;
  if (stallT_ >= c_.stallTimeS) {
    if (fabs(measured - stallRef_) < c_.stallMoveDeg) {
      moving_ = false;
      fault_ = AxisFault::Stall;
      return 0;
    }
    stallT_ = 0;
    stallRef_ = measured;
  }
  return err > 0 ? duty : -duty;
}

}  // namespace heliosu
