// State of charge of the 8-cell LiFePO4 battery (25.6 V, 50 Ah).
//
// A LiFePO4 voltage curve is almost flat between 20 % and 90 %, so voltage
// alone cannot tell the charge. The estimator counts amp-hours (coulomb
// counting, INA226 shunt) and corrects itself at the two ends where the
// voltage is meaningful: full charge and nearly empty.
#pragma once

namespace heliosu {

struct BatteryConfig {
  int    cells          = 8;
  double capacityAh     = 50.0;
  double fullCellV      = 3.45;   // charging at/above this with low current = full
  double fullTailA      = 1.5;    // charge current below this at fullCellV = 100 %
  double emptyCellV     = 3.00;   // under load below this = about 5 %
};

class SocEstimator {
 public:
  explicit SocEstimator(const BatteryConfig& c = BatteryConfig()) : c_(c) {}

  // Rough start value from the resting (open-circuit) voltage
  void initFromRestVoltage(double packV);
  // currentA: + charging, - discharging; dtS: seconds since the last call
  void update(double packV, double currentA, double dtS);

  double soc() const { return soc_; }   // 0–100 %
  void   setSoc(double s);

  static double socFromCellOcv(double cellV);

 private:
  BatteryConfig c_;
  double soc_ = 50.0;
};

}  // namespace heliosu
