#include "battery.h"

namespace heliosu {

// Typical LiFePO4 resting cell voltage vs. state of charge
static const double kOcvV[]   = {2.80, 3.00, 3.15, 3.20, 3.22, 3.25, 3.27, 3.29, 3.30, 3.32, 3.35, 3.40};
static const double kOcvSoc[] = {0,    5,    10,   20,   30,   40,   50,   60,   70,   80,   90,   100};
static const int kOcvN = sizeof(kOcvV) / sizeof(kOcvV[0]);

double SocEstimator::socFromCellOcv(double v) {
  if (v <= kOcvV[0]) return 0;
  if (v >= kOcvV[kOcvN - 1]) return 100;
  for (int i = 1; i < kOcvN; i++) {
    if (v <= kOcvV[i]) {
      const double f = (v - kOcvV[i - 1]) / (kOcvV[i] - kOcvV[i - 1]);
      return kOcvSoc[i - 1] + f * (kOcvSoc[i] - kOcvSoc[i - 1]);
    }
  }
  return 100;
}

void SocEstimator::setSoc(double s) { soc_ = s < 0 ? 0 : (s > 100 ? 100 : s); }

void SocEstimator::initFromRestVoltage(double packV) { setSoc(socFromCellOcv(packV / c_.cells)); }

void SocEstimator::update(double packV, double currentA, double dtS) {
  // Coulomb counting
  setSoc(soc_ + currentA * dtS / 3600.0 / c_.capacityAh * 100.0);

  const double cellV = packV / c_.cells;
  // Full: charger in the constant-voltage tail
  if (currentA > 0 && currentA < c_.fullTailA && cellV >= c_.fullCellV) setSoc(100);
  // Nearly empty: voltage collapses under load
  if (currentA < 0 && cellV < c_.emptyCellV && soc_ > 5) setSoc(5);
}

}  // namespace heliosu
