#include "wind.h"

namespace heliosu {

void WindMeter::addSecond(uint32_t pulses) { addSpeed(pulses * k_); }

void WindMeter::addSpeed(double ms) {
  buf_[head_] = ms;
  head_ = (head_ + 1) % 60;
  if (n_ < 60) n_++;
}

double WindMeter::mean60() const {
  if (!n_) return 0.0;
  double s = 0;
  for (int i = 0; i < n_; i++) s += buf_[(head_ + 59 - i) % 60];
  return s / n_;
}

double WindMeter::gust3() const {
  double g = 0;
  for (int i = 0; i + 2 < n_; i++) {
    double s = 0;
    for (int k = 0; k < 3; k++) s += buf_[(head_ + 59 - i - k) % 60];
    if (s / 3 > g) g = s / 3;
  }
  return g;
}

}  // namespace heliosu
