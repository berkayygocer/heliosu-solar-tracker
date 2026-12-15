// Wind meter: turns one-second anemometer pulse counts into the two
// values the stow logic needs — the 1-minute mean and the 3-second gust.
#pragma once
#include <stdint.h>

namespace heliosu {

class WindMeter {
 public:
  // msPerHz: wind speed per pulse/second (cup anemometers: ~0.667 m/s per Hz)
  explicit WindMeter(double msPerHz = 0.667) : k_(msPerHz) {}

  // Call once per second with the pulses counted in that second
  void addSecond(uint32_t pulses);
  // Or with a speed directly (simulation, other sensors)
  void addSpeed(double ms);

  double mean60() const;   // m/s, mean of the last 60 s (fewer at start-up)
  double gust3() const;    // m/s, highest 3-s mean within the last 60 s
  double last() const { return n_ ? buf_[(head_ + 59) % 60] : 0.0; }

 private:
  double k_;
  double buf_[60] = {0};
  int head_ = 0;   // next slot to write
  int n_ = 0;      // valid samples (max 60)
};

}  // namespace heliosu
