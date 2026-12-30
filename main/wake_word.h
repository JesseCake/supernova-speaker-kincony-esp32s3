#pragma once
#include <cstdint>
#include <cstddef>

class WakeWordEngine {
 public:
  bool begin();
  void reset();
  bool feed(const int16_t *samples, size_t n);
  float probability() const { return last_avg_; }

 private:
  bool processStep();
  float last_avg_ = 0.0f;
};