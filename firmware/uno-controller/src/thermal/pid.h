#pragma once

namespace tokos {

struct PidConfig {
  float kp;
  float ki;
  float kd;
  float i_zone_c;  // the integral only works when the error is smaller than this
  float tau_s;     // low pass filter on the measurement, so noise does not reach the D term
};

class Pid {
 public:
  explicit Pid(const PidConfig& cfg) : cfg_(cfg), integral_(0.0f), meas_f_(0.0f), have_(false) {}
  void reset() {
    integral_ = 0.0f;
    have_ = false;
  }
  // Returns a duty from 0 to 1.
  float update(float target, float meas, float dt);

 private:
  PidConfig cfg_;
  float integral_;
  float meas_f_;
  bool have_;
};

}  // namespace tokos
