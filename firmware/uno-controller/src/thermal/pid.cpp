#include "pid.h"

namespace tokos {

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

float Pid::update(float target, float meas, float dt) {
  if (!have_) {
    meas_f_ = meas;
    have_ = true;
  }
  float prev = meas_f_;
  meas_f_ += (dt / (cfg_.tau_s + dt)) * (meas - meas_f_);
  float slope = dt > 0.0f ? (meas_f_ - prev) / dt : 0.0f;
  float err = target - meas_f_;
  float abs_err = err < 0.0f ? -err : err;
  if (abs_err < cfg_.i_zone_c) {
    integral_ = clamp01(integral_ + cfg_.ki * err * dt);
  } else {
    integral_ = 0.0f;
  }
  return clamp01(cfg_.kp * err + integral_ - cfg_.kd * slope);
}

}  // namespace tokos
