#ifdef ARDUINO
#include <avr/pgmspace.h>
#endif
#include "thermal_controller.h"

namespace tokos {

static bool bad(float v) { return v != v; }

ThermalController::ThermalController(const ThermalConfig& cfg)
    : cfg_(cfg),
      pid_hot_(cfg.hotend_pid),
      pid_bed_(cfg.bed_pid),
      watch_hot_{false, 0, 0.0f},
      watch_bed_{false, 0, 0.0f},
      halt_(HALT_NONE),
      hotend_target_(0.0f),
      bed_target_(0.0f),
      fan_cmd_(0.0f),
      hotend_duty_(0.0f),
      bed_duty_(0.0f),
      fan_pwm_(0.0f),
      hotend_c_(25.0f),
      bed_c_(25.0f),
      fan_rpm_(0.0f),
      fan_trim_(0.0f),
      acc_s_(0.0f),
      last_reading_ms_(0),
      have_reading_(false),
      waiting_(false),
      waiting_since_ms_(0) {}

const char* ThermalController::halt_text() const {
#ifdef ARDUINO
  static char buf[36];
  PGM_P p = PSTR("");
  switch (halt_) {
    case HALT_THERMISTOR: p = PSTR("Thermistor invalid (open circuit)"); break;
    case HALT_MAXTEMP_HOTEND: p = PSTR("MAXTEMP triggered (hotend)"); break;
    case HALT_MAXTEMP_BED: p = PSTR("MAXTEMP triggered (bed)"); break;
    case HALT_HEATING_HOTEND: p = PSTR("Heating failed (hotend)"); break;
    case HALT_HEATING_BED: p = PSTR("Heating failed (bed)"); break;
    case HALT_SENSOR_TIMEOUT: p = PSTR("Sensor frames stopped"); break;
    case HALT_ESTOP: p = PSTR("Emergency stop (M112)"); break;
    default: break;
  }
  strcpy_P(buf, p);
  return buf;
#else
  switch (halt_) {
    case HALT_THERMISTOR: return "Thermistor invalid (open circuit)";
    case HALT_MAXTEMP_HOTEND: return "MAXTEMP triggered (hotend)";
    case HALT_MAXTEMP_BED: return "MAXTEMP triggered (bed)";
    case HALT_HEATING_HOTEND: return "Heating failed (hotend)";
    case HALT_HEATING_BED: return "Heating failed (bed)";
    case HALT_SENSOR_TIMEOUT: return "Sensor frames stopped";
    case HALT_ESTOP: return "Emergency stop (M112)";
    default: return "";
  }
#endif
}

void ThermalController::halt(HaltReason r) {
  if (halt_ != HALT_NONE) return;
  halt_ = r;
  hotend_duty_ = 0.0f;
  bed_duty_ = 0.0f;
  fan_pwm_ = 0.0f;
  hotend_target_ = 0.0f;
  bed_target_ = 0.0f;
  watch_hot_.active = false;
  watch_bed_.active = false;
  pid_hot_.reset();
  pid_bed_.reset();
}

bool ThermalController::clear_halt() {
  if (halt_ == HALT_NONE) return true;
  halt_ = HALT_NONE;
  have_reading_ = false;
  waiting_ = false;
  acc_s_ = 0.0f;
  fan_trim_ = 0.0f;
  return true;
}

void ThermalController::check_timeout(uint32_t now_ms) {
  if (halt_ != HALT_NONE) return;
  const int32_t limit = (int32_t)cfg_.sensor_timeout_ms;
  if (have_reading_) {
    if ((int32_t)(now_ms - last_reading_ms_) > limit) halt(HALT_SENSOR_TIMEOUT);
    return;
  }
  // No frame yet. Stay quiet unless a heater was asked to heat, then give the laptop 2 seconds.
  if (hotend_target_ <= 0.0f && bed_target_ <= 0.0f) {
    waiting_ = false;
    return;
  }
  if (!waiting_) {
    waiting_ = true;
    waiting_since_ms_ = now_ms;
  } else if ((int32_t)(now_ms - waiting_since_ms_) > limit) {
    halt(HALT_SENSOR_TIMEOUT);
  }
}

void ThermalController::on_reading(uint32_t now_ms, const Reading& r) {
  if (halt_ != HALT_NONE) return;

  if (bad(r.hotend_c) || bad(r.bed_c)) {
    halt(HALT_THERMISTOR);
    return;
  }
  if (r.hotend_c >= cfg_.hotend_max_c) {
    halt(HALT_MAXTEMP_HOTEND);
    return;
  }
  if (r.bed_c >= cfg_.bed_max_c) {
    halt(HALT_MAXTEMP_BED);
    return;
  }

  float dt = 0.05f;
  if (have_reading_) {
    dt = (float)(uint32_t)(now_ms - last_reading_ms_) / 1000.0f;
    if (dt > 0.5f) dt = 0.5f;
  }
  have_reading_ = true;
  waiting_ = false;
  last_reading_ms_ = now_ms;
  hotend_c_ = r.hotend_c;
  bed_c_ = r.bed_c;
  fan_rpm_ = bad(r.fan_rpm) ? 0.0f : r.fan_rpm;

  acc_s_ += dt;
  if (acc_s_ >= cfg_.control_period_s) {
    control(acc_s_, now_ms);
    acc_s_ = 0.0f;
  }

  // Fan: feed forward with the command, then correct with the measured speed.
  if (fan_cmd_ <= 0.001f) {
    fan_trim_ = 0.0f;
    fan_pwm_ = 0.0f;
  } else {
    float expected = fan_cmd_ * cfg_.fan_rpm_max;
    fan_trim_ += cfg_.fan_trim_gain * ((expected - fan_rpm_) / cfg_.fan_rpm_max) * dt;
    if (fan_trim_ > cfg_.fan_trim_limit) fan_trim_ = cfg_.fan_trim_limit;
    if (fan_trim_ < -cfg_.fan_trim_limit) fan_trim_ = -cfg_.fan_trim_limit;
    float pwm = fan_cmd_ + fan_trim_;
    fan_pwm_ = pwm < 0.0f ? 0.0f : (pwm > 1.0f ? 1.0f : pwm);
  }
}

void ThermalController::control(float dt, uint32_t now_ms) {
  if (hotend_target_ <= 0.0f) {
    pid_hot_.reset();
    hotend_duty_ = 0.0f;
    watch_hot_.active = false;
  } else {
    hotend_duty_ = pid_hot_.update(hotend_target_, hotend_c_, dt);
    watch_heating(&watch_hot_, hotend_c_, hotend_target_, now_ms, HALT_HEATING_HOTEND);
    if (halt_ != HALT_NONE) return;
  }
  if (bed_target_ <= 0.0f) {
    pid_bed_.reset();
    bed_duty_ = 0.0f;
    watch_bed_.active = false;
  } else {
    bed_duty_ = pid_bed_.update(bed_target_, bed_c_, dt);
    watch_heating(&watch_bed_, bed_c_, bed_target_, now_ms, HALT_HEATING_BED);
  }
}

void ThermalController::watch_heating(Watch* w, float temp, float target, uint32_t now_ms, HaltReason reason) {
  if (temp >= target - cfg_.watch_increase_c) {
    w->active = false;
    return;
  }
  if (!w->active) {
    w->active = true;
    w->deadline_ms = now_ms + cfg_.watch_period_ms;
    w->start_temp = temp;
  } else if ((int32_t)(now_ms - w->deadline_ms) >= 0) {
    if (temp < w->start_temp + cfg_.watch_increase_c) {
      halt(reason);
    } else {
      w->deadline_ms = now_ms + cfg_.watch_period_ms;
      w->start_temp = temp;
    }
  }
}

}  // namespace tokos
