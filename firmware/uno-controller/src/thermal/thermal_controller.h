#pragma once
// Heater and fan control with safety halts.
// The numbers in ThermalConfig are SIMULATION DEFAULTS tuned against the plant model in
// simulation/ros2_ws/src/printer_plant. They are not safe values for a real printer.
#include <stdint.h>

#include "pid.h"

namespace tokos {

enum HaltReason : uint8_t {
  HALT_NONE = 0,
  HALT_THERMISTOR,
  HALT_MAXTEMP_HOTEND,
  HALT_MAXTEMP_BED,
  HALT_HEATING_HOTEND,
  HALT_HEATING_BED,
  HALT_SENSOR_TIMEOUT,
  HALT_ESTOP
};

struct ThermalConfig {
  PidConfig hotend_pid;
  PidConfig bed_pid;
  float hotend_max_c;
  float bed_max_c;
  float window_c;
  float control_period_s;
  uint32_t watch_period_ms;
  float watch_increase_c;
  uint32_t sensor_timeout_ms;
  float fan_rpm_max;
  float fan_trim_gain;
  float fan_trim_limit;

  ThermalConfig()
      : hotend_pid{0.05f, 0.004f, 0.6f, 15.0f, 1.0f},
        bed_pid{0.10f, 0.0005f, 2.0f, 15.0f, 3.0f},
        hotend_max_c(275.0f),
        bed_max_c(120.0f),
        window_c(2.0f),
        control_period_s(0.1f),
        watch_period_ms(40000UL),
        watch_increase_c(4.0f),
        sensor_timeout_ms(2000UL),
        fan_rpm_max(5000.0f),
        fan_trim_gain(0.5f),
        fan_trim_limit(0.3f) {}
};

struct Reading {
  float hotend_c;
  float bed_c;
  float fan_rpm;
  float ambient_c;
};

class ThermalController {
 public:
  explicit ThermalController(const ThermalConfig& cfg = ThermalConfig());

  void set_hotend_target(float c) { hotend_target_ = c; }
  void set_bed_target(float c) { bed_target_ = c; }
  void set_fan_command(float f) { fan_cmd_ = f < 0.0f ? 0.0f : (f > 1.0f ? 1.0f : f); }

  // A new sensor reading arrived. NaN means a broken sensor.
  void on_reading(uint32_t now_ms, const Reading& r);
  // Call often. Halts when sensor frames stop while the controller is armed.
  void check_timeout(uint32_t now_ms);

  void halt(HaltReason r);
  bool clear_halt();  // M999

  bool halted() const { return halt_ != HALT_NONE; }
  HaltReason halt_reason() const { return halt_; }
  const char* halt_text() const;

  float hotend_target() const { return hotend_target_; }
  float bed_target() const { return bed_target_; }
  float fan_command() const { return fan_cmd_; }
  float hotend_duty() const { return hotend_duty_; }
  float bed_duty() const { return bed_duty_; }
  float fan_pwm() const { return fan_pwm_; }
  float hotend_c() const { return hotend_c_; }
  float bed_c() const { return bed_c_; }
  float fan_rpm() const { return fan_rpm_; }
  float fan_target_rpm() const { return fan_cmd_ * cfg_.fan_rpm_max; }
  bool hotend_reached() const { return hotend_target_ <= 0.0f || hotend_c_ >= hotend_target_ - cfg_.window_c; }
  bool bed_reached() const { return bed_target_ <= 0.0f || bed_c_ >= bed_target_ - cfg_.window_c; }

 private:
  struct Watch {
    bool active;
    uint32_t deadline_ms;
    float start_temp;
  };
  void control(float dt, uint32_t now_ms);
  void watch_heating(Watch* w, float temp, float target, uint32_t now_ms, HaltReason reason);

  ThermalConfig cfg_;
  Pid pid_hot_;
  Pid pid_bed_;
  Watch watch_hot_;
  Watch watch_bed_;
  HaltReason halt_;
  float hotend_target_, bed_target_, fan_cmd_;
  float hotend_duty_, bed_duty_, fan_pwm_;
  float hotend_c_, bed_c_, fan_rpm_;
  float fan_trim_;
  float acc_s_;
  uint32_t last_reading_ms_;
  bool have_reading_;
  bool waiting_;
  uint32_t waiting_since_ms_;
};

}  // namespace tokos
