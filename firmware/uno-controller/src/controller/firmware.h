#pragma once
// The whole firmware logic with no Arduino code in it, so it can be tested on a normal computer.
// Two channels talk to it:
//   console: the USB cable. Sensor frames come in here and output frames go out here.
//            Any other line is treated as a command, which helps when the ESP32 is not connected.
//   esp:     the software serial link to the ESP32. Commands only.
#include <stddef.h>
#include <stdint.h>

#include "../communication/frames.h"
#include "../motion/virtual_motion.h"
#include "../thermal/thermal_controller.h"

namespace tokos {

struct FirmwareIo {
  void* ctx;
  uint32_t (*millis)(void* ctx);
  void (*write_console)(void* ctx, const char* text);  // text already ends with a newline
  void (*write_esp)(void* ctx, const char* text);
  void (*set_outputs)(void* ctx, float hotend_duty, float bed_duty, float fan_pwm);
  void (*on_position)(void* ctx, float x_mm, float y_mm, float z_mm);
};

class Firmware {
 public:
  explicit Firmware(const FirmwareIo& io);

  void on_console_byte(char c) { on_byte(kConsole, c); }
  void on_esp_byte(char c) { on_byte(kEsp, c); }
  void poll();  // call on every pass of loop()

  // Direct sensor injection helper for production ADC thermistors (no serial S-frame needed)
  void feed_sensors(float hotend_c, float bed_c, float fan_rpm, float ambient_c = 25.0f);

  const ThermalController& thermal() const { return thermal_; }
  const VirtualMotion& motion() const { return motion_; }

 private:
  enum ChannelId : uint8_t { kConsole = 0, kEsp = 1 };
  enum DeferKind : uint8_t { kNone = 0, kHeatHotend, kHeatBed, kPlannerIdle, kPlannerSlot };

  static const uint8_t kLineMax = 64;
  static const uint8_t kQueueLine = 48;
  static const uint8_t kQueueDepth = 2;

  struct Channel {
    char line[kLineMax];
    uint8_t len;
    bool overflow;
    char queue[kQueueDepth][kQueueLine];
    uint8_t qcount;
    long last_line_no;
  };
  struct Deferred {
    DeferKind kind;
    ChannelId owner;
    Move pending;
  };

  void on_byte(ChannelId id, char c);
  void on_line(ChannelId id, const char* line);
  void handle_sensor(const SensorFrame& f);
  void execute(ChannelId id, const char* line);
  void dispatch(ChannelId id, const char* cmd);
  void service_queues();
  void check_deferred(uint32_t now);
  void announce_halt();
  void do_halt(HaltReason r);
  void apply_outputs();
  void notify_position_if_changed();
  void reply(ChannelId id, const char* text);
  void resend(ChannelId id, const char* why);
  void temp_line(char* buf, size_t cap);

  FirmwareIo io_;
  ThermalController thermal_;
  VirtualMotion motion_;
  Channel ch_[2];
  Deferred deferred_;
  bool relative_;
  bool halt_announced_;
  uint32_t last_poll_ms_;
  uint32_t last_busy_ms_;
  float last_pos_[3];
  bool started_;
};

}  // namespace tokos
