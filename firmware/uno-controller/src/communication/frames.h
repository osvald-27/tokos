#pragma once
// The plant link frames (see contracts/protocols/pc-uno/plant-link.md) and the
// numbered command lines (see contracts/protocols/esp32-uno/uno-line-protocol.md).
#include <stddef.h>
#include <stdint.h>

namespace tokos {

struct SensorFrame {
  uint32_t seq;
  float hotend_c;
  float bed_c;
  float fan_rpm;
  float ambient_c;
};

enum class FrameResult : uint8_t { Ok, NotSensor, BadChecksum, BadShape };

// Parses "S <seq> <hotend> <bed> <rpm> <ambient>*<checksum>". A value may be the word nan.
FrameResult parse_sensor_frame(const char* line, SensorFrame* out);

// Builds "A <seq> <hotend_duty> <bed_duty> <fan_pwm> <state>*<checksum>" without a newline.
size_t build_output_frame(char* buf, size_t cap, uint32_t seq, float hotend_duty, float bed_duty,
                          float fan_pwm, char state);

constexpr size_t kCommandMax = 48;

struct ParsedLine {
  bool has_line_no;
  long line_no;
  bool has_checksum;
  bool checksum_ok;
  char command[kCommandMax];
};

// Handles N<number>, *<checksum> and ; comments. Returns false only for an empty line.
bool parse_command_line(const char* raw, ParsedLine* out);

}  // namespace tokos
