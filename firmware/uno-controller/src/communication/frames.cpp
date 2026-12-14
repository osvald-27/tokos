#include "frames.h"

#include <stdlib.h>
#include <string.h>

#include "text.h"

namespace tokos {

FrameResult parse_sensor_frame(const char* line, SensorFrame* out) {
  if (line[0] != 'S' || line[1] != ' ') return FrameResult::NotSensor;
  const char* star = strrchr(line, '*');
  if (!star) return FrameResult::BadChecksum;
  char* end = nullptr;
  long given = strtol(star + 1, &end, 10);
  if (end == star + 1 || (*end != '\0' && *end != '\r' && *end != '\n')) return FrameResult::BadChecksum;
  if ((uint8_t)given != xor_checksum(line, (size_t)(star - line)) || given < 0 || given > 255)
    return FrameResult::BadChecksum;

  char body[72];
  size_t n = (size_t)(star - line);
  if (n >= sizeof(body)) return FrameResult::BadShape;
  memcpy(body, line, n);
  body[n] = '\0';

  char* tok[7];
  int count = 0;
  char* p = body;
  while (*p && count < 7) {
    while (*p == ' ') p++;
    if (!*p) break;
    tok[count++] = p;
    while (*p && *p != ' ') p++;
    if (*p) *p++ = '\0';
  }
  if (count != 6) return FrameResult::BadShape;

  char* seq_end = nullptr;
  unsigned long seq = strtoul(tok[1], &seq_end, 10);
  if (seq_end == tok[1] || *seq_end != '\0') return FrameResult::BadShape;
  SensorFrame f;
  f.seq = (uint32_t)seq;
  if (!parse_float(tok[2], &f.hotend_c) || !parse_float(tok[3], &f.bed_c) ||
      !parse_float(tok[4], &f.fan_rpm) || !parse_float(tok[5], &f.ambient_c))
    return FrameResult::BadShape;
  *out = f;
  return FrameResult::Ok;
}

size_t build_output_frame(char* buf, size_t cap, uint32_t seq, float hotend_duty, float bed_duty,
                          float fan_pwm, char state) {
  size_t len = 0;
  len = append_str(buf, cap, len, "A ");
  len = append_int(buf, cap, len, (long)seq);
  len = append_str(buf, cap, len, " ");
  len = append_fixed(buf, cap, len, hotend_duty, 3);
  len = append_str(buf, cap, len, " ");
  len = append_fixed(buf, cap, len, bed_duty, 3);
  len = append_str(buf, cap, len, " ");
  len = append_fixed(buf, cap, len, fan_pwm, 3);
  len = append_str(buf, cap, len, " ");
  char s[2] = {state, '\0'};
  len = append_str(buf, cap, len, s);
  uint8_t cs = xor_checksum(buf, len);
  len = append_str(buf, cap, len, "*");
  len = append_int(buf, cap, len, (long)cs);
  return len;
}

bool parse_command_line(const char* raw, ParsedLine* out) {
  out->has_line_no = false;
  out->line_no = 0;
  out->has_checksum = false;
  out->checksum_ok = false;
  out->command[0] = '\0';

  char text[96];
  size_t n = 0;
  while (raw[n] && raw[n] != '\r' && raw[n] != '\n' && raw[n] != ';' && n + 1 < sizeof(text)) {
    text[n] = raw[n];
    n++;
  }
  text[n] = '\0';

  char* star = strrchr(text, '*');
  size_t body_len = n;
  if (star) {
    body_len = (size_t)(star - text);
    char* end = nullptr;
    long given = strtol(star + 1, &end, 10);
    out->has_checksum = true;
    out->checksum_ok = (end != star + 1) && (given >= 0) && (given <= 255) &&
                       ((uint8_t)given == xor_checksum(text, body_len));
    text[body_len] = '\0';
  }

  char* p = text;
  while (*p == ' ') p++;
  if ((*p == 'N' || *p == 'n') && p[1] >= '0' && p[1] <= '9') {
    char* end = nullptr;
    out->line_no = strtol(p + 1, &end, 10);
    out->has_line_no = true;
    p = end;
    while (*p == ' ') p++;
  }
  size_t len = strlen(p);
  while (len > 0 && p[len - 1] == ' ') len--;
  if (len >= kCommandMax) len = kCommandMax - 1;
  memcpy(out->command, p, len);
  out->command[len] = '\0';
  return len > 0 || out->has_line_no;
}

}  // namespace tokos
