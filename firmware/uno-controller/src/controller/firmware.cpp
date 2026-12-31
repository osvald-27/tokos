#include "firmware.h"

#include <string.h>

#include "../communication/text.h"

// The UNO has only 2 KB of RAM. TXT() keeps each message in flash and copies it
// into one shared buffer just before it is used. Never hold two TXT() at once.
#ifdef __AVR__
#include <avr/pgmspace.h>
static char s_txt[72];
#define TXT(s) strcpy_P(s_txt, PSTR(s))
#else
#define TXT(s) (s)
#endif

namespace tokos {

// One shared parse result, kept off the stack. The loop handles one line at a time.
static ParsedLine s_parsed;

static const float kHomingFeed = 30.0f;
static const float kDefaultFeed = 50.0f;
static const float kMaxFeed = 150.0f;

static bool is_code_ci(const char* s, const char* code) {
  while (*code) {
    char a = *s++, b = *code++;
    if (a >= 'a' && a <= 'z') a = (char)(a - 32);
    if (a != b) return false;
  }
  return *s == '\0' || *s == ' ' || *s == '\t';
}

Firmware::Firmware(const FirmwareIo& io)
    : io_(io), relative_(false), halt_announced_(false), last_poll_ms_(0), last_busy_ms_(0), last_pos_{-1.0f, -1.0f, -1.0f}, started_(false) {
  for (int i = 0; i < 2; i++) {
    ch_[i].len = 0;
    ch_[i].overflow = false;
    ch_[i].qcount = 0;
    ch_[i].last_line_no = 0;
    ch_[i].line[0] = '\0';
  }
  deferred_.kind = kNone;
  deferred_.owner = kConsole;
}

void Firmware::reply(ChannelId id, const char* text) {
  char buf[72];
  size_t n = append_str(buf, sizeof(buf), 0, text);
  append_str(buf, sizeof(buf), n, TXT("\n"));
  if (id == kConsole) io_.write_console(io_.ctx, buf);
  else io_.write_esp(io_.ctx, buf);
}

__attribute__((noinline)) void Firmware::resend(ChannelId id, const char* why) {
  char buf[76] = "Error:";
  size_t n = 6;
  n = append_str(buf, sizeof(buf), n, why);
  n = append_str(buf, sizeof(buf), n, TXT(", Last Line: "));
  n = append_int(buf, sizeof(buf), n, ch_[id].last_line_no);
  reply(id, buf);
  n = append_str(buf, sizeof(buf), 0, TXT("Resend: "));
  append_int(buf, sizeof(buf), n, ch_[id].last_line_no + 1);
  reply(id, buf);
  reply(id, TXT("ok"));
}

void Firmware::on_byte(ChannelId id, char c) {
  Channel& ch = ch_[id];
  if (c == '\r') return;
  if (c == '\n') {
    bool drop = ch.overflow;
    ch.overflow = false;
    ch.line[ch.len] = '\0';
    uint8_t n = ch.len;
    ch.len = 0;
    if (!drop && n > 0) on_line(id, ch.line);
    return;
  }
  if (ch.len + 1 < kLineMax) ch.line[ch.len++] = c;
  else ch.overflow = true;
}

void Firmware::on_line(ChannelId id, const char* line) {
  // Ignore echoed UNO replies (TXT("ok"), TXT("echo:"), TXT("Error:"), TXT("A "), fragments) on damaged/looped RX lines.
  // Valid inbound frames/commands always begin with S (sensor), G/M (G-code), or N (line-numbered G-code).
  if (id == kConsole) {
    SensorFrame f;
    FrameResult r = parse_sensor_frame(line, &f);
    if (r == FrameResult::Ok) {
      handle_sensor(f);
      return;
    }
    if (r != FrameResult::NotSensor) {
      io_.write_console(io_.ctx, TXT("# bad frame\n"));
      return;
    }
  }
  ParsedLine& p = s_parsed;
  if (!parse_command_line(line, &p)) return;
  if (is_code_ci(p.command, TXT("M112"))) {
    do_halt(HALT_ESTOP);
    return;
  }
  bool immediate = (id == kConsole) && (is_code_ci(p.command, TXT("M105")) ||
                                        is_code_ci(p.command, TXT("M114")) ||
                                        is_code_ci(p.command, TXT("M115")) ||
                                        is_code_ci(p.command, TXT("M410")));
  Channel& ch = ch_[id];
  // Stop must work while the printer is heating, so it never waits in the queue.
  if (is_code_ci(p.command, TXT("M410"))) {
    deferred_.kind = kNone;
    ch.qcount = 0;
    motion_.quickstop();
    reply(id, TXT("ok"));
    return;
  }
  if (!immediate && (deferred_.kind != kNone || ch.qcount > 0)) {
    if (ch.qcount >= kQueueDepth || strlen(line) >= kQueueLine) {
      reply(id, TXT("Error:RX overflow, line dropped"));
      return;
    }
    strcpy(ch.queue[ch.qcount++], line);
    return;
  }
  execute(id, line);
}

void Firmware::handle_sensor(const SensorFrame& f) {
  Reading r = {f.hotend_c, f.bed_c, f.fan_rpm, f.ambient_c};
  thermal_.on_reading(io_.millis(io_.ctx), r);
  announce_halt();
  apply_outputs();
  char buf[72];
  size_t n = build_output_frame(buf, sizeof(buf), f.seq, thermal_.hotend_duty(), thermal_.bed_duty(),
                                thermal_.fan_pwm(), thermal_.halted() ? 'H' : 'R');
  append_str(buf, sizeof(buf), n, TXT("\n"));
  io_.write_console(io_.ctx, buf);
}

void Firmware::apply_outputs() {
  io_.set_outputs(io_.ctx, thermal_.hotend_duty(), thermal_.bed_duty(), thermal_.fan_pwm());
}

void Firmware::feed_sensors(float hotend_c, float bed_c, float fan_rpm, float ambient_c) {
  Reading r = {hotend_c, bed_c, fan_rpm, ambient_c};
  thermal_.on_reading(io_.millis(io_.ctx), r);
  announce_halt();
  apply_outputs();
}

void Firmware::notify_position_if_changed() {
  if (!io_.on_position) return;
  const float* p = motion_.position();
  float dx = p[0] - last_pos_[0];
  float dy = p[1] - last_pos_[1];
  float dz = p[2] - last_pos_[2];
  if (dx < 0.0f) dx = -dx;
  if (dy < 0.0f) dy = -dy;
  if (dz < 0.0f) dz = -dz;
  if (dx > 0.05f || dy > 0.05f || dz > 0.05f) {
    last_pos_[0] = p[0];
    last_pos_[1] = p[1];
    last_pos_[2] = p[2];
    io_.on_position(io_.ctx, p[0], p[1], p[2]);
  }
}

void Firmware::do_halt(HaltReason r) {
  thermal_.halt(r);
  apply_outputs();
  announce_halt();
}

__attribute__((noinline)) void Firmware::announce_halt() {
  if (!thermal_.halted() || halt_announced_) return;
  halt_announced_ = true;
  deferred_.kind = kNone;
  motion_.quickstop();
  for (int i = 0; i < 2; i++) {
    ch_[i].qcount = 0;
    char buf[64];
    size_t n = append_str(buf, sizeof(buf), 0, TXT("Error:"));
    append_str(buf, sizeof(buf), n, thermal_.halt_text());
    reply((ChannelId)i, buf);
    reply((ChannelId)i, TXT("Error:Printer halted. kill() called!"));
  }
}

void Firmware::execute(ChannelId id, const char* line) {
  {
    ParsedLine& p = s_parsed;
    if (!parse_command_line(line, &p)) return;
    Channel& ch = ch_[id];
    bool is_m999 = is_code_ci(p.command, TXT("M999"));
    if (thermal_.halted() && !is_m999) {
      reply(id, TXT("Error:Printer halted. kill() called!"));
      return;
    }
    if (p.has_line_no && !p.has_checksum) {
      resend(id, TXT("No Checksum with line number"));
      return;
    }
    if (p.has_checksum && !p.checksum_ok) {
      resend(id, TXT("checksum mismatch"));
      return;
    }
    if (p.has_line_no && !is_code_ci(p.command, TXT("M110"))) {
      if (p.line_no != ch.last_line_no + 1) {
        resend(id, TXT("Line Number is not Last Line Number+1"));
        return;
      }
      ch.last_line_no = p.line_no;
    }
  }
  dispatch(id, s_parsed.command);
}

__attribute__((noinline)) void Firmware::temp_line(char* buf, size_t cap) {
  size_t n = append_str(buf, cap, 0, TXT("T:"));
  n = append_fixed(buf, cap, n, thermal_.hotend_c(), 1);
  n = append_str(buf, cap, n, TXT(" /"));
  n = append_fixed(buf, cap, n, thermal_.hotend_target(), 1);
  n = append_str(buf, cap, n, TXT(" B:"));
  n = append_fixed(buf, cap, n, thermal_.bed_c(), 1);
  n = append_str(buf, cap, n, TXT(" /"));
  n = append_fixed(buf, cap, n, thermal_.bed_target(), 1);
  n = append_str(buf, cap, n, TXT(" @:"));
  n = append_int(buf, cap, n, (long)(thermal_.hotend_duty() * 127.0f));
  n = append_str(buf, cap, n, TXT(" B@:"));
  append_int(buf, cap, n, (long)(thermal_.bed_duty() * 127.0f));
}

__attribute__((noinline)) void Firmware::dispatch(ChannelId id, const char* cmd) {
  // split into the code and letter parameters
  char code[8];
  size_t ci = 0;
  const char* p = cmd;
  while (*p && *p != ' ' && ci + 1 < sizeof(code)) {
    char c = *p++;
    code[ci++] = (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
  }
  code[ci] = '\0';
  float val[7] = {0};
  uint8_t has = 0;
  auto param_idx = [](char c) -> int8_t {
    switch (c) {
      case 'X': return 0; case 'Y': return 1; case 'Z': return 2; case 'E': return 3;
      case 'F': return 4; case 'S': return 5; case 'N': return 6; default: return -1;
    }
  };
  while (*p) {
    while (*p == ' ') p++;
    if (!*p) break;
    char letter = *p;
    if (letter >= 'a' && letter <= 'z') letter = (char)(letter - 32);
    char tok[16];
    size_t ti = 0;
    const char* q = p + 1;
    while (*q && *q != ' ' && ti + 1 < sizeof(tok)) tok[ti++] = *q++;
    tok[ti] = '\0';
    float v;
    int8_t idx = param_idx(letter);
    if (idx >= 0 && parse_float(tok, &v)) {
      val[idx] = v;
      has |= (uint8_t)(1U << idx);
    }
    p = q;
    while (*p && *p != ' ') p++;
  }
#define HAS(L) (param_idx(L) >= 0 && ((has >> param_idx(L)) & 1U))
#define VAL(L) (val[param_idx(L)])

  if (!strcmp(code, TXT("G0")) || !strcmp(code, TXT("G1"))) {
    Move m;
    const float* base = motion_.planned();
    const char axes[4] = {'X', 'Y', 'Z', 'E'};
    for (int i = 0; i < 4; i++) {
      m.target[i] = base[i];
      if (HAS(axes[i])) m.target[i] = relative_ ? base[i] + VAL(axes[i]) : VAL(axes[i]);
    }
    m.feed_mm_s = kDefaultFeed;
    if (HAS('F')) {
      float f = VAL('F') / 60.0f;
      m.feed_mm_s = f < 0.1f ? 0.1f : (f > kMaxFeed ? kMaxFeed : f);
    }
    if (motion_.queue_full()) {
      deferred_.kind = kPlannerSlot;
      deferred_.owner = id;
      deferred_.pending = m;
      last_busy_ms_ = io_.millis(io_.ctx);
    } else {
      motion_.enqueue(m);
      reply(id, TXT("ok"));
    }
  } else if (!strcmp(code, TXT("G28"))) {
    Move m;
    m.target[0] = m.target[1] = m.target[2] = 0.0f;
    m.target[3] = motion_.planned()[3];
    m.feed_mm_s = kHomingFeed;
    motion_.enqueue_force(m);
    deferred_.kind = kPlannerIdle;
    deferred_.owner = id;
    last_busy_ms_ = io_.millis(io_.ctx);
  } else if (!strcmp(code, TXT("G90"))) {
    relative_ = false;
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("G91"))) {
    relative_ = true;
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("G92"))) {
    float pos[4] = {motion_.position()[0], motion_.position()[1], motion_.position()[2], motion_.position()[3]};
    const char axes[4] = {'X', 'Y', 'Z', 'E'};
    for (int i = 0; i < 4; i++)
      if (HAS(axes[i])) pos[i] = VAL(axes[i]);
    motion_.set_position(pos);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M104"))) {
    thermal_.set_hotend_target(HAS('S') ? VAL('S') : 0.0f);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M140"))) {
    thermal_.set_bed_target(HAS('S') ? VAL('S') : 0.0f);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M109"))) {
    thermal_.set_hotend_target(HAS('S') ? VAL('S') : 0.0f);
    deferred_.kind = kHeatHotend;
    deferred_.owner = id;
    last_busy_ms_ = io_.millis(io_.ctx);
  } else if (!strcmp(code, TXT("M190"))) {
    thermal_.set_bed_target(HAS('S') ? VAL('S') : 0.0f);
    deferred_.kind = kHeatBed;
    deferred_.owner = id;
    last_busy_ms_ = io_.millis(io_.ctx);
  } else if (!strcmp(code, TXT("M105"))) {
    static char buf[68];
    size_t n = append_str(buf, sizeof(buf), 0, TXT("ok T:"));
    n = append_fixed(buf, sizeof(buf), n, thermal_.hotend_c(), 1);
    n = append_str(buf, sizeof(buf), n, TXT(" /"));
    n = append_fixed(buf, sizeof(buf), n, thermal_.hotend_target(), 1);
    n = append_str(buf, sizeof(buf), n, TXT(" B:"));
    n = append_fixed(buf, sizeof(buf), n, thermal_.bed_c(), 1);
    n = append_str(buf, sizeof(buf), n, TXT(" /"));
    n = append_fixed(buf, sizeof(buf), n, thermal_.bed_target(), 1);
    n = append_str(buf, sizeof(buf), n, TXT(" @:"));
    n = append_int(buf, sizeof(buf), n, (long)(thermal_.hotend_duty() * 127.0f));
    n = append_str(buf, sizeof(buf), n, TXT(" B@:"));
    n = append_int(buf, sizeof(buf), n, (long)(thermal_.bed_duty() * 127.0f));
    n = append_str(buf, sizeof(buf), n, TXT(" F:"));
    n = append_int(buf, sizeof(buf), n, (long)(thermal_.fan_rpm() + 0.5f));
    n = append_str(buf, sizeof(buf), n, TXT(" /"));
    n = append_int(buf, sizeof(buf), n, (long)(thermal_.fan_target_rpm() + 0.5f));
    append_str(buf, sizeof(buf), n, thermal_.halted() ? TXT(" S:H") : TXT(" S:R"));
    reply(id, buf);
  } else if (!strcmp(code, TXT("M106"))) {
    thermal_.set_fan_command((HAS('S') ? VAL('S') : 255.0f) / 255.0f);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M107"))) {
    thermal_.set_fan_command(0.0f);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M114"))) {
    char buf[80];
    const float* ps = motion_.position();
    size_t n = append_str(buf, sizeof(buf), 0, TXT("X:"));
    n = append_fixed(buf, sizeof(buf), n, ps[0], 2);
    n = append_str(buf, sizeof(buf), n, TXT(" Y:"));
    n = append_fixed(buf, sizeof(buf), n, ps[1], 2);
    n = append_str(buf, sizeof(buf), n, TXT(" Z:"));
    n = append_fixed(buf, sizeof(buf), n, ps[2], 2);
    n = append_str(buf, sizeof(buf), n, TXT(" E:"));
    append_fixed(buf, sizeof(buf), n, ps[3], 2);
    reply(id, buf);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M115"))) {
    reply(id, TXT("FIRMWARE_NAME:TokosUno 0.1 PROTOCOL_VERSION:1.0 EXTRUDER_COUNT:1"));
    reply(id, TXT("Cap:LINE_NUMBERS:1"));
    reply(id, TXT("Cap:CHECKSUM:1"));
    reply(id, TXT("Cap:TEMP_REPORT:1"));
    reply(id, TXT("Cap:POS_REPORT:1"));
    reply(id, TXT("Cap:FAN_RPM_REPORT:1"));
    reply(id, TXT("Cap:CANCEL:1"));
    char buf[32];
    size_t n = append_str(buf, sizeof(buf), 0, TXT("Cap:PLANNER_DEPTH:"));
    append_int(buf, sizeof(buf), n, VirtualMotion::kDepth);
    reply(id, buf);
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M110"))) {
    if (HAS('N')) ch_[id].last_line_no = (long)VAL('N');
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M400"))) {
    deferred_.kind = kPlannerIdle;
    deferred_.owner = id;
    last_busy_ms_ = io_.millis(io_.ctx);
  } else if (!strcmp(code, TXT("M410"))) {
    motion_.quickstop();
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M84"))) {
    reply(id, TXT("ok"));
  } else if (!strcmp(code, TXT("M999"))) {
    thermal_.clear_halt();
    halt_announced_ = false;
    reply(id, TXT("ok"));
  } else {
    char buf[80];
    size_t n = append_str(buf, sizeof(buf), 0, TXT("echo:Unknown command: \""));
    n = append_str(buf, sizeof(buf), n, cmd);
    append_str(buf, sizeof(buf), n, TXT("\""));
    reply(id, buf);
    reply(id, TXT("ok"));
  }
#undef HAS
#undef VAL
}

__attribute__((noinline)) void Firmware::check_deferred(uint32_t now) {
  if (deferred_.kind == kNone) return;
  bool done = false;
  switch (deferred_.kind) {
    case kHeatHotend: done = thermal_.hotend_reached(); break;
    case kHeatBed: done = thermal_.bed_reached(); break;
    case kPlannerIdle: done = motion_.idle(); break;
    case kPlannerSlot:
      if (!motion_.queue_full()) {
        motion_.enqueue(deferred_.pending);
        done = true;
      }
      break;
    default: break;
  }
  if (done) {
    ChannelId owner = deferred_.owner;
    deferred_.kind = kNone;
    reply(owner, TXT("ok"));
    return;
  }
  if ((uint32_t)(now - last_busy_ms_) >= 1000UL) {
    last_busy_ms_ = now;
    if (deferred_.kind == kHeatHotend || deferred_.kind == kHeatBed) {
      char buf[96];
      temp_line(buf, sizeof(buf));
      reply(deferred_.owner, buf);
    } else {
      reply(deferred_.owner, TXT("echo:busy: processing"));
    }
  }
}

__attribute__((noinline)) void Firmware::service_queues() {
  for (uint8_t guard = 0; guard < 8 && deferred_.kind == kNone; guard++) {
    bool ran = false;
    for (uint8_t i = 0; i < 2 && deferred_.kind == kNone; i++) {
      Channel& ch = ch_[i];
      if (ch.qcount == 0) continue;
      char line[kQueueLine];
      strcpy(line, ch.queue[0]);
      for (uint8_t k = 1; k < ch.qcount; k++) strcpy(ch.queue[k - 1], ch.queue[k]);
      ch.qcount--;
      execute((ChannelId)i, line);
      ran = true;
    }
    if (!ran) break;
  }
}

void Firmware::poll() {
  uint32_t now = io_.millis(io_.ctx);
  if (!started_) {
    started_ = true;
    last_poll_ms_ = now;
    last_busy_ms_ = now;
    apply_outputs();
    return;
  }
  float dt = (float)(uint32_t)(now - last_poll_ms_) / 1000.0f;
  last_poll_ms_ = now;
  if (dt > 0.5f) dt = 0.5f;
  if (!thermal_.halted()) {
    motion_.advance(dt);
    notify_position_if_changed();
  }
  thermal_.check_timeout(now);
  if (thermal_.halted()) {
    announce_halt();
    apply_outputs();
  } else {
    check_deferred(now);
    service_queues();
  }
}

}  // namespace tokos
