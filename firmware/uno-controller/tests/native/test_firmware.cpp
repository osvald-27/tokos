// Tests for the UNO firmware logic. They run on a normal computer, no board needed.
// Build and run with tests/native/run_tests.sh
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "../../src/communication/frames.h"
#include "../../src/communication/text.h"
#include "../../src/controller/firmware.h"

using namespace tokos;

static int g_pass = 0, g_fail = 0;
#define CHECK(cond)                                                          \
  do {                                                                       \
    if (cond) g_pass++;                                                      \
    else {                                                                   \
      g_fail++;                                                              \
      printf("  FAILED line %d: %s\n", __LINE__, #cond);                     \
    }                                                                        \
  } while (0)
#define RUN(fn)                \
  do {                         \
    int before = g_fail;       \
    fn();                      \
    printf("%s %s\n", g_fail == before ? "PASS" : "FAIL", #fn); \
  } while (0)

// ---------- a plant like simulation/ros2_ws/src/printer_plant/models.py ----------
struct Zone {
  double temp = 25.0, amb = 25.0, C, k, P, dead, now = 0.0, duty = 0.0;
  bool fail = false, stuck = false;
  std::deque<std::pair<double, double>> hist;
  Zone(double c, double k_, double p, double d) : C(c), k(k_), P(p), dead(d) {}
  void step(double dt) {
    hist.push_back({now, duty});
    double target_t = now - dead;
    while (hist.size() > 1 && hist[1].first <= target_t) hist.pop_front();
    double eff = (hist.front().first <= target_t) ? hist.front().second : 0.0;
    if (stuck) eff = 1.0;
    else if (fail) eff = 0.0;
    double t_inf = amb + P * eff / k;
    temp = t_inf + (temp - t_inf) * exp(-k * dt / C);
    now += dt;
  }
};

struct Sensor {
  uint32_t s;
  bool open = false, shorted = false;
  explicit Sensor(uint32_t seed) : s(seed) {}
  double noise() {
    double sum = 0;
    for (int i = 0; i < 12; i++) {
      s = s * 1664525u + 1013904223u;
      sum += (s >> 8) / 16777216.0;
    }
    return (sum - 6.0) * 0.15;
  }
  double read(double truth) {
    if (open) return NAN;
    if (shorted) return 1000.0;
    return round((truth + noise()) / 0.25) * 0.25;
  }
};

struct Rig {
  uint32_t t_ms = 0;
  std::vector<std::string> console, esp;
  float hd = 0, bd = 0, fp = 0;
  Zone hot{12.0, 0.04, 40.0, 1.0}, bed{800.0, 1.2, 150.0, 3.0};
  double fan_rpm = 0, fan_pwm_seen = 0;
  bool fan_stalled = false, send_frames = true;
  Sensor sh{1}, sb{3};
  uint32_t seq = 0;
  FirmwareIo io;
  Firmware fw;

  static uint32_t s_millis(void* c) { return static_cast<Rig*>(c)->t_ms; }
  static void s_console(void* c, const char* t) { static_cast<Rig*>(c)->console.push_back(t); }
  static void s_esp(void* c, const char* t) { static_cast<Rig*>(c)->esp.push_back(t); }
  static void s_out(void* c, float h, float b, float f) {
    Rig* r = static_cast<Rig*>(c);
    r->hd = h;
    r->bd = b;
    r->fp = f;
  }
  Rig() : io{this, &Rig::s_millis, &Rig::s_console, &Rig::s_esp, &Rig::s_out, nullptr}, fw(io) { fw.poll(); }

  void send_console(const std::string& line) {
    for (char c : line) fw.on_console_byte(c);
    fw.on_console_byte('\n');
  }
  void send_esp(const std::string& line) {
    for (char c : line) fw.on_esp_byte(c);
    fw.on_esp_byte('\n');
  }
  void send_frame() {
    char body[96];
    double h = sh.read(hot.temp), b = sb.read(bed.temp);
    char hs[16], bs[16];
    if (h != h) strcpy(hs, "nan"); else snprintf(hs, sizeof hs, "%.2f", h);
    if (b != b) strcpy(bs, "nan"); else snprintf(bs, sizeof bs, "%.2f", b);
    snprintf(body, sizeof body, "S %u %s %s %.0f 25.00", (unsigned)seq++, hs, bs, fan_rpm);
    char full[112];
    snprintf(full, sizeof full, "%s*%d", body, (int)xor_checksum(body, strlen(body)));
    send_console(full);
  }
  // advance in 10 ms steps, a sensor frame every 50 ms like the bridge does
  void run(double seconds) {
    int steps = (int)(seconds * 100.0 + 0.5);
    for (int i = 0; i < steps; i++) {
      hot.duty = hd;
      bed.duty = bd;
      hot.step(0.01);
      bed.step(0.01);
      double target_rpm = fan_stalled ? 0.0 : (fp >= 0.2 ? fp * 5000.0 : 0.0);
      fan_rpm += (target_rpm - fan_rpm) * (1.0 - exp(-0.01 / 0.6));
      t_ms += 10;
      if (send_frames && (t_ms % 50) == 0) send_frame();
      fw.poll();
    }
  }
  bool run_until(bool (*pred)(Rig&), double limit_s) {
    int steps = (int)(limit_s * 100.0);
    for (int i = 0; i < steps; i++) {
      if (pred(*this)) return true;
      run(0.01);
    }
    return pred(*this);
  }
  int count_ok(const std::vector<std::string>& v) const {
    int n = 0;
    for (auto& s : v) if (s == "ok\n" || s.compare(0, 3, "ok ") == 0) n++;
    return n;
  }
  bool saw(const std::vector<std::string>& v, const char* part) const {
    for (auto& s : v) if (s.find(part) != std::string::npos) return true;
    return false;
  }
};

// ---------- text and frames ----------
static void test_text_helpers() {
  char b[32];
  size_t n = append_fixed(b, sizeof b, 0, 205.4f, 1);
  CHECK(std::string(b) == "205.4" && n == 5);
  append_fixed(b, sizeof b, 0, -1.234f, 2);
  CHECK(std::string(b) == "-1.23");
  append_fixed(b, sizeof b, 0, 0.0f, 3);
  CHECK(std::string(b) == "0.000");
  append_fixed(b, sizeof b, 0, 0.995f, 2);
  CHECK(std::string(b) == "1.00");
  append_fixed(b, sizeof b, 0, 0.0f / 0.0f, 2);
  CHECK(std::string(b) == "nan");
  append_int(b, sizeof b, 0, -42);
  CHECK(std::string(b) == "-42");
  char tiny[4];
  append_str(tiny, sizeof tiny, 0, "abcdefgh");
  CHECK(std::string(tiny) == "abc");
  float v;
  CHECK(parse_float("12.5", &v) && v == 12.5f);
  CHECK(parse_float("nan", &v) && v != v);
  CHECK(!parse_float("12x", &v));
}

static void test_frames_match_the_python_side() {
  const char* body = "S 41 205.40 60.10 3180 25.00";
  CHECK(xor_checksum(body, strlen(body)) == 97);
  SensorFrame f;
  CHECK(parse_sensor_frame("S 41 205.40 60.10 3180 25.00*97", &f) == FrameResult::Ok);
  CHECK(f.seq == 41 && fabsf(f.hotend_c - 205.4f) < 1e-3f && f.fan_rpm == 3180.0f);
  CHECK(parse_sensor_frame("S 41 205.40 60.10 3180 25.00*98", &f) == FrameResult::BadChecksum);
  CHECK(parse_sensor_frame("S 41 205.40 60.10 3180 25.00", &f) == FrameResult::BadChecksum);
  CHECK(parse_sensor_frame("M105", &f) == FrameResult::NotSensor);
  char nanbody[] = "S 7 nan 60.00 3000 25.00";
  char line[64];
  snprintf(line, sizeof line, "%s*%d", nanbody, (int)xor_checksum(nanbody, strlen(nanbody)));
  CHECK(parse_sensor_frame(line, &f) == FrameResult::Ok && f.hotend_c != f.hotend_c);
  char out[72];
  build_output_frame(out, sizeof out, 41, 0.35f, 0.8f, 0.6f, 'R');
  CHECK(std::string(out) == "A 41 0.350 0.800 0.600 R*16");
}

static void test_command_line_parser() {
  ParsedLine p;
  CHECK(parse_command_line("N5 M105*37", &p));
  CHECK(p.has_line_no && p.line_no == 5 && p.has_checksum && std::string(p.command) == "M105");
  CHECK(parse_command_line("G1 X10 ; move", &p) && !p.has_line_no && !p.has_checksum);
  CHECK(std::string(p.command) == "G1 X10");
  CHECK(!parse_command_line("   ", &p));
}

// ---------- control loop ----------
static void test_heats_to_target_with_small_overshoot() {
  Rig r;
  r.send_console("M104 S200");
  double max_t = 0;
  bool reached = false;
  for (int s = 0; s < 400; s++) {
    r.run(1.0);
    if (r.hot.temp > max_t) max_t = r.hot.temp;
    if (!reached && r.hot.temp >= 198.0) reached = true;
  }
  CHECK(!r.fw.thermal().halted());
  CHECK(reached);
  CHECK(max_t < 208.0);
  CHECK(r.hot.temp > 197.0 && r.hot.temp < 203.0);
}

static void test_bed_and_hotend_together_without_false_halt() {
  Rig r;
  r.send_console("M104 S200");
  r.send_console("M140 S60");
  r.run(500);
  CHECK(!r.fw.thermal().halted());
  CHECK(r.bed.temp > 58.0 && r.bed.temp < 63.5);
  CHECK(r.hot.temp > 197.0 && r.hot.temp < 203.0);
}

static void test_m109_withholds_ok_until_hot() {
  Rig r;
  r.send_esp("M109 S150");
  CHECK(r.count_ok(r.esp) == 0);
  bool done = false;
  for (int i = 0; i < 300 && !done; i++) {
    r.run(1.0);
    done = r.count_ok(r.esp) == 1;
  }
  CHECK(done);
  CHECK(r.hot.temp > 146.0);
  CHECK(r.saw(r.esp, "T:"));
}

static void test_fan_follows_command_and_corrects_a_weak_fan() {
  Rig r;
  r.send_esp("M106 S128");
  r.run(10);
  CHECK(fabs(r.fp - 0.502) < 0.02);
  CHECK(fabs(r.fan_rpm - 0.502 * 5000.0) < 150.0);
  r.fan_stalled = true;
  r.run(20);
  CHECK(r.fp > 0.55);
  CHECK(r.fp <= 0.81);  // command 0.502 plus the 0.30 trim limit
  r.send_esp("M107");
  r.run(1);
  CHECK(r.fp == 0.0f);
}

// ---------- safety ----------
static void test_heater_failure_halts() {
  Rig r;
  r.send_console("M104 S200");
  r.hot.fail = true;
  r.run(80);
  CHECK(r.fw.thermal().halted());
  CHECK(std::string(r.fw.thermal().halt_text()) == "Heating failed (hotend)");
  CHECK(r.hd == 0.0f && r.bd == 0.0f);
  CHECK(r.saw(r.esp, "Error:Heating failed (hotend)"));
  r.esp.clear();
  r.send_esp("M105");
  CHECK(r.esp.size() == 1 && r.esp[0] == "Error:Printer halted. kill() called!\n");
  r.hot.fail = false;
  r.send_esp("M999");
  CHECK(!r.fw.thermal().halted());
}

static void test_open_and_shorted_thermistor_halt() {
  Rig a;
  a.send_console("M104 S200");
  a.run(5);
  a.sh.open = true;
  a.run(0.5);
  CHECK(a.fw.thermal().halted() && a.fw.thermal().halt_reason() == HALT_THERMISTOR);
  Rig b;
  b.sh.shorted = true;
  b.run(0.5);
  CHECK(b.fw.thermal().halted() && b.fw.thermal().halt_reason() == HALT_MAXTEMP_HOTEND);
}

static void test_stuck_heater_hits_maxtemp() {
  Rig r;
  r.hot.stuck = true;
  r.run(200);
  CHECK(r.fw.thermal().halted() && r.fw.thermal().halt_reason() == HALT_MAXTEMP_HOTEND);
  double at_halt = r.hot.temp;
  r.run(20);
  CHECK(r.hot.temp > at_halt + 20.0);  // software cannot switch off a stuck heater
}

static void test_sensor_timeout_halts_only_when_armed() {
  Rig idle;
  idle.send_frames = false;
  idle.run(5);
  CHECK(!idle.fw.thermal().halted());  // nothing asked to heat, no frames yet: stay quiet
  Rig heating;
  heating.send_frames = false;
  heating.send_console("M104 S100");
  heating.run(1.5);
  CHECK(!heating.fw.thermal().halted());
  heating.run(1.5);
  CHECK(heating.fw.thermal().halted() && heating.fw.thermal().halt_reason() == HALT_SENSOR_TIMEOUT);
  Rig running;
  running.run(1);
  running.send_frames = false;
  running.run(2.5);
  CHECK(running.fw.thermal().halted() && running.fw.thermal().halt_reason() == HALT_SENSOR_TIMEOUT);
}

static void test_m112_is_immediate_even_while_waiting() {
  Rig r;
  r.send_esp("M1120");
  CHECK(!r.fw.thermal().halted());
  CHECK(r.saw(r.esp, "echo:Unknown command:"));
  r.esp.clear();
  r.send_esp("M109 S200");
  r.send_esp("G1 X10 F600");
  r.send_esp("G1 X20 F600");
  r.send_esp("G1 X30 F600");  // overflows RX queue, M112 must still bypass it
  char estop[32];
  snprintf(estop, sizeof estop, "N1 M112*%d", (int)xor_checksum("N1 M112", 7));
  r.send_esp(estop);
  CHECK(r.fw.thermal().halted() && r.fw.thermal().halt_reason() == HALT_ESTOP);
  CHECK(r.hd == 0.0f && r.bd == 0.0f && r.fp == 0.0f);
}

// ---------- commands ----------
static void test_m105_and_m115_and_unknown() {
  Rig r;
  r.run(1);
  r.esp.clear();
  r.send_esp("M105");
  CHECK(r.esp.size() == 1);
  CHECK(r.esp[0].compare(0, 8, "ok T:25.") == 0);
  CHECK(r.saw(r.esp, " F:0 /0 S:R"));
  r.esp.clear();
  r.send_esp("M115");
  CHECK(r.saw(r.esp, "Cap:PLANNER_DEPTH:2") && r.saw(r.esp, "Cap:FAN_RPM_REPORT:1"));
  CHECK(r.esp.back() == "ok\n");
  r.esp.clear();
  r.send_esp("M9999");
  CHECK(r.esp[0].compare(0, 21, "echo:Unknown command:") == 0 && r.esp[1] == "ok\n");
}

static void test_line_numbers_checksums_and_resend() {
  Rig r;
  r.send_esp("N0 M110 N0*125");
  r.esp.clear();
  char bad[64];
  snprintf(bad, sizeof bad, "N1 M106*%d", (int)xor_checksum("N1 M105", 7));
  r.send_esp(bad);
  CHECK(r.saw(r.esp, "Error:checksum mismatch") && r.saw(r.esp, "Resend: 1"));
  r.esp.clear();
  char good[64];
  snprintf(good, sizeof good, "N1 M105*%d", (int)xor_checksum("N1 M105", 7));
  r.send_esp(good);
  CHECK(r.esp.size() == 1 && r.esp[0].compare(0, 4, "ok T") == 0);
  r.esp.clear();
  r.send_esp("N9 M105");
  CHECK(r.saw(r.esp, "No Checksum with line number"));
}

static void test_moves_take_time_and_report_position() {
  Rig r;
  r.run(0.1);
  r.send_esp("G1 X50 F3000");
  r.send_esp("M400");
  CHECK(r.count_ok(r.esp) == 1);
  double t0 = r.t_ms;
  bool done = false;
  for (int i = 0; i < 300 && !done; i++) {
    r.run(0.01);
    done = r.count_ok(r.esp) == 2;
  }
  CHECK(done);
  CHECK((r.t_ms - t0) / 1000.0 > 0.9 && (r.t_ms - t0) / 1000.0 < 1.2);
  r.esp.clear();
  r.send_esp("M114");
  CHECK(r.esp[0].compare(0, 7, "X:50.00") == 0);
}

static void test_planner_backpressure_and_overflow() {
  Rig r;
  r.run(0.1);
  r.send_esp("G1 X10 F600");
  r.send_esp("G1 X20 F600");
  r.send_esp("G1 X30 F600");
  CHECK(r.count_ok(r.esp) == 2);  // the third waits for a slot
  r.send_esp("M105");
  r.send_esp("M105");
  r.send_esp("M105");
  CHECK(r.saw(r.esp, "Error:RX overflow"));
  r.run(20);
  CHECK(r.count_ok(r.esp) >= 3);
}

static void test_home_and_quickstop() {
  Rig r;
  r.run(0.1);
  r.send_esp("G92 X30 Y40 Z5");
  r.send_esp("G28");
  r.run(3);
  const float* p = r.fw.motion().position();
  CHECK(p[0] == 0.0f && p[1] == 0.0f && p[2] == 0.0f);
  r.send_esp("G1 X100 F600");
  r.run(1);
  r.send_esp("M410");
  float stop = r.fw.motion().position()[0];
  r.run(2);
  CHECK(r.fw.motion().position()[0] == stop && stop > 0.0f && stop < 100.0f);
}

static void test_console_commands_work_without_the_esp32() {
  Rig r;
  r.run(0.1);
  r.console.clear();
  r.send_console("M105");
  bool got = false;
  for (auto& s : r.console) if (s.compare(0, 4, "ok T") == 0) got = true;
  CHECK(got);
  CHECK(r.esp.empty());
}

static void test_position_callback_reports_motion() {
  struct PosLog {
    int count = 0;
    float x = 0, y = 0, z = 0;
  } log;
  FirmwareIo io = {
      &log,
      [](void*) -> uint32_t {
        static uint32_t t = 0;
        t += 100;
        return t;
      },
      [](void*, const char*) {},
      [](void*, const char*) {},
      [](void*, float, float, float) {},
      [](void* c, float x, float y, float z) {
        auto* l = static_cast<PosLog*>(c);
        l->count++;
        l->x = x;
        l->y = y;
        l->z = z;
      },
  };
  Firmware fw(io);
  fw.poll();
  const char* move = "G1 X40 Y20 Z2 F3000\n";
  for (const char* p = move; *p; p++) fw.on_esp_byte(*p);
  for (int i = 0; i < 15; i++) fw.poll();
  CHECK(log.count > 0);
  CHECK(fabs(log.x - 40.0f) < 0.1f && fabs(log.y - 20.0f) < 0.1f && fabs(log.z - 2.0f) < 0.1f);
}

static void test_outputs_frame_for_every_sensor_frame() {
  Rig r;
  r.run(1);
  int frames = 0;
  for (auto& s : r.console) if (s.compare(0, 2, "A ") == 0) frames++;
  CHECK(frames >= 19 && frames <= 21);
  CHECK(r.console.back().find("*") != std::string::npos);
}

int main() {
  RUN(test_text_helpers);
  RUN(test_frames_match_the_python_side);
  RUN(test_command_line_parser);
  RUN(test_heats_to_target_with_small_overshoot);
  RUN(test_bed_and_hotend_together_without_false_halt);
  RUN(test_m109_withholds_ok_until_hot);
  RUN(test_fan_follows_command_and_corrects_a_weak_fan);
  RUN(test_heater_failure_halts);
  RUN(test_open_and_shorted_thermistor_halt);
  RUN(test_stuck_heater_hits_maxtemp);
  RUN(test_sensor_timeout_halts_only_when_armed);
  RUN(test_m112_is_immediate_even_while_waiting);
  RUN(test_m105_and_m115_and_unknown);
  RUN(test_line_numbers_checksums_and_resend);
  RUN(test_moves_take_time_and_report_position);
  RUN(test_planner_backpressure_and_overflow);
  RUN(test_home_and_quickstop);
  RUN(test_console_commands_work_without_the_esp32);
  RUN(test_position_callback_reports_motion);
  RUN(test_outputs_frame_for_every_sensor_frame);
  printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
