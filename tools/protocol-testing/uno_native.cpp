// The firmware logic as a normal program: lines in on stdin, lines out on stdout.
// It stands in for the UNO when a test needs a UNO but no board is attached.
#include <poll.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#include "../firmware/uno-controller/src/controller/firmware.h"

static uint32_t now_ms(void*) {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint32_t)(ts.tv_sec * 1000UL + ts.tv_nsec / 1000000UL);
}
static void to_console(void*, const char* t) {
  fputs(t, stdout);
  fflush(stdout);
}
static void to_esp(void*, const char*) {}
static void outputs(void*, float, float, float) {}

int main() {
  tokos::FirmwareIo io = {nullptr, now_ms, to_console, to_esp, outputs};
  tokos::Firmware fw(io);
  char buf[256];
  for (;;) {
    pollfd p = {0, POLLIN, 0};
    if (poll(&p, 1, 2) > 0) {
      ssize_t n = read(0, buf, sizeof buf);
      if (n <= 0) break;
      for (ssize_t i = 0; i < n; i++) fw.on_console_byte(buf[i]);
    }
    fw.poll();
  }
  return 0;
}
