#!/usr/bin/env python3
"""Find the UNO's real baud rate, then fix the ESP32 code to match it.

Run from the Tokos project folder:
    python3 tools/development/tokos_fix.py          (UNO plugged in by USB)
    python3 tools/development/tokos_fix.py 9600     (skip the UNO check)
"""
import os, re, select, socket, sys, termios, time

PI = "firmware/esp32-main/components/printer_interface/printer_interface.c"
SECRETS = "firmware/esp32-main/main/secrets.h"
PORT = os.environ.get("UNO_PORT", "/dev/ttyACM0")


def read_for(fd, seconds):
    data, end = b"", time.time() + seconds
    while time.time() < end:
        if select.select([fd], [], [], 0.1)[0]:
            data += os.read(fd, 256)
    return data


def probe(baud):
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY)
    try:
        a = termios.tcgetattr(fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.HUPCL
        a[4] = a[5] = getattr(termios, "B%d" % baud)
        termios.tcsetattr(fd, termios.TCSANOW, a)
        boot = read_for(fd, 4)            # opening the port restarts the UNO
        termios.tcflush(fd, termios.TCIFLUSH)
        answer = b""
        for _ in range(2):
            os.write(fd, b"M105\n")
            answer += read_for(fd, 2)
            if b"ok T:" in answer:
                break
        return boot, answer
    finally:
        os.close(fd)


def detect():
    for baud in (9600, 19200):
        print("Asking the UNO at %d baud (about 8 seconds)..." % baud)
        try:
            boot, answer = probe(baud)
        except OSError as e:
            sys.exit("Cannot open %s: %s\nPlug in the UNO and close every serial monitor and bridge." % (PORT, e))
        if b"ok T:" in answer:
            print("  UNO answered at %d baud." % baud)
            return baud
        if b"Tokos UNO" in boot:
            sys.exit("The UNO talks to the laptop at %d but does not hear it (no reply to M105).\n"
                     "The laptop to UNO direction is broken (D0 / USB chip). The simulation cannot work\n"
                     "until that is fixed. Check that nothing is wired to D0 or D1, then run this again." % baud)
    sys.exit("No readable reply at 9600 or 19200. The sketch on the UNO is probably not the Tokos one,\n"
             "or it is not running. Send me exactly what you see here.")


def laptop_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def swap(text, old, new):
    if text.count(old) != 1:
        sys.exit("I could not find this exactly once, so nothing was changed:\n" + old)
    return text.replace(old, new)


def fix_esp32(baud):
    with open(PI, newline="") as f:
        t = f.read().replace("\r\n", "\n")
    t, n = re.subn(r"(#define\s+UNO_BAUD_RATE\s+)\d+", r"\g<1>%d" % baud, t)
    if n != 1:
        sys.exit("UNO_BAUD_RATE not found, nothing was changed.")
    if "s_line_in_flight" not in t:
        m105 = "static char s_last_m105_line[128] = {0};\n"
        t = swap(t, m105, m105 +
                 "static volatile bool s_line_in_flight = false;\n"
                 "static volatile TickType_t s_last_rx = 0;\n")
        head = "static void parse_uno_line(const char *line) {\n"
        t = swap(t, head, head + "    s_last_rx = xTaskGetTickCount();\n\n")

        # Only a real halt is a fault. A resend or a full queue is recoverable.
        start = t.index('    if (strncmp(line, "Error:", 6) == 0) {')
        end = t.index("    const char *t_ptr", start)
        t = t[:start] + (
            '    if (strncmp(line, "Error:", 6) == 0) {\n'
            '        ESP_LOGE(TAG, "UNO fault report: %s", line);\n'
            '        if (strstr(line, "halted") != NULL) {\n'
            '            tokos_state_set_flags(TOKOS_FLAG_UNO_LINK_OK | TOKOS_FLAG_FAULT);\n'
            '            s_last_cmd_halted = true;\n'
            '            if (s_ok_sem) xSemaphoreGive(s_ok_sem);\n'
            '            telemetry_push_now();\n'
            '        }\n'
            '        return;\n'
            '    }\n\n') + t[end:]

        # A busy UNO (heating, moving) queues M105, so do not call that a dead link.
        guard = "    if (!s_m105_sem) return false;\n"
        t = swap(t, guard, guard +
                 "    if (s_line_in_flight && (xTaskGetTickCount() - s_last_rx) < pdMS_TO_TICKS(3000)) {\n"
                 "        return true;\n"
                 "    }\n")
        t = swap(t, "bool printer_interface_send_checked_line(int line_no, const char *gcode, int timeout_ms) {",
                 "static bool send_checked_line_inner(int line_no, const char *gcode, int timeout_ms) {")
        rx = "static void uno_rx_task(void *arg) {"
        t = swap(t, rx,
                 "bool printer_interface_send_checked_line(int line_no, const char *gcode, int timeout_ms) {\n"
                 "    s_line_in_flight = true;\n"
                 "    bool ok = send_checked_line_inner(line_no, gcode, timeout_ms);\n"
                 "    s_line_in_flight = false;\n"
                 "    return ok;\n"
                 "}\n\n" + rx)
        t = swap(t, "if (flags & (TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED)) {",
                 "if (!s_line_in_flight && (flags & (TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED))) {")
    with open(PI, "w") as f:
        f.write(t)
    print("Fixed %s (baud %d)." % (PI, baud))


def fix_server_ip():
    ip = socket.gethostname() + ".local"
    if not ip or not os.path.exists(SECRETS):
        print("Check TOKOS_SERVER_URL in %s yourself." % SECRETS)
        return "<laptop-ip>"
    with open(SECRETS) as f:
        t = f.read()
    t = re.sub(r'(#define\s+TOKOS_SERVER_URL\s+)"[^"]*"', r'\g<1>"http://%s:8080"' % ip, t)
    with open(SECRETS, "w") as f:
        f.write(t)
    print("Server address in secrets.h is now http://%s:8080" % ip)
    return ip


def main():
    if not os.path.exists(PI):
        sys.exit("Run this from the tokos project folder.")
    baud = int(sys.argv[1]) if len(sys.argv) > 1 else detect()
    fix_esp32(baud)
    ip = fix_server_ip()
    print("\nWRITE THIS DOWN: baud = %d, laptop IP = %s" % (baud, ip))


if __name__ == "__main__":
    main()
