#pragma once
#include <stdbool.h>

void printer_interface_start(void);
bool printer_interface_run_hcheck(const char *label);
bool printer_interface_send_line(const char *cmd, int timeout_ms);
bool printer_interface_send_checked_line(int line_no, const char *gcode, int timeout_ms);
