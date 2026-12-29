#pragma once
#include <stdbool.h>

void printer_interface_start(void);
bool printer_interface_send_line(const char *cmd, int timeout_ms);
