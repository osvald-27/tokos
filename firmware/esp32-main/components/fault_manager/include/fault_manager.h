#pragma once
#include <stdbool.h>

void fault_manager_start(void);
void fault_manager_raise(const char *source, const char *severity, const char *code, const char *message, bool critical);
