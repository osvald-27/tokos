#pragma once
#include <stdbool.h>
#include <stdint.h>

void gcode_streamer_init(void);
bool gcode_streamer_start_job(const char *job_id, const char *file_url, uint32_t lines_total);
void gcode_streamer_cancel(void);
