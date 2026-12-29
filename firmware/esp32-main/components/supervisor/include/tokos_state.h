#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "tokos_flags.h"

typedef struct {
    uint16_t flags;
    float hotend_c;
    float hotend_target_c;
    float bed_c;
    float bed_target_c;
    float fan_rpm;
    float fan_target_rpm;
    float fan_commanded_pwm;
    bool uno_halted;
    int wifi_rssi_dbm;
    bool cam_fitted;
    uint32_t uptime_s;
    int64_t timestamp_ms;
    bool time_synced;
} tokos_snapshot_t;

void tokos_state_init(bool cam_fitted);
void tokos_state_set_flags(uint16_t mask);
void tokos_state_clear_flags(uint16_t mask);
uint16_t tokos_state_get_flags(void);

void tokos_state_update_uno_telemetry(
    float hotend_c,
    float hotend_target_c,
    float bed_c,
    float bed_target_c,
    float fan_rpm,
    float fan_target_rpm,
    bool halted
);
void tokos_state_mark_uno_lost(void);
void tokos_state_set_wifi_rssi(int rssi_dbm);
void tokos_state_sync_server_time(int64_t server_time_ms);

void tokos_state_get_snapshot(tokos_snapshot_t *out);
char tokos_eval_thermal_level(bool link_ok, float temp_c, float target_c);
char tokos_eval_fan_level(bool link_ok, float rpm, float target_rpm);
