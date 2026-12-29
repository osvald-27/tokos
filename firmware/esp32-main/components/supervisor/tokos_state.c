#include "tokos_state.h"
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

static SemaphoreHandle_t s_mutex = NULL;
static tokos_snapshot_t s_state;
static int64_t s_server_offset_ms = 0;

static int64_t uptime_ms(void) {
    return esp_timer_get_time() / 1000LL;
}

tokos_printer_status_t tokos_compute_status(uint16_t flags) {
    if ((flags & TOKOS_FLAG_POWER_ON) == 0) return TOKOS_STATUS_OFF;
    if (flags & (TOKOS_FLAG_FAULT | TOKOS_FLAG_SAFETY_LATCH)) return TOKOS_STATUS_FAULT;
    if (flags & TOKOS_FLAG_FAILED) return TOKOS_STATUS_FAILED;
    if (flags & TOKOS_FLAG_DONE) return TOKOS_STATUS_COMPLETED;
    if (flags & TOKOS_FLAG_CANCELED) return TOKOS_STATUS_CANCELED;
    if (flags & TOKOS_FLAG_PAUSED) return TOKOS_STATUS_PAUSED;
    if (flags & TOKOS_FLAG_JOB_STARTED) return TOKOS_STATUS_PRINTING;
    if (flags & TOKOS_FLAG_JOB_ACCEPTED) return TOKOS_STATUS_INIT;
    if (flags & TOKOS_FLAG_HCHECK_RUNNING) return TOKOS_STATUS_H_CHECK;
    if (flags & TOKOS_FLAG_HCHECK_PASSED) return TOKOS_STATUS_IDLE;
    return TOKOS_STATUS_UNKNOWN;
}

const char *tokos_status_str(tokos_printer_status_t status) {
    switch (status) {
        case TOKOS_STATUS_OFF:       return "OFF";
        case TOKOS_STATUS_H_CHECK:   return "H_CHECK";
        case TOKOS_STATUS_IDLE:      return "IDLE";
        case TOKOS_STATUS_INIT:      return "INIT";
        case TOKOS_STATUS_PRINTING:  return "PRINTING";
        case TOKOS_STATUS_PAUSED:    return "PAUSED";
        case TOKOS_STATUS_FAULT:     return "FAULT";
        case TOKOS_STATUS_COMPLETED: return "COMPLETED";
        case TOKOS_STATUS_FAILED:    return "FAILED";
        case TOKOS_STATUS_CANCELED:  return "CANCELED";
        case TOKOS_STATUS_OFFLINE:   return "OFFLINE";
        default:                     return "UNKNOWN";
    }
}

void tokos_state_init(bool cam_fitted) {
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state = (tokos_snapshot_t){
        .flags = TOKOS_FLAG_POWER_ON | TOKOS_FLAG_HCHECK_RUNNING,
        .hotend_c = 25.0f,
        .hotend_target_c = 0.0f,
        .bed_c = 25.0f,
        .bed_target_c = 0.0f,
        .fan_rpm = 0.0f,
        .fan_target_rpm = 0.0f,
        .fan_commanded_pwm = 0.0f,
        .uno_halted = false,
        .wifi_rssi_dbm = -127,
        .cam_fitted = cam_fitted,
        .uptime_s = 0,
        .timestamp_ms = 0,
        .time_synced = false,
    };
    xSemaphoreGive(s_mutex);
}

void tokos_state_set_flags(uint16_t mask) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state.flags |= mask;
    xSemaphoreGive(s_mutex);
}

void tokos_state_clear_flags(uint16_t mask) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state.flags &= (uint16_t)(~mask);
    xSemaphoreGive(s_mutex);
}

uint16_t tokos_state_get_flags(void) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    uint16_t f = s_state.flags;
    xSemaphoreGive(s_mutex);
    return f;
}

void tokos_state_update_uno_telemetry(
    float hotend_c,
    float hotend_target_c,
    float bed_c,
    float bed_target_c,
    float fan_rpm,
    float fan_target_rpm,
    bool halted
) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state.hotend_c = hotend_c;
    s_state.hotend_target_c = hotend_target_c;
    s_state.bed_c = bed_c;
    s_state.bed_target_c = bed_target_c;
    s_state.fan_rpm = fan_rpm;
    s_state.fan_target_rpm = fan_target_rpm;
    s_state.fan_commanded_pwm = fan_target_rpm > 0.0f ? (fan_target_rpm / 5000.0f) : 0.0f;
    if (s_state.fan_commanded_pwm > 1.0f) s_state.fan_commanded_pwm = 1.0f;
    s_state.uno_halted = halted;

    s_state.flags |= TOKOS_FLAG_UNO_LINK_OK;
    if (s_state.flags & TOKOS_FLAG_HCHECK_RUNNING) {
        s_state.flags &= (uint16_t)(~TOKOS_FLAG_HCHECK_RUNNING);
        s_state.flags |= TOKOS_FLAG_HCHECK_PASSED;
    }
    if (halted) {
        s_state.flags |= TOKOS_FLAG_FAULT;
    }
    xSemaphoreGive(s_mutex);
}

void tokos_state_mark_uno_lost(void) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state.flags &= (uint16_t)(~TOKOS_FLAG_UNO_LINK_OK);
    xSemaphoreGive(s_mutex);
}

void tokos_state_set_wifi_rssi(int rssi_dbm) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_state.wifi_rssi_dbm = rssi_dbm;
    xSemaphoreGive(s_mutex);
}

void tokos_state_sync_server_time(int64_t server_time_ms) {
    if (server_time_ms <= 0) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_server_offset_ms = server_time_ms - uptime_ms();
    s_state.time_synced = true;
    xSemaphoreGive(s_mutex);
}

void tokos_state_get_snapshot(tokos_snapshot_t *out) {
    int64_t up = uptime_ms();
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out = s_state;
    out->uptime_s = (uint32_t)(up / 1000LL);
    out->timestamp_ms = out->time_synced ? (up + s_server_offset_ms) : up;
    xSemaphoreGive(s_mutex);
}

char tokos_eval_thermal_level(bool link_ok, float temp_c, float target_c) {
    if (!link_ok || isnan(temp_c)) return 'U';
    if (target_c <= 0.0f) {
        return temp_c > 50.0f ? 'H' : 'N';
    }
    float diff = temp_c - target_c;
    if (diff > 10.0f) return 'H';
    if (diff < -10.0f) return 'L';
    return 'N';
}

char tokos_eval_fan_level(bool link_ok, float rpm, float target_rpm) {
    if (!link_ok || isnan(rpm)) return 'U';
    if (target_rpm <= 100.0f) return 'N';
    if (rpm < target_rpm * 0.70f) return 'L';
    if (rpm > target_rpm * 1.30f) return 'H';
    return 'N';
}
