#include "telemetry.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_http_client.h"
#include "esp_random.h"
#include "esp_log.h"
#include "tokos_state.h"
#include "network_manager.h"

static const char *TAG = "TELEMETRY";
static uint32_t s_seq = 0;
static SemaphoreHandle_t s_push_sem = NULL;

static void generate_uuid_v4(char out[37]) {
    uint8_t b[16];
    esp_fill_random(b, sizeof(b));
    b[6] = (b[6] & 0x0F) | 0x40;
    b[8] = (b[8] & 0x3F) | 0x80;
    snprintf(
        out, 37,
        "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
        b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]
    );
}

static esp_err_t telemetry_http_event(esp_http_client_event_t *evt) {
    if (evt->event_id == HTTP_EVENT_ON_HEADER && evt->header_key && evt->header_value) {
        if (strcasecmp(evt->header_key, "X-Server-Time") == 0) {
            int64_t ts = strtoll(evt->header_value, NULL, 10);
            tokos_state_sync_server_time(ts);
        }
    }
    return ESP_OK;
}

static int post_telemetry_snapshot(const tokos_net_config_t *cfg, const tokos_snapshot_t *snap, uint32_t seq) {
    char url[192];
    char auth_hdr[128];
    char msg_id[37];
    char body[768];

    snprintf(url, sizeof(url), "%s/device/v1/telemetry", cfg->server_url);
    snprintf(auth_hdr, sizeof(auth_hdr), "Bearer %s", cfg->device_key);
    generate_uuid_v4(msg_id);

    bool uno_ok = (snap->flags & TOKOS_FLAG_UNO_LINK_OK) != 0;
    char hot_lvl = tokos_eval_thermal_level(uno_ok, snap->hotend_c, snap->hotend_target_c);
    char bed_lvl = tokos_eval_thermal_level(uno_ok, snap->bed_c, snap->bed_target_c);
    char fan_lvl = tokos_eval_fan_level(uno_ok, snap->fan_rpm, snap->fan_target_rpm);
    const char *cam_state = !snap->cam_fitted ? "not_fitted"
                          : ((snap->flags & TOKOS_FLAG_CAM_LINK_OK) ? "ok" : "lost");

    char hot_t_str[16], bed_t_str[16], fan_r_str[16];
    if (uno_ok) {
        snprintf(hot_t_str, sizeof(hot_t_str), "%.2f", (double)snap->hotend_c);
        snprintf(bed_t_str, sizeof(bed_t_str), "%.2f", (double)snap->bed_c);
        snprintf(fan_r_str, sizeof(fan_r_str), "%.0f", (double)snap->fan_rpm);
    } else {
        strcpy(hot_t_str, "null");
        strcpy(bed_t_str, "null");
        strcpy(fan_r_str, "null");
    }

    int len = snprintf(
        body, sizeof(body),
        "{\"schema_version\":1,\"device_id\":\"%s\",\"msg_id\":\"%s\","
        "\"seq\":%lu,\"ts\":%lld,\"time_synced\":%s,\"type\":\"telemetry\","
        "\"payload\":{\"flags\":%u,"
        "\"hotend\":{\"level\":\"%c\",\"temp_c\":%s,\"target_c\":%.2f},"
        "\"bed\":{\"level\":\"%c\",\"temp_c\":%s,\"target_c\":%.2f},"
        "\"fan\":{\"level\":\"%c\",\"rpm\":%s,\"commanded_pwm\":%.3f},"
        "\"cam_state\":\"%s\",\"uptime_s\":%lu,\"wifi_rssi_dbm\":%d}}",
        cfg->device_id,
        msg_id,
        (unsigned long)seq,
        (long long)snap->timestamp_ms,
        snap->time_synced ? "true" : "false",
        (unsigned int)snap->flags,
        hot_lvl, hot_t_str, (double)snap->hotend_target_c,
        bed_lvl, bed_t_str, (double)snap->bed_target_c,
        fan_lvl, fan_r_str, (double)snap->fan_commanded_pwm,
        cam_state,
        (unsigned long)snap->uptime_s,
        snap->wifi_rssi_dbm
    );

    if (len <= 0 || len >= (int)sizeof(body)) {
        ESP_LOGE(TAG, "Telemetry JSON overflow");
        return -1;
    }

    esp_http_client_config_t http_cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
        .event_handler = telemetry_http_event,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client) return -1;

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-Device-Id", cfg->device_id);
    esp_http_client_set_header(client, "Authorization", auth_hdr);
    esp_http_client_set_post_field(client, body, len);

    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        return -1;
    }
    return status;
}

void telemetry_push_now(void) {
    if (s_push_sem) {
        xSemaphoreGive(s_push_sem);
    }
}

static void telemetry_task(void *arg) {
    uint32_t backoff_ms = 2000;

    while (true) {
        tokos_snapshot_t snap;
        tokos_state_get_snapshot(&snap);

        if ((snap.flags & TOKOS_FLAG_WIFI_UP) == 0) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        const tokos_net_config_t *cfg = network_manager_get_config();
        uint32_t next_seq = s_seq + 1;
        int http_status = post_telemetry_snapshot(cfg, &snap, next_seq);

        if (http_status == 200) {
            bool was_cloud = (tokos_state_get_flags() & TOKOS_FLAG_CLOUD_OK) != 0;
            s_seq = next_seq;
            backoff_ms = 2000;
            tokos_state_set_flags(TOKOS_FLAG_CLOUD_OK);
            if (!was_cloud) {
                ESP_LOGI(TAG, "Registered with Tokos server at %s (status=%s)",
                         cfg->server_url, tokos_status_str(tokos_compute_status(snap.flags)));
            }
            bool busy = (snap.flags & (TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED)) != 0;
            uint32_t wait_ms = busy ? 2000 : 5000;
            if (s_push_sem) {
                xSemaphoreTake(s_push_sem, pdMS_TO_TICKS(wait_ms));
            } else {
                vTaskDelay(pdMS_TO_TICKS(wait_ms));
            }
        } else if (http_status == 401) {
            tokos_state_clear_flags(TOKOS_FLAG_CLOUD_OK);
            ESP_LOGW(TAG, "Server rejected device key (401); retrying in 60s");
            vTaskDelay(pdMS_TO_TICKS(60000));
        } else {
            tokos_state_clear_flags(TOKOS_FLAG_CLOUD_OK);
            ESP_LOGW(TAG, "Telemetry POST failed (http=%d); retrying in %lu ms",
                     http_status, (unsigned long)backoff_ms);
            vTaskDelay(pdMS_TO_TICKS(backoff_ms));
            if (backoff_ms < 30000) {
                backoff_ms *= 2;
                if (backoff_ms > 30000) backoff_ms = 30000;
            }
        }
    }
}

void telemetry_publisher_start(void) {
    s_push_sem = xSemaphoreCreateBinary();
    xTaskCreate(telemetry_task, "telemetry_task", 6144, NULL, 4, NULL);
}
