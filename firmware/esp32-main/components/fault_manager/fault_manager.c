#include "fault_manager.h"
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
#include "printer_interface.h"
#include "network_manager.h"

static const char *TAG = "FAULT_MGR";

typedef struct {
    bool pending;
    char fault_id[37];
    char source[24];
    char severity[16];
    char code[48];
    char message[160];
    uint16_t flags;
} queued_fault_t;

static SemaphoreHandle_t s_fault_mutex = NULL;
static queued_fault_t s_queue[4];
static uint32_t s_event_seq = 0;

static void gen_uuid(char out[37]) {
    uint8_t b[16];
    esp_fill_random(b, sizeof(b));
    b[6] = (b[6] & 0x0F) | 0x40;
    b[8] = (b[8] & 0x3F) | 0x80;
    snprintf(out, 37,
             "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
             b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
             b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
}

void fault_manager_raise(const char *source, const char *severity, const char *code, const char *message, bool critical) {
    if (critical) {
        printer_interface_send_line("M112", 50);
        tokos_state_set_flags(TOKOS_FLAG_FAULT);
    }

    if (!s_fault_mutex) return;
    xSemaphoreTake(s_fault_mutex, portMAX_DELAY);
    for (int i = 0; i < 4; i++) {
        if (!s_queue[i].pending) {
            s_queue[i].pending = true;
            gen_uuid(s_queue[i].fault_id);
            strncpy(s_queue[i].source, source, sizeof(s_queue[i].source) - 1);
            strncpy(s_queue[i].severity, severity, sizeof(s_queue[i].severity) - 1);
            strncpy(s_queue[i].code, code, sizeof(s_queue[i].code) - 1);
            strncpy(s_queue[i].message, message, sizeof(s_queue[i].message) - 1);
            s_queue[i].flags = tokos_state_get_flags();
            break;
        }
    }
    xSemaphoreGive(s_fault_mutex);
    ESP_LOGE(TAG, "Fault raised [%s/%s] %s: %s", source, severity, code, message);
}

static bool post_fault_event(const tokos_net_config_t *cfg, const queued_fault_t *f, uint32_t seq) {
    tokos_snapshot_t snap;
    tokos_state_get_snapshot(&snap);

    char url[192], auth_hdr[128], msg_id[37], body[768];
    snprintf(url, sizeof(url), "%s/device/v1/events", cfg->server_url);
    snprintf(auth_hdr, sizeof(auth_hdr), "Bearer %s", cfg->device_key);
    gen_uuid(msg_id);

    int len = snprintf(
        body, sizeof(body),
        "{\"schema_version\":1,\"device_id\":\"%s\",\"msg_id\":\"%s\","
        "\"seq\":%lu,\"ts\":%lld,\"time_synced\":%s,\"type\":\"fault\","
        "\"payload\":{\"fault_id\":\"%s\",\"source\":\"%s\",\"severity\":\"%s\","
        "\"health_state\":\"UNHEALTHY\",\"code\":\"%s\",\"message\":\"%s\","
        "\"active\":true,\"latched\":true,\"flags\":%u}}",
        cfg->device_id, msg_id, (unsigned long)seq, (long long)snap.timestamp_ms,
        snap.time_synced ? "true" : "false",
        f->fault_id, f->source, f->severity, f->code, f->message, (unsigned int)f->flags
    );
    if (len <= 0 || len >= (int)sizeof(body)) return false;

    esp_http_client_config_t http_cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client) return false;

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-Device-Id", cfg->device_id);
    esp_http_client_set_header(client, "Authorization", auth_hdr);
    esp_http_client_set_post_field(client, body, len);

    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return (err == ESP_OK && status == 200);
}

static void fault_supervisor_task(void *arg) {
    bool was_uno_connected = false;
    bool reported_uno_lost = false;
    bool reported_hotend_max = false;
    bool reported_bed_max = false;
    bool reported_uno_halt = false;

    while (true) {
        tokos_snapshot_t snap;
        tokos_state_get_snapshot(&snap);

        bool uno_ok = (snap.flags & TOKOS_FLAG_UNO_LINK_OK) != 0;
        if (uno_ok) {
            was_uno_connected = true;
            reported_uno_lost = false;
        } else if (was_uno_connected && !reported_uno_lost) {
            reported_uno_lost = true;
            fault_manager_raise("uno_link", "CRITICAL", "UNO_LINK_LOST",
                                "UNO stopped responding to M105 polling", false);
            tokos_state_set_flags(TOKOS_FLAG_FAULT);
        }

        if (uno_ok && snap.hotend_c > 275.0f && !reported_hotend_max) {
            reported_hotend_max = true;
            fault_manager_raise("thermal_hotend", "CRITICAL", "MAXTEMP_HOTEND",
                                "Hotend temperature exceeded 275C limit", true);
        }
        if (uno_ok && snap.bed_c > 120.0f && !reported_bed_max) {
            reported_bed_max = true;
            fault_manager_raise("thermal_bed", "CRITICAL", "MAXTEMP_BED",
                                "Bed temperature exceeded 120C limit", true);
        }
        if (snap.uno_halted && !reported_uno_halt) {
            reported_uno_halt = true;
            fault_manager_raise("safety_chain", "CRITICAL", "UNO_HALTED",
                                "UNO controller entered halted state", false);
        }
        if (!snap.uno_halted) {
            reported_uno_halt = false;
            reported_hotend_max = false;
            reported_bed_max = false;
        }

        // Flush queued fault events whenever Wi-Fi is up (never drop faults)
        if (snap.flags & TOKOS_FLAG_WIFI_UP) {
            const tokos_net_config_t *cfg = network_manager_get_config();
            for (int i = 0; i < 4; i++) {
                queued_fault_t item = {0};
                xSemaphoreTake(s_fault_mutex, portMAX_DELAY);
                if (s_queue[i].pending) item = s_queue[i];
                xSemaphoreGive(s_fault_mutex);

                if (item.pending) {
                    uint32_t next_seq = s_event_seq + 1;
                    if (post_fault_event(cfg, &item, next_seq)) {
                        s_event_seq = next_seq;
                        xSemaphoreTake(s_fault_mutex, portMAX_DELAY);
                        s_queue[i].pending = false;
                        xSemaphoreGive(s_fault_mutex);
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void fault_manager_start(void) {
    s_fault_mutex = xSemaphoreCreateMutex();
    memset(s_queue, 0, sizeof(s_queue));
    xTaskCreate(fault_supervisor_task, "fault_supervisor", 6144, NULL, 6, NULL);
}
