#include "gcode_streamer.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_client.h"
#include "esp_random.h"
#include "esp_log.h"
#include "tokos_state.h"
#include "network_manager.h"
#include "printer_interface.h"

static const char *TAG = "GCODE_STREAM";
static volatile bool s_active = false;
static volatile bool s_cancel_req = false;
static uint32_t s_prog_seq = 0;

typedef struct {
    char job_id[48];
    char file_url[256];
    uint32_t lines_total;
} job_spec_t;

static job_spec_t s_job;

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

static void post_progress(const tokos_net_config_t *cfg, const char *job_id, uint32_t acked, uint32_t total) {
    if ((tokos_state_get_flags() & TOKOS_FLAG_WIFI_UP) == 0) return;

    tokos_snapshot_t snap;
    tokos_state_get_snapshot(&snap);

    char url[192], auth_hdr[128], msg_id[37], body[512];
    snprintf(url, sizeof(url), "%s/device/v1/progress", cfg->server_url);
    snprintf(auth_hdr, sizeof(auth_hdr), "Bearer %s", cfg->device_key);
    gen_uuid(msg_id);
    uint32_t seq = ++s_prog_seq;

    int len = snprintf(
        body, sizeof(body),
        "{\"schema_version\":1,\"device_id\":\"%s\",\"msg_id\":\"%s\","
        "\"seq\":%lu,\"ts\":%lld,\"time_synced\":%s,\"type\":\"progress\","
        "\"payload\":{\"job_id\":\"%s\",\"lines_acked\":%lu,\"lines_total\":%lu}}",
        cfg->device_id, msg_id, (unsigned long)seq, (long long)snap.timestamp_ms,
        snap.time_synced ? "true" : "false",
        job_id, (unsigned long)acked, (unsigned long)total
    );
    if (len <= 0 || len >= (int)sizeof(body)) return;

    esp_http_client_config_t http_cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 3000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client) return;

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-Device-Id", cfg->device_id);
    esp_http_client_set_header(client, "Authorization", auth_hdr);
    esp_http_client_set_post_field(client, body, len);
    esp_http_client_perform(client);
    esp_http_client_cleanup(client);
}

static void gcode_stream_task(void *arg) {
    const tokos_net_config_t *cfg = network_manager_get_config();
    ESP_LOGI(TAG, "Fetching G-code from %s", s_job.file_url);

    esp_http_client_config_t http_cfg = {
        .url = s_job.file_url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 8000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client || esp_http_client_open(client, 0) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open G-code HTTP stream");
        if (client) esp_http_client_cleanup(client);
        tokos_state_clear_flags(TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED);
        tokos_state_set_flags(TOKOS_FLAG_FAILED);
        s_active = false;
        vTaskDelete(NULL);
        return;
    }

    int content_len = esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    if (status != 200 || content_len <= 0) {
        ESP_LOGE(TAG, "G-code HTTP error status=%d len=%d", status, content_len);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        tokos_state_clear_flags(TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED);
        tokos_state_set_flags(TOKOS_FLAG_FAILED);
        s_active = false;
        vTaskDelete(NULL);
        return;
    }

    if (!printer_interface_send_checked_line(0, "M110 N0", 5000)) {
        ESP_LOGE(TAG, "UNO failed to acknowledge M110 N0");
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        tokos_state_clear_flags(TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED);
        tokos_state_set_flags(TOKOS_FLAG_FAILED);
        s_active = false;
        vTaskDelete(NULL);
        return;
    }

    tokos_state_set_flags(TOKOS_FLAG_JOB_STARTED);

    char chunk[256];
    char line[64];
    size_t line_len = 0;
    int line_no = 0;
    bool ok = true;

    while (ok && !s_cancel_req) {
        int r = esp_http_client_read(client, chunk, sizeof(chunk));
        if (r < 0) {
            ok = false;
            break;
        }
        if (r == 0) break;

        for (int i = 0; i < r && ok && !s_cancel_req; i++) {
            char c = chunk[i];
            if (c == '\r') continue;
            if (c == '\n') {
                line[line_len] = '\0';
                line_len = 0;

                char *semi = strchr(line, ';');
                if (semi) *semi = '\0';
                char *start = line;
                while (*start && isspace((unsigned char)*start)) start++;
                size_t slen = strlen(start);
                while (slen > 0 && isspace((unsigned char)start[slen - 1])) start[--slen] = '\0';
                if (slen == 0) continue;

                while ((tokos_state_get_flags() & TOKOS_FLAG_PAUSED) && !s_cancel_req) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                }
                if (s_cancel_req) break;

                line_no++;
                ESP_LOGI(TAG, "Streaming N%d: %s", line_no, start);
                if (!printer_interface_send_checked_line(line_no, start, 180000)) {
                    ESP_LOGE(TAG, "UNO rejected or halted at N%d (%s)", line_no, start);
                    ok = false;
                    break;
                }
                if ((line_no % 2) == 0 || (uint32_t)line_no >= s_job.lines_total) {
                    post_progress(cfg, s_job.job_id, (uint32_t)line_no,
                                  s_job.lines_total > 0 ? s_job.lines_total : (uint32_t)line_no);
                }
            } else if (line_len + 1 < sizeof(line)) {
                line[line_len++] = c;
            }
        }
    }

    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    if (s_cancel_req) {
        ESP_LOGW(TAG, "Job %s canceled", s_job.job_id);
    } else if (ok) {
        uint32_t tot = s_job.lines_total > 0 ? s_job.lines_total : (uint32_t)line_no;
        post_progress(cfg, s_job.job_id, (uint32_t)line_no, tot);
        tokos_state_clear_flags(TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED);
        tokos_state_set_flags(TOKOS_FLAG_DONE);
        ESP_LOGI(TAG, "Job %s completed (%d lines)", s_job.job_id, line_no);
    } else {
        tokos_state_clear_flags(TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED);
        tokos_state_set_flags(TOKOS_FLAG_FAILED);
        ESP_LOGE(TAG, "Job %s failed at line %d", s_job.job_id, line_no);
    }

    s_active = false;
    vTaskDelete(NULL);
}

void gcode_streamer_init(void) {
    s_active = false;
    s_cancel_req = false;
}

bool gcode_streamer_start_job(const char *job_id, const char *file_url, uint32_t lines_total) {
    if (s_active || !job_id || !file_url || strlen(file_url) == 0) return false;
    memset(&s_job, 0, sizeof(s_job));
    strncpy(s_job.job_id, job_id, sizeof(s_job.job_id) - 1);
    strncpy(s_job.file_url, file_url, sizeof(s_job.file_url) - 1);
    s_job.lines_total = lines_total;
    s_cancel_req = false;
    s_active = true;
    xTaskCreate(gcode_stream_task, "gcode_stream", 6144, NULL, 5, NULL);
    return true;
}

void gcode_streamer_cancel(void) {
    s_cancel_req = true;
}
