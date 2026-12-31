#include "command_client.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "telemetry.h"
#include "esp_random.h"
#include "esp_log.h"
#include "psa/crypto.h"
#include "tokos_state.h"
#include "network_manager.h"
#include "printer_interface.h"
#include "gcode_streamer.h"

static const char *TAG = "CMD_CLIENT";
static uint32_t s_last_cmd_seq = 0;
static uint32_t s_ack_seq = 0;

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

static void hmac_sha256_hex(const char *secret, const char *data, char out_hex[65]) {
    uint8_t digest[32] = {0};
    size_t out_len = 0;
    psa_crypto_init();
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_HMAC);
    psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attr, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_key_id_t key_id = 0;
    if (psa_import_key(&attr, (const uint8_t *)secret, strlen(secret), &key_id) == PSA_SUCCESS) {
        psa_mac_compute(key_id, PSA_ALG_HMAC(PSA_ALG_SHA_256),
                        (const uint8_t *)data, strlen(data),
                        digest, sizeof(digest), &out_len);
        psa_destroy_key(key_id);
    }
    for (int i = 0; i < 32; i++) {
        snprintf(out_hex + (i * 2), 3, "%02x", digest[i]);
    }
    out_hex[64] = '\0';
}

// Lightweight bounded JSON field extractors (zero external dependencies)
static bool json_extract_string(const char *json, const char *key, char *out, size_t out_cap) {
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    p++;
    while (*p && isspace((unsigned char)*p)) p++;
    if (*p != '"') return false;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < out_cap) {
        if (*p == '\\' && *(p + 1)) p++;
        out[i++] = *p++;
    }
    out[i] = '\0';
    return (*p == '"');
}

static bool json_extract_int64(const char *json, const char *key, int64_t *out) {
    char pat[48];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    p++;
    while (*p && isspace((unsigned char)*p)) p++;
    if (!isdigit((unsigned char)*p) && *p != '-') return false;
    *out = strtoll(p, NULL, 10);
    return true;
}

static bool command_allowed_in_status(const char *cmd, tokos_printer_status_t st) {
    if (strcmp(cmd, "PRINT_START") == 0)  return st == TOKOS_STATUS_IDLE || st == TOKOS_STATUS_COMPLETED ||
                                                 st == TOKOS_STATUS_FAILED || st == TOKOS_STATUS_CANCELED;
    if (strcmp(cmd, "STOP") == 0)         return st == TOKOS_STATUS_INIT || st == TOKOS_STATUS_PRINTING ||
                                                 st == TOKOS_STATUS_PAUSED || st == TOKOS_STATUS_FAULT;
    if (strcmp(cmd, "PAUSE") == 0)        return st == TOKOS_STATUS_PRINTING;
    if (strcmp(cmd, "RESUME") == 0)       return st == TOKOS_STATUS_PAUSED;
    if (strcmp(cmd, "FULLCHECK") == 0)    return st == TOKOS_STATUS_IDLE || st == TOKOS_STATUS_INIT ||
                                                 st == TOKOS_STATUS_PRINTING || st == TOKOS_STATUS_PAUSED;
    if (strcmp(cmd, "SHAPE_CHECK") == 0)  return st == TOKOS_STATUS_PRINTING || st == TOKOS_STATUS_PAUSED;
    if (strcmp(cmd, "ACK_TERMINAL") == 0) return st == TOKOS_STATUS_COMPLETED || st == TOKOS_STATUS_FAILED ||
                                                 st == TOKOS_STATUS_CANCELED;
    if (strcmp(cmd, "SET_CONFIG") == 0)   return st == TOKOS_STATUS_IDLE;
    return false;
}

static void send_ack_envelope(
    const tokos_net_config_t *cfg,
    const char *command_id,
    const char *kind,
    const char *reason,
    const char *result_json
) {
    tokos_snapshot_t snap;
    tokos_state_get_snapshot(&snap);
    const char *status_str = tokos_status_str(tokos_compute_status(snap.flags));

    char msg_id[37];
    gen_uuid(msg_id);
    uint32_t seq = ++s_ack_seq;

    char payload[256];
    if (reason && result_json) {
        snprintf(payload, sizeof(payload),
                 "{\"command_id\":\"%s\",\"flags\":%u,\"kind\":\"%s\",\"reason\":\"%s\",\"result\":%s,\"status\":\"%s\"}",
                 command_id, (unsigned int)snap.flags, kind, reason, result_json, status_str);
    } else if (reason) {
        snprintf(payload, sizeof(payload),
                 "{\"command_id\":\"%s\",\"flags\":%u,\"kind\":\"%s\",\"reason\":\"%s\",\"status\":\"%s\"}",
                 command_id, (unsigned int)snap.flags, kind, reason, status_str);
    } else if (result_json) {
        snprintf(payload, sizeof(payload),
                 "{\"command_id\":\"%s\",\"flags\":%u,\"kind\":\"%s\",\"result\":%s,\"status\":\"%s\"}",
                 command_id, (unsigned int)snap.flags, kind, result_json, status_str);
    } else {
        snprintf(payload, sizeof(payload),
                 "{\"command_id\":\"%s\",\"flags\":%u,\"kind\":\"%s\",\"status\":\"%s\"}",
                 command_id, (unsigned int)snap.flags, kind, status_str);
    }

    char canonical[640];
    snprintf(canonical, sizeof(canonical),
             "{\"device_id\":\"%s\",\"msg_id\":\"%s\",\"payload\":%s,\"schema_version\":1,\"seq\":%lu,\"time_synced\":%s,\"ts\":%lld,\"type\":\"ack\"}",
             cfg->device_id, msg_id, payload, (unsigned long)seq,
             snap.time_synced ? "true" : "false", (long long)snap.timestamp_ms);

    char mac_hex[65];
    hmac_sha256_hex(cfg->device_key, canonical, mac_hex);

    char body[768];
    int body_len = snprintf(body, sizeof(body),
                            "{\"schema_version\":1,\"device_id\":\"%s\",\"msg_id\":\"%s\","
                            "\"seq\":%lu,\"ts\":%lld,\"time_synced\":%s,\"type\":\"ack\","
                            "\"payload\":%s,\"mac\":\"%s\"}",
                            cfg->device_id, msg_id, (unsigned long)seq,
                            (long long)snap.timestamp_ms, snap.time_synced ? "true" : "false",
                            payload, mac_hex);
    if (body_len <= 0 || body_len >= (int)sizeof(body)) return;

    char url[192], auth_hdr[128];
    snprintf(url, sizeof(url), "%s/device/v1/acks", cfg->server_url);
    snprintf(auth_hdr, sizeof(auth_hdr), "Bearer %s", cfg->device_key);

    esp_http_client_config_t http_cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 4000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client) return;

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-Device-Id", cfg->device_id);
    esp_http_client_set_header(client, "Authorization", auth_hdr);
    esp_http_client_set_post_field(client, body, body_len);
    esp_http_client_perform(client);
    esp_http_client_cleanup(client);
}

static void handle_command_json(const tokos_net_config_t *cfg, const char *env_json) {
    int64_t seq64 = 0;
    char command_id[48] = {0};
    char cmd[32] = {0};

    if (!json_extract_int64(env_json, "seq", &seq64)) return;
    if (!json_extract_string(env_json, "command_id", command_id, sizeof(command_id))) return;
    if (!json_extract_string(env_json, "command", cmd, sizeof(cmd))) return;

    uint32_t seq = (uint32_t)seq64;
    if (seq != s_last_cmd_seq) {  // a restarted server counts from 1 again
        s_last_cmd_seq = seq;
    } else {
        return;
    }

    tokos_snapshot_t snap;
    tokos_state_get_snapshot(&snap);

    int64_t ts = 0, ttl_ms = 0;
    if (snap.time_synced && json_extract_int64(env_json, "ts", &ts) && json_extract_int64(env_json, "ttl_ms", &ttl_ms)) {
        int64_t age_ms = snap.timestamp_ms - ts;
        if (age_ms > ttl_ms) {
            ESP_LOGW(TAG, "Command %s expired (age=%lld ms)", cmd, (long long)age_ms);
            send_ack_envelope(cfg, command_id, "REJECTED", "EXPIRED", NULL);
            return;
        }
    }

    tokos_printer_status_t cur_status = tokos_compute_status(snap.flags);
    if (!command_allowed_in_status(cmd, cur_status)) {
        ESP_LOGW(TAG, "Command %s rejected in status %s", cmd, tokos_status_str(cur_status));
        send_ack_envelope(cfg, command_id, "REJECTED", "STATE_CONFLICT", NULL);
        return;
    }

    ESP_LOGI(TAG, "Incoming command seq=%lu (%s) -> running on-demand UNO H_CHECK...", (unsigned long)seq, cmd);
    if (strcmp(cmd, "ACK_TERMINAL") != 0 && strcmp(cmd, "STOP") != 0) {
        tokos_state_set_flags(TOKOS_FLAG_HCHECK_RUNNING);
        bool healthy = printer_interface_run_hcheck("CMD_HCHECK");
        tokos_state_clear_flags(TOKOS_FLAG_HCHECK_RUNNING);
        if (!healthy) {
            tokos_state_mark_uno_lost();
            tokos_state_set_flags(TOKOS_FLAG_FAULT);
            ESP_LOGE(TAG, "On-demand H_CHECK failed -> UNHEALTHY/FAULT; rejecting %s", cmd);
            telemetry_push_now();
            send_ack_envelope(cfg, command_id, "REJECTED", "NOT_ALLOWED", NULL);
            return;
        }
        tokos_state_clear_flags(TOKOS_FLAG_FAULT);
        tokos_state_set_flags(TOKOS_FLAG_HCHECK_PASSED | TOKOS_FLAG_UNO_LINK_OK);
    }
    if (strcmp(cmd, "FULLCHECK") == 0) {
        bool uno_ok = (snap.flags & TOKOS_FLAG_UNO_LINK_OK) != 0;
        char hot_lvl = tokos_eval_thermal_level(uno_ok, snap.hotend_c, snap.hotend_target_c);
        char bed_lvl = tokos_eval_thermal_level(uno_ok, snap.bed_c, snap.bed_target_c);
        char fan_lvl = tokos_eval_fan_level(uno_ok, snap.fan_rpm, snap.fan_target_rpm);
        char res[128];
        snprintf(res, sizeof(res),
                 "{\"bed\":\"%c\",\"fan\":\"%c\",\"hotend\":\"%c\",\"sampled_at\":%lld}",
                 bed_lvl, fan_lvl, hot_lvl, (long long)snap.timestamp_ms);
        send_ack_envelope(cfg, command_id, "DONE", NULL, res);
    } else if (strcmp(cmd, "SHAPE_CHECK") == 0) {
        send_ack_envelope(cfg, command_id, "DONE", NULL, "{\"confidence\":0,\"shape\":\"U\"}");
    } else if (strcmp(cmd, "PAUSE") == 0) {
        tokos_state_set_flags(TOKOS_FLAG_PAUSED);
        telemetry_push_now();
        send_ack_envelope(cfg, command_id, "DONE", NULL, NULL);
    } else if (strcmp(cmd, "RESUME") == 0) {
        tokos_state_clear_flags(TOKOS_FLAG_PAUSED);
        telemetry_push_now();
        send_ack_envelope(cfg, command_id, "DONE", NULL, NULL);
    } else if (strcmp(cmd, "STOP") == 0) {
        gcode_streamer_cancel();
        printer_interface_send_line("M410", 100);
        printer_interface_send_line("M104 S0", 100);
        printer_interface_send_line("M140 S0", 100);
        printer_interface_send_line("M107", 100);
        tokos_state_clear_flags(TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED);
        tokos_state_set_flags(TOKOS_FLAG_CANCELED);
        telemetry_push_now();
        send_ack_envelope(cfg, command_id, "DONE", NULL, NULL);
    } else if (strcmp(cmd, "ACK_TERMINAL") == 0) {
        tokos_state_clear_flags(
            TOKOS_FLAG_DONE | TOKOS_FLAG_FAILED | TOKOS_FLAG_CANCELED |
            TOKOS_FLAG_MALFORMED | TOKOS_FLAG_JOB_ACCEPTED | TOKOS_FLAG_JOB_STARTED | TOKOS_FLAG_PAUSED
        );
        telemetry_push_now();
        send_ack_envelope(cfg, command_id, "DONE", NULL, NULL);
    } else if (strcmp(cmd, "SET_CONFIG") == 0) {
        telemetry_push_now();
        send_ack_envelope(cfg, command_id, "DONE", NULL, NULL);
    } else if (strcmp(cmd, "PRINT_START") == 0) {
        char job_id[48] = {0};
        char file_url[256] = {0};
        int64_t lines_total = 0;
        json_extract_string(env_json, "job_id", job_id, sizeof(job_id));
        json_extract_string(env_json, "file_url", file_url, sizeof(file_url));
        json_extract_int64(env_json, "lines_total", &lines_total);
        tokos_state_clear_flags(TOKOS_FLAG_DONE | TOKOS_FLAG_FAILED | TOKOS_FLAG_CANCELED);
        if (file_url[0] != '\0' && gcode_streamer_start_job(job_id, file_url, (uint32_t)lines_total)) {
            tokos_state_set_flags(TOKOS_FLAG_JOB_ACCEPTED);
            telemetry_push_now();
            send_ack_envelope(cfg, command_id, "ACCEPTED", NULL, NULL);
        } else {
            send_ack_envelope(cfg, command_id, "REJECTED", "MALFORMED", NULL);
        }
    } else {
        send_ack_envelope(cfg, command_id, "REJECTED", "UNSUPPORTED", NULL);
    }
}

static esp_err_t push_command_handler(httpd_req_t *req) {
    char buf[1024];
    int total = req->content_len;
    if (total <= 0 || total >= (int)sizeof(buf)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid command payload");
        return ESP_FAIL;
    }
    int received = 0;
    while (received < total) {
        int r = httpd_req_recv(req, buf + received, total - received);
        if (r <= 0) {
            return ESP_FAIL;
        }
        received += r;
    }
    buf[received] = '\0';

    const tokos_net_config_t *cfg = network_manager_get_config();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"accepted\":true}");
    handle_command_json(cfg, buf);
    return ESP_OK;
}

void command_client_start(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 8081;
    config.stack_size = 8192;
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t cmd_uri = {
            .uri = "/command",
            .method = HTTP_POST,
            .handler = push_command_handler,
            .user_ctx = NULL,
        };
        httpd_register_uri_handler(server, &cmd_uri);
        ESP_LOGI(TAG, "Listening for non-blocking server command pushes on :8081/command");
    } else {
        ESP_LOGE(TAG, "Failed to start push command HTTP server on :8081");
    }
}
