#include "network_manager.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "tokos_state.h"

static const char *TAG = "NET_MGR";
static tokos_net_config_t s_cfg;
static volatile bool s_wifi_connected = false;
static volatile bool s_should_reconnect = false;
static uint32_t s_backoff_ms = 1000;

const tokos_net_config_t *network_manager_get_config(void) {
    return &s_cfg;
}

static esp_err_t healthz_http_event(esp_http_client_event_t *evt) {
    if (evt->event_id == HTTP_EVENT_ON_HEADER && evt->header_key && evt->header_value) {
        if (strcasecmp(evt->header_key, "X-Server-Time") == 0) {
            int64_t ts = strtoll(evt->header_value, NULL, 10);
            tokos_state_sync_server_time(ts);
        }
    }
    return ESP_OK;
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_wifi_connected = false;
        s_should_reconnect = true;
        tokos_state_clear_flags(TOKOS_FLAG_WIFI_UP | TOKOS_FLAG_CLOUD_OK);
        tokos_state_set_wifi_rssi(-127);
        ESP_LOGW(TAG, "Wi-Fi disconnected; backing off %lu ms before retry", (unsigned long)s_backoff_ms);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        s_wifi_connected = true;
        s_should_reconnect = false;
        s_backoff_ms = 1000;
        tokos_state_set_flags(TOKOS_FLAG_WIFI_UP);
        ESP_LOGI(TAG, "Wi-Fi connected! IP: " IPSTR, IP2STR(&ev->ip_info.ip));
    }
}

static void probe_healthz(void) {
    char url[192];
    snprintf(url, sizeof(url), "%s/healthz", s_cfg.server_url);

    esp_http_client_config_t http_cfg = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 3000,
        .event_handler = healthz_http_event,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (!client) return;

    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err == ESP_OK && status == 200) {
        tokos_state_set_flags(TOKOS_FLAG_CLOUD_OK);
    } else {
        tokos_state_clear_flags(TOKOS_FLAG_CLOUD_OK);
    }
}

static void network_supervisor_task(void *arg) {
    while (true) {
        if (s_should_reconnect && !s_wifi_connected) {
            s_should_reconnect = false;
            vTaskDelay(pdMS_TO_TICKS(s_backoff_ms));
            if (s_backoff_ms < 30000) {
                s_backoff_ms *= 2;
                if (s_backoff_ms > 30000) s_backoff_ms = 30000;
            }
            esp_wifi_connect();
            continue;
        }

        if (s_wifi_connected) {
            wifi_ap_record_t ap_info;
            if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
                tokos_state_set_wifi_rssi(ap_info.rssi);
            }
            probe_healthz();
        }

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void network_manager_start(const tokos_net_config_t *cfg) {
    s_cfg = *cfg;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.sta.ssid, s_cfg.wifi_ssid, sizeof(wifi_cfg.sta.ssid) - 1);
    strncpy((char *)wifi_cfg.sta.password, s_cfg.wifi_pass, sizeof(wifi_cfg.sta.password) - 1);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    xTaskCreate(network_supervisor_task, "net_supervisor", 4096, NULL, 4, NULL);
}
