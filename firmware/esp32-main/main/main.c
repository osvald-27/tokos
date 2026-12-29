#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "secrets.h"
#include "tokos_state.h"
#include "printer_interface.h"
#include "network_manager.h"
#include "telemetry.h"
#include "command_client.h"
#include "fault_manager.h"

static const char *TAG = "TOKOS_MAIN";

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "Tokos ESP32-Main gateway starting (target=%s)", TOKOS_SERVER_URL);

    tokos_state_init(TOKOS_CAM_FITTED != 0);
    printer_interface_start();
    fault_manager_start();

    tokos_net_config_t net_cfg = {
        .wifi_ssid  = TOKOS_WIFI_SSID,
        .wifi_pass  = TOKOS_WIFI_PASS,
        .server_url = TOKOS_SERVER_URL,
        .device_id  = TOKOS_DEVICE_ID,
        .device_key = TOKOS_DEVICE_KEY,
    };
    network_manager_start(&net_cfg);
    telemetry_publisher_start();
    command_client_start();
}
