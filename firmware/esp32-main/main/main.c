#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "TOKOS_MAIN";

static void system_supervisor_task(void *arg)
{
    while (true) {
        ESP_LOGI(TAG, "System supervisor active");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "TOKOS ESP32 main controller starting");

    BaseType_t result = xTaskCreate(
        system_supervisor_task,
        "system_supervisor",
        4096,
        NULL,
        5,
        NULL
    );

    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create system supervisor task");
        abort();
    }
}
