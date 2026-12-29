#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "camera_driver.h"
#include "image_capture.h"
#include "shape_evaluator.h"
#include "vision_link.h"

static const char *TAG = "TOKOS_VISION";

void app_main(void) {
    ESP_LOGI(TAG, "Tokos ESP32-Vision starting");
    shape_evaluator_reset();

    if (!camera_driver_init()) {
        ESP_LOGE(TAG, "Camera initialization failed");
        return;
    }

    vision_link_start();

    uint32_t tick_count = 0;
    while (true) {
        tokos_cam_frame_t frame;
        if (camera_driver_acquire(&frame)) {
            tokos_captured_mask_t mask;
            if (image_capture_extract_mask(&frame, 32, 32, &mask)) {
                tokos_detection_t det = shape_evaluator_step(&mask);
                if (shape_evaluator_is_watching()) {
                    vision_link_send_detection(&det);
                }
            }
            // Always release frame buffer immediately to prevent PSRAM exhaustion
            camera_driver_release(&frame);
        }

        if ((++tick_count % 10U) == 0U) {
            vision_link_send_status(camera_driver_is_hardware_fitted() ? 1 : 0, 5, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
