#include "camera_driver.h"
#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"

#if __has_include("esp_camera.h")
#include "esp_camera.h"
#define HAS_ESP_CAMERA 1
#else
#define HAS_ESP_CAMERA 0
#endif

static const char *TAG = "CAM_DRV";
static bool s_inited = false;
static bool s_hw_fitted = false;
static uint8_t *s_fallback_buf = NULL;

#define FALLBACK_W 160
#define FALLBACK_H 120

bool camera_driver_init(void) {
    if (s_inited) return true;

#if HAS_ESP_CAMERA
    // AI-Thinker ESP32-CAM pin mapping
    camera_config_t cfg = {
        .pin_pwdn     = 32,
        .pin_reset    = -1,
        .pin_xclk     = 0,
        .pin_sccb_sda = 26,
        .pin_sccb_scl = 27,
        .pin_d7       = 35,
        .pin_d6       = 34,
        .pin_d5       = 39,
        .pin_d4       = 36,
        .pin_d3       = 21,
        .pin_d2       = 19,
        .pin_d1       = 18,
        .pin_d0       = 5,
        .pin_vsync    = 25,
        .pin_href     = 23,
        .pin_pclk     = 22,
        .xclk_freq_hz = 20000000,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_GRAYSCALE,
        .frame_size   = FRAMESIZE_QQVGA, // 160x120 = 19.2 KB/frame, zero OOM risk
        .jpeg_quality = 12,
        .fb_count     = 2,
        .grab_mode    = CAMERA_GRAB_LATEST,
    };
    if (esp_camera_init(&cfg) == ESP_OK) {
        s_hw_fitted = true;
        s_inited = true;
        ESP_LOGI(TAG, "OV2640 camera initialized (160x120 GRAYSCALE, double-buffered)");
        return true;
    }
    ESP_LOGW(TAG, "OV2640 probe failed; using static fallback buffer");
#endif

    s_fallback_buf = heap_caps_calloc(1, FALLBACK_W * FALLBACK_H, MALLOC_CAP_8BIT);
    if (!s_fallback_buf) {
        ESP_LOGE(TAG, "Failed to allocate fallback frame buffer");
        return false;
    }
    // Default dark scene so Rule 3 reports 'U' when sensor is absent
    memset(s_fallback_buf, 0, FALLBACK_W * FALLBACK_H);
    s_hw_fitted = false;
    s_inited = true;
    return true;
}

bool camera_driver_acquire(tokos_cam_frame_t *out_frame) {
    if (!s_inited || !out_frame) return false;
    memset(out_frame, 0, sizeof(*out_frame));

#if HAS_ESP_CAMERA
    if (s_hw_fitted) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG, "esp_camera_fb_get() returned NULL");
            return false;
        }
        out_frame->pixels = fb->buf;
        out_frame->len = fb->len;
        out_frame->width = (uint16_t)fb->width;
        out_frame->height = (uint16_t)fb->height;
        out_frame->internal_handle = fb;
        return true;
    }
#endif

    out_frame->pixels = s_fallback_buf;
    out_frame->len = FALLBACK_W * FALLBACK_H;
    out_frame->width = FALLBACK_W;
    out_frame->height = FALLBACK_H;
    out_frame->internal_handle = NULL;
    return true;
}

void camera_driver_release(tokos_cam_frame_t *frame) {
    if (!frame) return;
#if HAS_ESP_CAMERA
    if (frame->internal_handle != NULL) {
        esp_camera_fb_return((camera_fb_t *)frame->internal_handle);
    }
#endif
    memset(frame, 0, sizeof(*frame));
}

bool camera_driver_is_hardware_fitted(void) {
    return s_hw_fitted;
}
