#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    const uint8_t *pixels;
    size_t len;
    uint16_t width;
    uint16_t height;
    void *internal_handle;
} tokos_cam_frame_t;

bool camera_driver_init(void);
bool camera_driver_acquire(tokos_cam_frame_t *out_frame);
void camera_driver_release(tokos_cam_frame_t *frame);
bool camera_driver_is_hardware_fitted(void);
