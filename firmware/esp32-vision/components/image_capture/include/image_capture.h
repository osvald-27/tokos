#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "camera_driver.h"

#define TOKOS_MAX_MASK_W 64
#define TOKOS_MAX_MASK_H 64
#define TOKOS_MAX_MASK_BYTES ((TOKOS_MAX_MASK_W * TOKOS_MAX_MASK_H + 7) / 8)

typedef struct {
    bool valid_lighting;
    uint8_t mean_luma;
    uint8_t mask_w;
    uint8_t mask_h;
    uint8_t packed_mask[TOKOS_MAX_MASK_BYTES];
} tokos_captured_mask_t;

bool image_capture_extract_mask(
    const tokos_cam_frame_t *frame,
    uint8_t target_w,
    uint8_t target_h,
    tokos_captured_mask_t *out_mask
);
