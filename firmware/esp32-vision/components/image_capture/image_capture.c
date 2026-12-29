#include "image_capture.h"
#include <string.h>

bool image_capture_extract_mask(
    const tokos_cam_frame_t *frame,
    uint8_t target_w,
    uint8_t target_h,
    tokos_captured_mask_t *out_mask
) {
    if (!frame || !frame->pixels || !out_mask) return false;
    if (target_w == 0 || target_h == 0 || target_w > TOKOS_MAX_MASK_W || target_h > TOKOS_MAX_MASK_H) {
        return false;
    }

    memset(out_mask, 0, sizeof(*out_mask));
    out_mask->mask_w = target_w;
    out_mask->mask_h = target_h;

    size_t total_px = (size_t)frame->width * (size_t)frame->height;
    if (total_px == 0 || frame->len < total_px) return false;

    uint64_t sum = 0;
    for (size_t i = 0; i < total_px; i++) {
        sum += frame->pixels[i];
    }
    uint8_t mean = (uint8_t)(sum / total_px);
    out_mask->mean_luma = mean;

    // Rule 3: dark (< 18) or blown-out/blocked (> 245) frames cannot be judged -> 'U'
    if (mean < 18 || mean > 245) {
        out_mask->valid_lighting = false;
        return true;
    }
    out_mask->valid_lighting = true;

    // Adaptive foreground threshold above bed background
    uint8_t thresh = (mean < 215) ? (uint8_t)(mean + 25) : 240;

    for (uint8_t y = 0; y < target_h; y++) {
        uint16_t src_y = (uint16_t)(((uint32_t)y * frame->height) / target_h);
        for (uint8_t x = 0; x < target_w; x++) {
            uint16_t src_x = (uint16_t)(((uint32_t)x * frame->width) / target_w);
            uint8_t px = frame->pixels[(size_t)src_y * frame->width + src_x];
            if (px >= thresh) {
                size_t bit_idx = (size_t)y * target_w + x;
                out_mask->packed_mask[bit_idx >> 3] |= (uint8_t)(1U << (bit_idx & 7U));
            }
        }
    }
    return true;
}
