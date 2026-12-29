#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "image_capture.h"

#define TOKOS_MAX_LAYERS 64

typedef enum {
    DEFECT_NONE        = 0,
    DEFECT_SPAGHETTI   = 1,
    DEFECT_SHIFT       = 2,
    DEFECT_UNDER_EXT   = 3,
    DEFECT_OCCLUDED    = 4,
} tokos_defect_cat_t;

typedef struct {
    char shape;              // 'S', 'M', or 'U'
    uint8_t confidence;      // 0..100
    uint16_t layer_index;
    uint8_t defect_category;
} tokos_detection_t;

void shape_evaluator_reset(void);
bool shape_evaluator_set_reference(
    uint16_t layer_count,
    uint8_t mask_w,
    uint8_t mask_h,
    uint8_t confirm_frames,
    const uint8_t *packed_masks,
    size_t packed_len
);
void shape_evaluator_set_layer(uint16_t layer_index, uint16_t z_hundredths_mm);
void shape_evaluator_set_watching(bool watching, uint32_t job_id);
bool shape_evaluator_is_watching(void);

tokos_detection_t shape_evaluator_step(const tokos_captured_mask_t *captured);
