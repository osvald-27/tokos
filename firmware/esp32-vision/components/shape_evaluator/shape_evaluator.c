#include "shape_evaluator.h"
#include <string.h>

static bool s_has_ref = false;
static bool s_watching = false;
static uint16_t s_layer_count = 0;
static uint8_t s_mask_w = 0;
static uint8_t s_mask_h = 0;
static uint8_t s_confirm_frames = 3;
static uint16_t s_cur_layer = 0;
static uint8_t s_malformed_streak = 0;
static uint8_t s_ref_masks[TOKOS_MAX_LAYERS][TOKOS_MAX_MASK_BYTES];

void shape_evaluator_reset(void) {
    s_has_ref = false;
    s_watching = false;
    s_layer_count = 0;
    s_cur_layer = 0;
    s_malformed_streak = 0;
    memset(s_ref_masks, 0, sizeof(s_ref_masks));
}

bool shape_evaluator_set_reference(
    uint16_t layer_count,
    uint8_t mask_w,
    uint8_t mask_h,
    uint8_t confirm_frames,
    const uint8_t *packed_masks,
    size_t packed_len
) {
    if (layer_count == 0 || layer_count > TOKOS_MAX_LAYERS) return false;
    if (mask_w == 0 || mask_h == 0 || mask_w > TOKOS_MAX_MASK_W || mask_h > TOKOS_MAX_MASK_H) return false;

    size_t bytes_per_layer = ((size_t)mask_w * (size_t)mask_h + 7U) / 8U;
    if (packed_len < bytes_per_layer * layer_count || !packed_masks) return false;

    shape_evaluator_reset();
    s_layer_count = layer_count;
    s_mask_w = mask_w;
    s_mask_h = mask_h;
    s_confirm_frames = (confirm_frames > 0) ? confirm_frames : 3;

    for (uint16_t i = 0; i < layer_count; i++) {
        memcpy(s_ref_masks[i], packed_masks + (i * bytes_per_layer), bytes_per_layer);
    }
    s_has_ref = true;
    return true;
}

void shape_evaluator_set_layer(uint16_t layer_index, uint16_t z_hundredths_mm) {
    (void)z_hundredths_mm;
    if (layer_index < s_layer_count) {
        s_cur_layer = layer_index;
    }
}

void shape_evaluator_set_watching(bool watching, uint32_t job_id) {
    (void)job_id;
    s_watching = watching;
    s_malformed_streak = 0;
}

bool shape_evaluator_is_watching(void) {
    return s_watching;
}

tokos_detection_t shape_evaluator_step(const tokos_captured_mask_t *captured) {
    tokos_detection_t det = {
        .shape = 'U',
        .confidence = 0,
        .layer_index = s_cur_layer,
        .defect_category = DEFECT_NONE,
    };

    // Rule 3: if dark, blocked, or no reference mask loaded -> 'U', never 'S'
    if (!s_has_ref || !s_watching || !captured || !captured->valid_lighting) {
        s_malformed_streak = 0;
        if (captured && !captured->valid_lighting) {
            det.defect_category = DEFECT_OCCLUDED;
        }
        return det;
    }

    const uint8_t *ref = s_ref_masks[s_cur_layer];
    const uint8_t *obs = captured->packed_mask;
    size_t total_bits = (size_t)s_mask_w * (size_t)s_mask_h;

    uint32_t intersection = 0;
    uint32_t union_bits = 0;
    uint32_t ref_bits = 0;
    uint32_t spill_bits = 0;

    for (size_t b = 0; b < total_bits; b++) {
        uint8_t r = (ref[b >> 3] >> (b & 7U)) & 1U;
        uint8_t o = (obs[b >> 3] >> (b & 7U)) & 1U;
        if (r) ref_bits++;
        if (r && o) intersection++;
        if (r || o) union_bits++;
        if (!r && o) spill_bits++;
    }

    if (union_bits == 0) {
        det.shape = 'S';
        det.confidence = 90;
        s_malformed_streak = 0;
        return det;
    }

    uint32_t iou_pct = (intersection * 100U) / union_bits;
    uint32_t spill_pct = (ref_bits > 0) ? ((spill_bits * 100U) / ref_bits) : (spill_bits > 0 ? 100U : 0U);

    bool frame_malformed = (iou_pct < 55U) || (spill_pct > 45U);
    if (frame_malformed) {
        s_malformed_streak++;
        uint8_t conf = (uint8_t)(100U - (iou_pct > 100U ? 100U : iou_pct));
        if (conf < 50U) conf = 50U;

        // Rule 2: send 'M' only after confirm_frames consecutive frames agree
        if (s_malformed_streak >= s_confirm_frames) {
            det.shape = 'M';
            det.confidence = conf;
            det.defect_category = (spill_pct > 45U) ? DEFECT_SPAGHETTI : DEFECT_UNDER_EXT;
        } else {
            det.shape = 'U';
            det.confidence = conf;
        }
    } else {
        s_malformed_streak = 0;
        det.shape = 'S';
        det.confidence = (uint8_t)(iou_pct > 100U ? 100U : iou_pct);
        det.defect_category = DEFECT_NONE;
    }

    return det;
}
