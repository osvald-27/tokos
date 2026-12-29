#pragma once
#include <stddef.h>
#include <stdint.h>
#include "shape_evaluator.h"

#define VISION_SOF 0xA5

enum {
    VISION_MSG_HELLO         = 0x01,
    VISION_MSG_SET_REFERENCE = 0x02,
    VISION_MSG_LAYER_UPDATE  = 0x03,
    VISION_MSG_START_WATCH   = 0x04,
    VISION_MSG_STOP_WATCH    = 0x05,
    VISION_MSG_DETECTION     = 0x10,
    VISION_MSG_CAM_STATUS    = 0x11,
    VISION_MSG_ERROR         = 0x7F,
};

uint16_t vision_crc16_ccitt(const uint8_t *data, size_t len);
void vision_link_start(void);
void vision_link_send_detection(const tokos_detection_t *det);
void vision_link_send_status(uint8_t link_ok, uint8_t fps, uint8_t last_err);
