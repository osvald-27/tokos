#pragma once
#include <stdint.h>

// Generated from contracts/enums/printer-flags.yaml
enum {
    TOKOS_FLAG_POWER_ON       = (1U << 0),
    TOKOS_FLAG_HCHECK_RUNNING = (1U << 1),
    TOKOS_FLAG_HCHECK_PASSED  = (1U << 2),
    TOKOS_FLAG_JOB_ACCEPTED   = (1U << 3),
    TOKOS_FLAG_JOB_STARTED    = (1U << 4),
    TOKOS_FLAG_PAUSED         = (1U << 5),
    TOKOS_FLAG_FAULT          = (1U << 6),
    TOKOS_FLAG_DONE           = (1U << 7),
    TOKOS_FLAG_FAILED         = (1U << 8),
    TOKOS_FLAG_CANCELED       = (1U << 9),
    TOKOS_FLAG_MALFORMED      = (1U << 10),
    TOKOS_FLAG_SAFETY_LATCH   = (1U << 11),
    TOKOS_FLAG_UNO_LINK_OK    = (1U << 12),
    TOKOS_FLAG_CAM_LINK_OK    = (1U << 13),
    TOKOS_FLAG_WIFI_UP        = (1U << 14),
    TOKOS_FLAG_CLOUD_OK       = (1U << 15),
};

typedef enum {
    TOKOS_STATUS_OFF = 0,
    TOKOS_STATUS_H_CHECK,
    TOKOS_STATUS_IDLE,
    TOKOS_STATUS_INIT,
    TOKOS_STATUS_PRINTING,
    TOKOS_STATUS_PAUSED,
    TOKOS_STATUS_FAULT,
    TOKOS_STATUS_COMPLETED,
    TOKOS_STATUS_FAILED,
    TOKOS_STATUS_CANCELED,
    TOKOS_STATUS_OFFLINE,
    TOKOS_STATUS_UNKNOWN,
} tokos_printer_status_t;

tokos_printer_status_t tokos_compute_status(uint16_t flags);
const char *tokos_status_str(tokos_printer_status_t status);
