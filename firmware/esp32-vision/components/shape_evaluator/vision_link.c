#include "vision_link.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define VISION_UART_NUM  UART_NUM_1
#define VISION_TX_PIN    GPIO_NUM_14
#define VISION_RX_PIN    GPIO_NUM_15
#define VISION_BAUD_RATE 115200

static const char *TAG = "VISION_LINK";
static SemaphoreHandle_t s_tx_mutex = NULL;
static uint8_t s_tx_seq = 0;

uint16_t vision_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void send_frame(uint8_t type, const uint8_t *payload, uint16_t len) {
    if (!s_tx_mutex) return;
    if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;

    uint8_t hdr[5];
    uint8_t seq = s_tx_seq++;
    hdr[0] = VISION_SOF;
    hdr[1] = (uint8_t)(len & 0xFF);
    hdr[2] = (uint8_t)((len >> 8) & 0xFF);
    hdr[3] = type;
    hdr[4] = seq;

    // CRC16 over TYPE, SEQ and PAYLOAD
    uint16_t crc = 0xFFFF;
    uint8_t meta[2] = {type, seq};
    for (int i = 0; i < 2; i++) {
        crc ^= (uint16_t)meta[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)payload[i] << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }

    uint8_t tail[2] = {(uint8_t)(crc & 0xFF), (uint8_t)((crc >> 8) & 0xFF)};
    uart_write_bytes(VISION_UART_NUM, (const char *)hdr, sizeof(hdr));
    if (len > 0 && payload) {
        uart_write_bytes(VISION_UART_NUM, (const char *)payload, len);
    }
    uart_write_bytes(VISION_UART_NUM, (const char *)tail, sizeof(tail));
    xSemaphoreGive(s_tx_mutex);
}

void vision_link_send_detection(const tokos_detection_t *det) {
    if (!det) return;
    uint8_t payload[5] = {
        (uint8_t)det->shape,
        det->confidence,
        (uint8_t)(det->layer_index & 0xFF),
        (uint8_t)((det->layer_index >> 8) & 0xFF),
        det->defect_category,
    };
    send_frame(VISION_MSG_DETECTION, payload, sizeof(payload));
}

void vision_link_send_status(uint8_t link_ok, uint8_t fps, uint8_t last_err) {
    uint8_t payload[3] = {link_ok, fps, last_err};
    send_frame(VISION_MSG_CAM_STATUS, payload, sizeof(payload));
}

static void handle_rx_frame(uint8_t type, const uint8_t *payload, uint16_t len) {
    if (type == VISION_MSG_SET_REFERENCE && len >= 5) {
        uint16_t layer_count = (uint16_t)(payload[0] | (payload[1] << 8));
        uint8_t mask_w = payload[2];
        uint8_t mask_h = payload[3];
        uint8_t confirm = payload[4];
        bool ok = shape_evaluator_set_reference(layer_count, mask_w, mask_h, confirm, payload + 5, len - 5);
        if (!ok) {
            uint8_t err = 1;
            send_frame(VISION_MSG_ERROR, &err, 1);
        }
    } else if (type == VISION_MSG_LAYER_UPDATE && len >= 4) {
        uint16_t layer_idx = (uint16_t)(payload[0] | (payload[1] << 8));
        uint16_t z_mm100 = (uint16_t)(payload[2] | (payload[3] << 8));
        shape_evaluator_set_layer(layer_idx, z_mm100);
    } else if (type == VISION_MSG_START_WATCH && len >= 4) {
        uint32_t job_id = (uint32_t)payload[0] | ((uint32_t)payload[1] << 8) |
                          ((uint32_t)payload[2] << 16) | ((uint32_t)payload[3] << 24);
        shape_evaluator_set_watching(true, job_id);
    } else if (type == VISION_MSG_STOP_WATCH) {
        shape_evaluator_set_watching(false, 0);
    }
}

static void vision_rx_task(void *arg) {
    static uint8_t rx_buf[1024];
    size_t rx_len = 0;

    // Send HELLO on boot: version=1, caps=0x01 (on-device silhouette check)
    uint8_t hello[2] = {1, 0x01};
    send_frame(VISION_MSG_HELLO, hello, sizeof(hello));

    while (true) {
        uint8_t chunk[64];
        int n = uart_read_bytes(VISION_UART_NUM, chunk, sizeof(chunk), pdMS_TO_TICKS(50));
        for (int i = 0; i < n; i++) {
            if (rx_len < sizeof(rx_buf)) {
                rx_buf[rx_len++] = chunk[i];
            } else {
                rx_len = 0;
            }
        }

        // Resynchronize on SOF = 0xA5
        while (rx_len > 0 && rx_buf[0] != VISION_SOF) {
            memmove(rx_buf, rx_buf + 1, --rx_len);
        }
        if (rx_len < 7) continue;

        uint16_t plen = (uint16_t)(rx_buf[1] | (rx_buf[2] << 8));
        size_t frame_len = (size_t)plen + 7U;
        if (frame_len > sizeof(rx_buf)) {
            memmove(rx_buf, rx_buf + 1, --rx_len);
            continue;
        }
        if (rx_len < frame_len) continue;

        uint16_t rx_crc = (uint16_t)(rx_buf[5 + plen] | (rx_buf[6 + plen] << 8));
        uint16_t calc_crc = vision_crc16_ccitt(rx_buf + 3, (size_t)plen + 2U);
        if (rx_crc == calc_crc) {
            handle_rx_frame(rx_buf[3], rx_buf + 5, plen);
            memmove(rx_buf, rx_buf + frame_len, rx_len - frame_len);
            rx_len -= frame_len;
        } else {
            // Bad CRC: drop SOF and resync on next 0xA5
            memmove(rx_buf, rx_buf + 1, --rx_len);
        }
    }
}

void vision_link_start(void) {
    s_tx_mutex = xSemaphoreCreateMutex();
    uart_config_t cfg = {
        .baud_rate = VISION_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(VISION_UART_NUM, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(VISION_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(VISION_UART_NUM, VISION_TX_PIN, VISION_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "Vision UART1 active at %d baud", VISION_BAUD_RATE);
    xTaskCreate(vision_rx_task, "vision_rx_task", 4096, NULL, 5, NULL);
}
