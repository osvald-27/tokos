#include "printer_interface.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "tokos_state.h"

#define UNO_UART_NUM   UART_NUM_2
#define UNO_TX_PIN     GPIO_NUM_17
#define UNO_RX_PIN     GPIO_NUM_16
#define UNO_BAUD_RATE  9600
#define RX_BUF_SIZE    256

static const char *TAG = "PRINTER_IF";
static SemaphoreHandle_t s_uart_mutex = NULL;
static SemaphoreHandle_t s_ok_sem = NULL;
static volatile bool s_last_cmd_halted = false;
static volatile int s_resend_line = -1;
static int64_t s_last_uno_reply_ms = 0;

static uint8_t xor_checksum(const char *s, size_t n) {
    uint8_t v = 0;
    for (size_t i = 0; i < n; i++) {
        v ^= (uint8_t)s[i];
    }
    return v;
}

static void parse_uno_line(const char *line) {
    s_last_uno_reply_ms = esp_timer_get_time() / 1000LL;

    if (strncmp(line, "Resend:", 7) == 0) {
        s_resend_line = atoi(line + 7);
        return;
    }

    if (strncmp(line, "Error:", 6) == 0) {
        ESP_LOGE(TAG, "UNO fault report: %s", line);
        tokos_state_set_flags(TOKOS_FLAG_UNO_LINK_OK | TOKOS_FLAG_FAULT);
        if (strstr(line, "halted") != NULL && s_ok_sem) {
            s_last_cmd_halted = true;
            xSemaphoreGive(s_ok_sem);
        }
        return;
    }

    const char *t_ptr = strstr(line, "T:");
    if (t_ptr != NULL) {
        float hot = 0.0f, hot_t = 0.0f, bed = 0.0f, bed_t = 0.0f;
        int duty = 0, bduty = 0, fan_rpm = 0, fan_target = 0;
        char state_char = 'R';
        int matched = sscanf(
            t_ptr,
            "T:%f /%f B:%f /%f @:%d B@:%d F:%d /%d S:%c",
            &hot, &hot_t, &bed, &bed_t, &duty, &bduty, &fan_rpm, &fan_target, &state_char
        );
        if (matched >= 4) {
            tokos_state_update_uno_telemetry(
                hot, hot_t, bed, bed_t,
                (float)fan_rpm, (float)fan_target,
                (state_char == 'H')
            );
        }
        // M105 replies start with "ok T:..." -> do NOT release command flow-control semaphore
        return;
    }

    if (strcmp(line, "ok") == 0 && s_ok_sem) {
        xSemaphoreGive(s_ok_sem);
    }
}

bool printer_interface_send_line(const char *cmd, int timeout_ms) {
    if (!s_uart_mutex || !cmd) return false;
    if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return false;
    }
    uart_write_bytes(UNO_UART_NUM, cmd, strlen(cmd));
    uart_write_bytes(UNO_UART_NUM, "\n", 1);
    xSemaphoreGive(s_uart_mutex);
    return true;
}

bool printer_interface_send_checked_line(int line_no, const char *gcode, int timeout_ms) {
    if (!s_uart_mutex || !s_ok_sem || !gcode) return false;

    char body[64];
    int blen = snprintf(body, sizeof(body), "N%d %s", line_no, gcode);
    if (blen <= 0 || blen >= (int)sizeof(body)) return false;
    uint8_t cs = xor_checksum(body, (size_t)blen);

    char framed[76];
    int flen = snprintf(framed, sizeof(framed), "%s*%u\n", body, (unsigned int)cs);
    if (flen <= 0 || flen >= (int)sizeof(framed)) return false;

    for (int attempt = 0; attempt < 3; attempt++) {
        xSemaphoreTake(s_ok_sem, 0);
        s_last_cmd_halted = false;
        s_resend_line = -1;

        if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(500)) != pdTRUE) {
            return false;
        }
        uart_write_bytes(UNO_UART_NUM, framed, (size_t)flen);
        xSemaphoreGive(s_uart_mutex);

        if (xSemaphoreTake(s_ok_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
            if (s_last_cmd_halted) return false;
            if (s_resend_line >= 0) continue;
            return true;
        }
    }
    return false;
}

static void uno_poll_task(void *arg) {
    char line[128];
    size_t line_len = 0;
    uint8_t rx_chunk[64];
    int64_t next_m105_ms = 0;

    while (true) {
        int64_t now = esp_timer_get_time() / 1000LL;

        if (now >= next_m105_ms) {
            next_m105_ms = now + 1000LL;
            printer_interface_send_line("M105", 100);
        }

        int len = uart_read_bytes(UNO_UART_NUM, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(50));
        for (int i = 0; i < len; i++) {
            char c = (char)rx_chunk[i];
            if (c == '\r') continue;
            if (c == '\n') {
                line[line_len] = '\0';
                if (line_len > 0) {
                    parse_uno_line(line);
                }
                line_len = 0;
            } else if (line_len + 1 < sizeof(line)) {
                line[line_len++] = c;
            } else {
                line_len = 0;
            }
        }

        if (s_last_uno_reply_ms > 0 && (now - s_last_uno_reply_ms) > 3500LL) {
            tokos_state_mark_uno_lost();
        }
    }
}

void printer_interface_start(void) {
    s_uart_mutex = xSemaphoreCreateMutex();
    s_ok_sem = xSemaphoreCreateBinary();
    uart_config_t cfg = {
        .baud_rate = UNO_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UNO_UART_NUM, RX_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UNO_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UNO_UART_NUM, UNO_TX_PIN, UNO_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UART2 initialized at %d baud (TX=GPIO%d, RX=GPIO%d)", UNO_BAUD_RATE, UNO_TX_PIN, UNO_RX_PIN);
    xTaskCreate(uno_poll_task, "uno_poll_task", 4096, NULL, 6, NULL);
}
