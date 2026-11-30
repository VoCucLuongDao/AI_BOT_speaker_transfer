#include "console.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bt_link.h"
#include "config.h"

/* Sequence cua phan hoi TCP hien tai (do task nhan lenh dat). */
static uint8_t s_reply_mac[6];
static uint8_t s_reply_seq;
static volatile bool s_reply_active;

void console_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = CONSOLE_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART_NUM, 1024, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CONSOLE_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(CONSOLE_UART_NUM, CONSOLE_UART_TX_PIN,
                                 CONSOLE_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

void console_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    size_t len = (n < (int)sizeof(buf)) ? (size_t)n : sizeof(buf) - 1;
    uart_write_bytes(CONSOLE_UART_NUM, buf, len);

    /* Neu dang phuc vu 1 lenh TCP thi moi dong in ra cung duoc gui ve
     * ESP32-S3 de hien thi tren console cua no. */
    if (s_reply_active) {
        char line[BT_LINK_TEXT_LEN];
        size_t copy = len < sizeof(line) - 1 ? len : sizeof(line) - 1;
        memcpy(line, buf, copy);
        line[copy] = '\0';
        while (copy > 0 && (line[copy - 1] == '\r' || line[copy - 1] == '\n')) {
            line[--copy] = '\0';
        }
        if (copy > 0) {
            bt_link_send_status(s_reply_mac, s_reply_seq, line);
            /* Pace status lines while a long reply is being streamed over TCP. */
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

void console_flush_rx(void)
{
    uint8_t tmp[64];
    /* Doc bo byte dang nam trong buffer RX. Gioi han so vong lap: neu chan RX
     * co nhieu lien tuc thi van thoat ra, khong lam treo chuong trinh. */
    for (int i = 0; i < 32; i++) {
        if (uart_read_bytes(CONSOLE_UART_NUM, tmp, sizeof(tmp), 0) <= 0) {
            break;
        }
    }
}

/* Ky tu duoc chap nhan trong dong lenh va cac tham so so. */
static bool is_command_char(uint8_t ch)
{
    if (ch >= '0' && ch <= '9') return true;
    if (ch >= 'a' && ch <= 'z') return true;
    if (ch >= 'A' && ch <= 'Z') return true;
    return ch == ' ' || ch == '-' || ch == '_' || ch == ':' || ch == '.';
}

/* Doc 1 dong tu console UART. Tra ve 1 khi co dong hop le, 0 khi het thoi gian cho.
 *
 * Nhieu dien tren chan RX sinh ra byte rac (ke ca backspace) lam sai lenh.
 * Moi byte khong nam trong tap ky tu lenh deu huy dong dang go va bat dau
 * lai tu dau -> nhieu khong the ghep vao lenh cua nguoi dung. */
int console_read_line(char *out, size_t out_len, uint32_t timeout_ms)
{
    static char line[64];
    static size_t len;
    static bool escape_pending;
    static TickType_t last_digit_tick;

    TickType_t start = xTaskGetTickCount();
    uint8_t ch;

    /* Dong go do dang qua lau -> bo */
    if (len > 0 && (start - last_digit_tick) > pdMS_TO_TICKS(2000)) {
        len = 0;
        escape_pending = false;
    }

    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        if (uart_read_bytes(CONSOLE_UART_NUM, &ch, 1, pdMS_TO_TICKS(20)) != 1) {
            continue;
        }
        if (ch == '\n') {
            goto finish_line;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch == 0x7f || ch == '\b') {
            if (len > 0) {
                len--;
                uart_write_bytes(CONSOLE_UART_NUM, "\b \b", 3);
            }
            continue;
        }

        /* Ho tro terminal gui chuoi "\\n" (2 ky tu) thay vi xuong dong. */
        if (escape_pending) {
            escape_pending = false;
            if (ch == 'n') {
                goto finish_line;
            }
        } else if (ch == '\\') {
            escape_pending = true;
            continue;
        }

        /* Ky tu la = nhieu/rac -> huy dong dang go */
        if (!is_command_char(ch)) {
            if (len > 0) {
                uart_write_bytes(CONSOLE_UART_NUM, "\r\n", 2);
                len = 0;
            }
            continue;
        }

        uart_write_bytes(CONSOLE_UART_NUM, (const char *)&ch, 1);   /* echo */
        if (len + 1 < sizeof(line)) {
            line[len++] = (char)ch;
        }
        last_digit_tick = xTaskGetTickCount();
    }
    return 0;

finish_line:
    uart_write_bytes(CONSOLE_UART_NUM, "\r\n", 2);
    line[len] = '\0';
    len = 0;
    escape_pending = false;

    if (line[0] == '\0') {
        return 0;                           /* dong rong / chi co nhieu */
    }
    snprintf(out, out_len, "%s", line);
    return 1;
}

void console_reply_begin(const uint8_t src[6], uint8_t seq)
{
    memcpy(s_reply_mac, src, 6);
    s_reply_seq = seq;
    s_reply_active = true;
}

void console_reply_end(void)
{
    s_reply_active = false;
}

bool console_reply_active(void)
{
    return s_reply_active;
}

bool console_reply_get_context(uint8_t src[6], uint8_t *seq)
{
    if (!s_reply_active) {
        return false;
    }
    if (src != NULL) {
        memcpy(src, s_reply_mac, sizeof(s_reply_mac));
    }
    if (seq != NULL) {
        *seq = s_reply_seq;
    }
    return true;
}

void console_send_event(const char *event)
{
    if (!s_reply_active || event == NULL) {
        return;
    }
    char msg[48];
    snprintf(msg, sizeof(msg), "cm02-event:%s", event);
    bt_link_send_status(s_reply_mac, s_reply_seq, msg);
}
