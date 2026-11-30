#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Console UART1 (COM3): input/output tuong tac voi nguoi dung.
 * Khi dang phuc vu 1 lenh TCP tu ESP32-S3, moi dong console_printf cung duoc
 * gui ve S3 de hien thi tren console cua no.
 */

void console_init(void);

/* In 1 dong ra UART console (+ mirror sang S3 khi co reply context). */
void console_printf(const char *fmt, ...);

/* Doc 1 dong lenh tu UART (echo tung ky tu, loc ky tu rac). */
int console_read_line(char *out, size_t out_len, uint32_t timeout_ms);

/* Bo byte rac con sot trong buffer RX (goi sau khi khoi tao BT). */
void console_flush_rx(void);

/* Mo/dong "reply context" cho 1 lenh TCP tu S3: bat dau thi console_printf
 * mirror ve S3 kem seq, ket thuc thi tat. */
void console_reply_begin(const uint8_t src[6], uint8_t seq);
void console_reply_end(void);
bool console_reply_active(void);
/* Capture the active remote reply route for an asynchronous response. */
bool console_reply_get_context(uint8_t src[6], uint8_t *seq);

/* Bao ket qua scan/connect ve S3 (token "cm02-event:<name>"). */
void console_send_event(const char *event);
