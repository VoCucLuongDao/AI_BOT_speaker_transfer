#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * Command dispatcher dung chung cho UART console va TCP tu ESP32-S3.
 * Moi truy cap (UART hay TCP) di qua commands_execute_* / commands_on_remote
 * de duoc bao ve boi 1 mutex duy nhat (A2DP, Opus decoder, device list la
 * tai nguyen dung chung).
 */

void commands_init(void);

/* Duong UART: go 1 dong lenh tren console. */
void commands_execute_uart(const char *line);

/* Duong TCP: callback cho bt_link khi S3 gui lenh. Tu ACK som, mirror output
 * ve S3 trong luc chay. */
void commands_on_remote(const char *command, const uint8_t src[6], uint8_t seq);

/* In menu luc boot (tu chon menu DEBUG_MODE hay production). */
void commands_print_boot_menu(void);

/* ---- Helper noi bo dung chung giua commands.c va debug_menu.c ---- */
void cmd_print_devices(void);
void cmd_do_scan(void);
bool cmd_connect_device(int dev);
void cmd_print_status(void);
bool cmd_parse_int_arg(const char *arg, int *out);
int cmd_find_device_by_name(const char *name);
int cmd_last_device(void);
/* Am luong: pct 0-100 de cai dat, pct < 0 de xem gia tri hien tai. */
void cmd_volume(int pct);
