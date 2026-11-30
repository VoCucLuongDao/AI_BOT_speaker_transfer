#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "config.h"
/* Wire protocol (magic/version/message types/status codes/packet layout).
 * Generated from AI_BOT/shared/bt_link_protocol.h - do not edit the copy. */
#include "bt_link_protocol.h"

typedef void (*bt_link_command_cb_t)(const char *command, const uint8_t src[6], uint8_t seq);

esp_err_t bt_link_init(void);
bool bt_link_is_ready(void);
bool bt_link_is_connected(void);
void bt_link_set_command_handler(bt_link_command_cb_t cb);
/* Reply to one command: code = BT_LINK_STATUS_COMMAND_DONE (or a specific
 * code), text = human readable detail (may be NULL/""). */
esp_err_t bt_link_send_status(const uint8_t dest[6], uint8_t seq, const char *text);
esp_err_t bt_link_send_status_code(const uint8_t dest[6], uint8_t seq,
                                   uint8_t code, const char *text);
/* seq 0 = background broadcast. */
esp_err_t bt_link_broadcast_status(const char *text);
esp_err_t bt_link_broadcast_status_code(uint8_t code, const char *text);
void bt_link_pause_tx(void);
void bt_link_resume_tx(void);
/* Ignore TCP/UDP audio packets while the WROOM plays its local MP3 test. */
void bt_link_set_local_audio_test(bool enabled);
/* Lenh huy connect (disconnect/off/stop) vua duoc enqueue tu S3?
 * Doc-va-xoa (edge triggered): cmd_connect_device poll de abort giua chung. */
bool bt_link_take_connect_cancel(void);
