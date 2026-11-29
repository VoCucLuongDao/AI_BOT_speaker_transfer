#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "config.h"

/* Ten cu giu de tuong thich; gia tri that khai bao trong config.h
 * (dong bo voi project ESP32-S3). */
#define BT_LINK_AP_SSID       AI_BOT_AP_SSID
#define BT_LINK_AP_PASSWORD   AI_BOT_AP_PASSWORD
#define BT_LINK_MAGIC         0xB7
#define BT_LINK_VERSION       2
#define BT_LINK_TEXT_LEN      192
#define BT_LINK_PCM_CHUNK_LEN 512
/* OPUS_DATA di UDP (real-time, khong can TCP reliability): S3 sendto
 * toi IP WROOM (lay tu TCP peer) port co dinh nay. Command/status/
 * OPUS_START/END van di TCP. */
#define BT_LINK_UDP_PORT      3334

typedef enum {
    BT_LINK_MSG_COMMAND = 1,
    BT_LINK_MSG_STATUS = 2,
    /* 3-9: cu (PCM tho / MP3 passthrough) - da bo, giu so de tuong thich wire */
    BT_LINK_MSG_PCM_STOP = 6,    /* dung khan cap stream tu S3 (moi che do) */
    /* Che do duy nhat tu S3: Opus (S3 decode MP3 -> PCM -> Opus encode, hoac
     * forward Opus voice tu server), WROOM decode Opus -> PCM -> A2DP.
     * Du lieu nho ~2-12 KB/s nen di TCP on dinh, khong can UDP.
     * OPUS_START payload: [0]=channels, [1..2]=sample_rate (LE). */
    BT_LINK_MSG_OPUS_START = 10,
    BT_LINK_MSG_OPUS_DATA = 11,
    BT_LINK_MSG_OPUS_END = 12,
} bt_link_msg_type_t;

typedef struct __attribute__((packed)) {
    uint8_t magic;
    uint8_t version;
    uint8_t type;
    uint8_t seq;
    uint16_t length;
    union {
        char text[BT_LINK_TEXT_LEN];
        uint8_t pcm[BT_LINK_PCM_CHUNK_LEN];
    } data;
} bt_link_packet_t;

_Static_assert(sizeof(bt_link_packet_t) == 6 + BT_LINK_PCM_CHUNK_LEN,
               "S3/WROOM TCP packet layout must remain synchronized");

typedef void (*bt_link_command_cb_t)(const char *command, const uint8_t src[6], uint8_t seq);

esp_err_t bt_link_init(void);
bool bt_link_is_ready(void);
bool bt_link_is_connected(void);
void bt_link_set_command_handler(bt_link_command_cb_t cb);
esp_err_t bt_link_send_status(const uint8_t dest[6], uint8_t seq, const char *text);
esp_err_t bt_link_broadcast_status(const char *text);
void bt_link_pause_tx(void);
void bt_link_resume_tx(void);
/* Lenh huy connect (disconnect/off/stop) vua duoc enqueue tu S3?
 * Doc-va-xoa (edge triggered): cmd_connect_device poll de abort giua chung. */
bool bt_link_take_connect_cancel(void);
