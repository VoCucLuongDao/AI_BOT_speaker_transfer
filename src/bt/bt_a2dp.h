#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_bt_defs.h"
#include "esp_err.h"

#define BT_MAX_DEVICES 24

typedef struct {
    esp_bd_addr_t bda;
    char name[64];
    int8_t rssi;
    uint32_t cod;
} bt_dev_t;

typedef enum {
    BT_A2DP_STATE_IDLE = 0,     /* chua ket noi */
    BT_A2DP_STATE_CONNECTING,   /* dang page/ket noi */
    BT_A2DP_STATE_CONNECTED,    /* da ket noi AVDTP, chua stream */
    BT_A2DP_STATE_STREAMING,    /* dang truyen PCM */
    BT_A2DP_STATE_FAILED,       /* lan ket noi vua roi that bai */
} bt_a2dp_state_t;

/* Khoi tao Bluetooth Classic + A2DP source (goi sau nvs_flash_init). */
esp_err_t bt_a2dp_init(void);

/* Bat dau quet thiet bi (inquiry ~13 giay). */
esp_err_t bt_a2dp_start_scan(void);
/* Save/load devices that have connected successfully over A2DP in NVS. */
esp_err_t bt_a2dp_save_device_cache(void);
esp_err_t bt_a2dp_load_device_cache(void);
/* Huy quet neu dang quet. */
void bt_a2dp_cancel_scan(void);
bool bt_a2dp_scan_done(void);
bool bt_a2dp_is_scanning(void);

int bt_a2dp_device_count(void);
const bt_dev_t *bt_a2dp_device(int index);
/* Danh sach thiet bi da tung ket noi thanh cong (NVS).  Dung de ket noi lai
 * theo ten/BDA du lan quet gan nhat khong thay thiet bi do. */
int bt_a2dp_saved_device_count(void);
const bt_dev_t *bt_a2dp_saved_device(int index);
/* Dua thiet bi vao danh sach dang dung (de bt_a2dp_connect dung duoc);
 * tra ve index hoac -1 neu mang day. */
int bt_a2dp_ensure_device(const bt_dev_t *dev);
/* Ten thiet bi dang ket noi A2DP ("" neu chua ket noi / khong ro). */
const char *bt_a2dp_peer_name(void);
/* Kiem tra A2DP hien tai co ket noi toi thiet bi trong danh sach khong. */
bool bt_a2dp_is_connected_to(int index);
/* true neu Class of Device cho thay day la thiet bi audio (loa/tai nghe). */
bool bt_a2dp_device_is_audio(int index);

/* Ket noi A2DP toi thiet bi trong danh sach quet duoc. */
esp_err_t bt_a2dp_connect(int index);
void bt_a2dp_disconnect(void);

/* Tam dung / tiep tuc stream nhung GIU ket noi (AVDTP).  Khi pause, timer
 * retry khong tu bat lai stream nua. */
void bt_a2dp_suspend(void);
void bt_a2dp_resume(void);
/* Ep bat lai stream khi da ket noi ma state != STREAMING (ACK bi mat...). */
bool bt_a2dp_force_stream(void);
bool bt_a2dp_is_suspended(void);

/* Thong ke data callback (chan doan duong PCM -> A2DP). */
uint32_t bt_a2dp_feed_calls(void);
uint32_t bt_a2dp_feed_empty(void);
uint32_t bt_a2dp_feed_bytes(void);
void bt_a2dp_reset_feed_stats(void);

bt_a2dp_state_t bt_a2dp_state(void);
const char *bt_a2dp_state_str(void);

/* Am luong thiet bi Bluetooth (AVRCP absolute volume), luu NVS.
 * volume_get: 0-100 (%). volume_set: luu + gui ngay neu AVRCP da ket noi.
 * Khi AVRCP vua connect, firmware tu gui lai gia tri da luu. */
uint8_t bt_a2dp_volume_get(void);
esp_err_t bt_a2dp_volume_set(uint8_t pct);

bool bt_a2dp_is_connected(void);
bool bt_a2dp_is_streaming(void);
bool bt_a2dp_data_callback_idle(void);

/* RSSI (dBm) cua duong link A2DP dang ket noi; 127 = chua biet/chua ket noi. */
int bt_a2dp_link_rssi(void);
