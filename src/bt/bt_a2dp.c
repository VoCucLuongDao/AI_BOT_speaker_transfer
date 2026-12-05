/*
 * Bluetooth Classic A2DP Source: quet thiet bi, ket noi, va cap PCM 44.1 kHz
 * stereo cho stack ma hoa SBC gui sang loa/tai nghe Bluetooth.
 */
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_coexist.h"
#include "esp_gap_bt_api.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "nvs.h"

#include "audio_stream.h"
#include "bt_a2dp.h"
#include "bt_link.h"
#include "config.h"
#include "mp3_player.h"

#define TAG                 "BT"
#define LOCAL_DEVICE_NAME   BT_SPEAKER_NAME
#define INQUIRY_SECONDS     10          /* ~12.8 giay thuc te */
#define DEVICE_CACHE_NAMESPACE "bt_devices"
#define DEVICE_CACHE_KEY       "cache"
#define DEVICE_CACHE_MAGIC     0x42544456
#define DEVICE_CACHE_VERSION   2

/* Am luong (AVRCP absolute volume 0-127) luu NVS theo % 0-100. */
#define VOLUME_NVS_NAMESPACE   "bt_settings"
#define VOLUME_NVS_KEY         "volume"
#define VOLUME_DEFAULT_PCT     100
/* He so khuech dai am luong ra loa (phan tram). 200 = +6 dB. Nhieu loa bo
 * qua AVRCP absolute volume va TTS tu server thuong nho hon full-scale, nen
 * boost + peak limiter (trong a2d_data_cb) lam to ro ma khong bi clip cung. */
#define A2DP_OUTPUT_BOOST_PCT  200

/* Page timeout 0x4000 * 0.625 ms = 10.24 s (mac dinh 0x2000 = 5.12 s).
 * Nhieu loa Bluetooth tra loi page cham, tang len de giam loi 0x04. */
#define PAGE_TIMEOUT        0x4000

static bt_dev_t s_devs[BT_MAX_DEVICES];
static volatile int s_dev_count;
static bt_dev_t s_saved_devs[BT_MAX_DEVICES];
static uint8_t s_saved_dev_count;
static volatile bool s_scanning;
static volatile bool s_scan_done;

typedef struct {
    uint32_t magic;
    uint8_t version;
    uint8_t count;
    bt_dev_t devices[BT_MAX_DEVICES];
} bt_device_cache_t;

static esp_bd_addr_t s_peer_bda;
static volatile bt_a2dp_state_t s_state = BT_A2DP_STATE_IDLE;
static volatile int s_link_rssi = 127;  /* RSSI link A2DP (dBm); 127 = chua biet */
static volatile bool s_start_pending;
static volatile int64_t s_start_pending_us;  /* luc dat s_start_pending */
static volatile bool s_suspended;      /* pause: khong tu bat lai stream */
static TimerHandle_t s_retry_timer;
static TimerHandle_t s_reconnect_timer;
static volatile bool s_manual_disconnect;   /* user/S3 chu dong 'disconnect' */
static volatile bool s_auto_reconnect;      /* A2DP mat bat thuong -> tu noi lai */
static volatile bool s_ever_connected;      /* tung ket noi A2DP thanh cong */
static volatile int64_t s_reconnect_deadline_us;
/* Mat ket noi A2DP bat thuong (loa tat nguon/xa): tu thu noi lai toi
 * peer cu lien tuc, toi da 300s ke tu lan mat dau tien. Het gio thi dung,
 * cho lenh 'connect' tu S3/user. */
#define A2DP_RECONNECT_WINDOW_US  (300LL * 1000 * 1000)
/* Danh dau "dang cho ACK START" kem moc thoi gian: bt_a2dp_force_stream()
 * dung moc nay de khong gui CHECK_SRC_RDY/START lan nua khi ACK con dang
 * tren duong (START trung -> sink ABORT stream va co the ngat ket noi). */
static inline void mark_start_pending(void)
{
    s_start_pending = true;
    s_start_pending_us = esp_timer_get_time();
}
static volatile bool s_avrcp_connected;
static uint8_t s_avrcp_tl;             /* transaction label 0-15, xoay vong */
static uint8_t s_volume_pct = VOLUME_DEFAULT_PCT;
static uint8_t s_peer_volume_pct = 0xFF; /* volume thiet bi bao ve (0-100); 0xFF = chua biet */

static void volume_load(void)
{
    nvs_handle_t handle;
    if (nvs_open(VOLUME_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    uint8_t v = 0;
    if (nvs_get_u8(handle, VOLUME_NVS_KEY, &v) == ESP_OK && v <= 100) {
        s_volume_pct = v;
    }
    nvs_close(handle);
}

static void volume_save(void)
{
    nvs_handle_t handle;
    if (nvs_open(VOLUME_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    nvs_set_u8(handle, VOLUME_NVS_KEY, s_volume_pct);
    nvs_commit(handle);
    nvs_close(handle);
}

static void avrcp_next_tl(void)
{
    s_avrcp_tl = (uint8_t)((s_avrcp_tl + 1u) & 0x0Fu);
}

/* Gui absolute volume (0-127) toi AVRCP target. Chi goi khi AVRCP da
 * connect; tl phai khac nhau giua cac lenh lien tiep.
 * Luu y: nhieu thiet bi ACK nhung bo qua gia tri nay -> volume thuc te ap
 * bang gain phan mem trong a2d_data_cb. */
static void avrcp_send_absolute(uint8_t pct)
{
    if (!s_avrcp_connected) {
        return;
    }
    uint8_t vol = (uint8_t)((pct * 127u) / 100u);
    esp_err_t ret = esp_avrc_ct_send_set_absolute_volume_cmd(s_avrcp_tl, vol);
    ESP_LOGI(TAG, "AVRCP set volume %u%% (%u/127) tl=%u: %s",
             (unsigned)pct, (unsigned)vol, (unsigned)s_avrcp_tl,
             esp_err_to_name(ret));
    avrcp_next_tl();
}

/* Doi volume: gui absolute (best-effort). Nhieu loa ACK nhung bo qua gia
 * tri nay (passthrough cung bi tu choi, rsp=9) nen volume thuc te ap bang
 * gain phan mem trong a2d_data_cb - co tac dung voi moi loa. */
static void avrcp_send_volume(void)
{
    if (s_avrcp_connected) {
        avrcp_send_absolute(s_volume_pct);
    }
}

static char *bda2str(const esp_bd_addr_t bda, char *str, size_t size)
{
    if (str == NULL || size < 18) {
        return NULL;
    }
    snprintf(str, size, "%02x:%02x:%02x:%02x:%02x:%02x",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return str;
}

static const char *eir_name(uint8_t *eir, char *out, size_t out_len)
{
    uint8_t *name = NULL;
    uint8_t name_len = 0;

    if (eir != NULL) {
        name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &name_len);
        if (name == NULL) {
            name = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &name_len);
        }
    }
    if (name == NULL || name_len == 0) {
        return NULL;
    }
    if (name_len >= out_len) {
        name_len = out_len - 1;
    }
    memcpy(out, name, name_len);
    out[name_len] = '\0';
    return out;
}

/* Tra ve 1 neu them thiet bi moi, 0 neu da co. */
static int add_device(const esp_bd_addr_t bda, const char *name, int8_t rssi, uint32_t cod)
{
    for (int i = 0; i < s_dev_count; i++) {
        if (memcmp(s_devs[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            if (name != NULL && name[0] != '\0' &&
                strcmp(s_devs[i].name, "(khong ten)") == 0) {
                snprintf(s_devs[i].name, sizeof(s_devs[i].name), "%s", name);
            }
            if (rssi > s_devs[i].rssi) {
                s_devs[i].rssi = rssi;
            }
            return 0;
        }
    }

    if (s_dev_count >= BT_MAX_DEVICES) {
        return 0;
    }

    bt_dev_t *d = &s_devs[s_dev_count++];
    memcpy(d->bda, bda, ESP_BD_ADDR_LEN);
    snprintf(d->name, sizeof(d->name), "%s", (name != NULL && name[0] != '\0') ? name : "(khong ten)");
    d->rssi = rssi;
    d->cod = cod;
    return 1;
}

static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT: {
        if (!s_scanning) {
            break;
        }
        char name[64] = {0};
        char bda_str[18];
        int8_t rssi = -127;
        uint32_t cod = 0;
        uint8_t *eir = NULL;
        bool have_name = false;

        for (int i = 0; i < param->disc_res.num_prop; i++) {
            esp_bt_gap_dev_prop_t *p = &param->disc_res.prop[i];
            switch (p->type) {
            case ESP_BT_GAP_DEV_PROP_BDNAME:
                if (p->len > 0 && p->len < (int)sizeof(name)) {
                    memcpy(name, p->val, p->len);
                    name[p->len] = '\0';
                    have_name = true;
                }
                break;
            case ESP_BT_GAP_DEV_PROP_COD:
                cod = *(uint32_t *)p->val;
                break;
            case ESP_BT_GAP_DEV_PROP_RSSI:
                rssi = *(int8_t *)p->val;
                break;
            case ESP_BT_GAP_DEV_PROP_EIR:
                eir = (uint8_t *)p->val;
                break;
            default:
                break;
            }
        }

        if (!have_name && eir_name(eir, name, sizeof(name)) != NULL) {
            have_name = true;
        }

        /* Chi in khi phat hien thiet bi moi de khong lam ngap log. */
        if (add_device(param->disc_res.bda, have_name ? name : NULL, rssi, cod)) {
            ESP_LOGI(TAG, "Thay thiet bi: %s %s (rssi %d, cod 0x%06x)",
                     bda2str(param->disc_res.bda, bda_str, sizeof(bda_str)),
                     have_name ? name : "(khong ten)", rssi, (unsigned)cod);
        }
        break;
    }
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            s_scanning = false;
            s_scan_done = true;
            ESP_LOGI(TAG, "Quet xong: %d thiet bi", s_dev_count);
        } else if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
            ESP_LOGI(TAG, "Bat dau quet...");
        }
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        ESP_LOGI(TAG, "Xac thuc %s: %s", param->auth_cmpl.device_name,
                 param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS ? "OK" : "that bai");
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        break;
    }
    case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "Che do cong suat BT: mode %d, interval %u",
                 (int)param->mode_chg.mode, (unsigned)param->mode_chg.interval);
        break;
    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:        /* st 0x04 = page timeout, 0x05/0x06 = loi xac thuc, 0x00 = OK */
        if (param->acl_conn_cmpl_stat.stat != ESP_BT_STATUS_SUCCESS) {
            char line[64];
            snprintf(line, sizeof(line),
                     "a2dp: ACL connect failed status=0x%02x",
                     (unsigned)param->acl_conn_cmpl_stat.stat);
            bt_link_broadcast_status(line);
            ESP_LOGW(TAG, "ACL connect that bai: stat 0x%02x",
                     (unsigned)param->acl_conn_cmpl_stat.stat);
        } else {
            ESP_LOGI(TAG, "ACL da ket noi (handle 0x%04x)",
                     (unsigned)param->acl_conn_cmpl_stat.handle);
        }
        break;
    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
        ESP_LOGW(TAG, "ACL ngat (reason 0x%02x)",
                 (unsigned)param->acl_disconn_cmpl_stat.reason);
        s_link_rssi = 127;
        break;
    case ESP_BT_GAP_READ_RSSI_DELTA_EVT:
        /* Du ten "delta" nhung bluedroid tra RSSI tuyet doi (dBm) tu
         * HCI Read RSSI. */
        s_link_rssi = (param->read_rssi_delta.stat == ESP_BT_STATUS_SUCCESS)
                          ? param->read_rssi_delta.rssi_delta : 127;
        break;
    default:
        break;
    }
}

static void avrc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        s_avrcp_connected = param->conn_stat.connected;
        ESP_LOGI(TAG, "AVRCP %s", param->conn_stat.connected ? "da ket noi" : "da ngat");
        s_peer_volume_pct = 0xFF;   /* cho notification bao volume that */
        if (param->conn_stat.connected) {
            /* Day gia tri am luong da luu NVS sang thiet bi moi ket noi
             * (absolute - best effort), roi dang ky nhan thong bao volume
             * de dong bo 2 chieu. */
            avrcp_send_absolute(s_volume_pct);
            esp_avrc_ct_send_register_notification_cmd(
                s_avrcp_tl, ESP_AVRC_RN_VOLUME_CHANGE, 0);
            avrcp_next_tl();
        }
        break;
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        if (param->change_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            /* Volume thiet bi tu quan ly rieng (gain phan mem cua ta doc lap)
             * -> chi ghi nhan de hien thi, khong ghi de s_volume_pct. */
            uint8_t v127 = param->change_ntf.event_parameter.volume;
            s_peer_volume_pct = (uint8_t)(((uint16_t)v127 * 100u + 63u) / 127u);
            ESP_LOGI(TAG, "Thiet bi bao volume=%u%% (%u/127)",
                     (unsigned)s_peer_volume_pct, (unsigned)v127);
        }
        break;
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
        ESP_LOGI(TAG, "AVRCP passthrough key=0x%02x state=%u rsp=%d",
                 (unsigned)param->psth_rsp.key_code,
                 (unsigned)param->psth_rsp.key_state,
                 (int)param->psth_rsp.rsp_code);
        break;
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
        ESP_LOGI(TAG, "Thiet bi xac nhan volume=%u/127",
                 (unsigned)param->set_volume_rsp.volume);
        break;
    default:
        break;
    }
}

static uint32_t s_feed_calls;
static uint32_t s_feed_empty;
static uint32_t s_feed_bytes;
static bool s_underrun_reported;
static portMUX_TYPE s_feed_cb_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_feed_cb_active;

/* WiFi va BT Classic dung chung radio (coex). IDF khong he bao cho coex biet
 * A2DP dang stream (khong thay ESP_COEX_BT_ST_A2DP_STREAMING o dau trong
 * bluedroid), nen WiFi (beacon 102 ms + ACK/Opus) chen vao giua cac goi ACL ->
 * L2CAP nghen -> TxAaQ A2DP day len. Moi phan tu TxAaQ la mot khoi 768 byte
 * (BTC_MEDIA_AA_BUF_SIZE, da patch tu 4112 qua 1040 xuong 768), nen queue
 * cang sau thi heap noi bo (~30 KB) cang de that bai -> "no buffer TxCnt N".
 * Bao trang thai stream de
 * coex uu tien BT. */
static void coex_stream(bool on)
{
    if (on) {
        esp_coex_status_bit_set(ESP_COEX_ST_TYPE_BT, ESP_COEX_BT_ST_A2DP_STREAMING);
    } else {
        esp_coex_status_bit_clear(ESP_COEX_ST_TYPE_BT, ESP_COEX_BT_ST_A2DP_STREAMING);
    }
}

static int32_t a2d_data_cb(uint8_t *buf, int32_t len)
{
    if (buf == NULL || len <= 0) {
        return 0;
    }
    portENTER_CRITICAL(&s_feed_cb_mux);
    s_feed_cb_active++;
    portEXIT_CRITICAL(&s_feed_cb_mux);

    /* Local playback remains the source until its buffered PCM is drained. */
    int32_t n = mp3_player_has_data() ? mp3_player_read(buf, len)
                                     : audio_stream_read(buf, len);
    if (n < len) {
        memset(buf + n, 0, (size_t)(len - n));   /* underrun -> im lang */
    }
    /* Volume phan mem + boost: nhieu loa bo qua AVRCP (absolute ACK gia,
     * passthrough rsp=9) nen ap gain truc tiep tren PCM int16 stereo. Ap
     * dung cho ca MP3 local lan Opus stream.
     *
     * `A2DP_OUTPUT_BOOST_PCT` (200 = +6 dB) nang am luong tong the: volume
     * 50% -> gain 1.0x (truoc day 0.5x), 100% -> 2.0x. De tranh meo do clip
     * cung, sau khi nhan gain ta tim dinh ca block roi ha he so xuong vua du
     * (peak limiter) - khong doi hinh dang song, chi la mot he so tuyen tinh
     * cho ca block vai ms nen khong nghe thay pumping ro ret. */
    if (len >= 2) {
        int16_t *s = (int16_t *)buf;
        const int32_t n = len / 2;
        int32_t gain_q8 = ((int32_t)s_volume_pct * 256 * A2DP_OUTPUT_BOOST_PCT)
                          / (100 * 100);
        if (gain_q8 != 256) {
            int32_t peak = 0;
            for (int32_t i = 0; i < n; i++) {
                int32_t v = ((int32_t)s[i] * gain_q8) >> 8;
                if (v < 0) v = -v;
                if (v > peak) peak = v;
            }
            int32_t scale_q8 = 256;
            if (peak > 32767) {
                scale_q8 = (int32_t)(((int64_t)32767 << 8) / peak);
            }
            for (int32_t i = 0; i < n; i++) {
                int32_t v = ((int32_t)s[i] * gain_q8) >> 8;
                v = (v * scale_q8) >> 8;
                if (v > 32767) v = 32767;
                else if (v < -32768) v = -32768;
                s[i] = (int16_t)v;
            }
        }
    }
    s_feed_calls++;
    s_feed_bytes += (uint32_t)(n > 0 ? n : 0);
    if (n == 0) {
        s_feed_empty++;
        /* Bao ve S3 ngay lan dau ring rong: A2DP da chay that (data callback
         * duoc goi) nhung khong co PCM -> loi o decoder/ring chu khong phai o
         * buoc bat stream A2DP. */
        if (!s_underrun_reported) {
            s_underrun_reported = true;
            ESP_LOGW(TAG, "A2DP data cb doc ring rong (underrun)");
            bt_link_broadcast_status("a2dp: data cb doc ring RONG (underrun)");
        }
    }
    if ((s_feed_calls % 2500) == 0) {
        /* Doc RSSI link ~7s/lan va in stats cung nhip. Sau khi chuyen sang
         * giu A2DP STREAMING lien tuc (im lang) thi 500 lan ~1.4 s la qua
         * day; 2500 lan ~7 s van du de bat underrun/no buffer. */
        if (s_state == BT_A2DP_STATE_CONNECTED || s_state == BT_A2DP_STATE_STREAMING) {
            esp_bt_gap_read_rssi_delta(s_peer_bda);
        }
        /* heap/block: neu block < 768 thi Bluedroid khong cap duoc buffer SBC
         * -> dung luc do log se co "no buffer TxCnt N". 32bit la phan IRAM
         * (khong dung cho buffer byte) de phan biet thieu RAM that su voi
         * chi thieu mot block lien tuc. */
        ESP_LOGI(TAG, "feed: %lu lan goi (len %ld), %lu ring rong, %lu byte (heap %u, block %u, 32bit %u, rssi %d)",
                 (unsigned long)s_feed_calls, (long)len, (unsigned long)s_feed_empty,
                 (unsigned long)s_feed_bytes,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_32BIT),
                 (int)s_link_rssi);
    }
    portENTER_CRITICAL(&s_feed_cb_mux);
    s_feed_cb_active--;
    portEXIT_CRITICAL(&s_feed_cb_mux);
    return len;
}

static void a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        switch (param->conn_stat.state) {
        case ESP_A2D_CONNECTION_STATE_CONNECTING:
            s_state = BT_A2DP_STATE_CONNECTING;
            ESP_LOGI(TAG, "A2DP dang ket noi...");
            break;
        case ESP_A2D_CONNECTION_STATE_CONNECTED:
            s_state = BT_A2DP_STATE_CONNECTED;
            s_auto_reconnect = false;   /* noi lai thanh cong -> dung retry */
            s_ever_connected = true;
            ESP_LOGI(TAG, "Da ket noi A2DP (MTU %u)%s",
                     (unsigned)param->conn_stat.audio_mtu,
                     s_suspended ? " - dang pause" : ", cho chon bai...");
            if (!s_suspended) {
                mark_start_pending();
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
            }
            {
                char line[BT_LINK_TEXT_LEN];
                /* Kem ten thiet bi sau ' | peer=' de S3 biet dang ket noi
                 * voi ai (hien thi + danh dau dung muc trong list BLE da
                 * luu). Ten lay tu cache quet theo BDA. */
                const char *pn = "";
                for (int i = 0; i < s_dev_count; i++) {
                    if (memcmp(s_devs[i].bda, s_peer_bda, ESP_BD_ADDR_LEN) == 0) {
                        pn = s_devs[i].name;
                        break;
                    }
                }
                if (pn[0] != '\0') {
                    snprintf(line, sizeof(line), "a2dp: da ket noi (MTU %u)%s | peer=%s",
                             (unsigned)param->conn_stat.audio_mtu,
                             s_suspended ? " dang pause" : "", pn);
                } else {
                    snprintf(line, sizeof(line), "a2dp: da ket noi (MTU %u)%s",
                             (unsigned)param->conn_stat.audio_mtu,
                             s_suspended ? " dang pause" : "");
                }
                bt_link_broadcast_status_code(BT_LINK_STATUS_A2DP_CONNECTED,
                                              line);
            }
            break;
        case ESP_A2D_CONNECTION_STATE_DISCONNECTING:
            ESP_LOGI(TAG, "A2DP dang ngat ket noi...");
            break;
        case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
            s_start_pending = false;
            coex_stream(false);
            if (s_state == BT_A2DP_STATE_CONNECTING) {
                s_state = BT_A2DP_STATE_FAILED;
                char line[64];
                snprintf(line, sizeof(line),
                         "a2dp: connection failed reason=%d",
                         (int)param->conn_stat.disc_rsn);
                bt_link_broadcast_status_code(
                    BT_LINK_STATUS_A2DP_DISCONNECTED, line);
                ESP_LOGW(TAG, "Ket noi A2DP that bai (reason=%d)",
                         (int)param->conn_stat.disc_rsn);
            } else if (s_state == BT_A2DP_STATE_CONNECTED || s_state == BT_A2DP_STATE_STREAMING) {
                const int prev_state = (int)s_state;
                const int prev_rssi = (int)s_link_rssi;
                s_state = BT_A2DP_STATE_IDLE;
                s_link_rssi = 127;
                /* Dong broadcast phai du de S3/web biet AI ngat: reason=1 la
                 * mat tin hieu (ACL supervision timeout) chu khong phai lenh
                 * local; susp cho biet luc rot stream dang chay hay dang
                 * suspend; heap/blk/rssi loai tru nghen RF va het buffer. */
                char line[BT_LINK_TEXT_LEN];
                snprintf(line, sizeof(line),
                         "a2dp: disconnected reason=%d st=%d man=%d susp=%d "
                         "rssi=%d heap=%u blk=%u",
                         (int)param->conn_stat.disc_rsn, prev_state,
                         (int)s_manual_disconnect, (int)s_suspended,
                         prev_rssi,
                         (unsigned)esp_get_free_heap_size(),
                         (unsigned)heap_caps_get_largest_free_block(
                             MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
                bt_link_broadcast_status_code(
                    BT_LINK_STATUS_A2DP_DISCONNECTED, line);
                const bool abnormal =
                    param->conn_stat.disc_rsn == ESP_A2D_DISC_RSN_ABNORMAL;
                ESP_LOGW(TAG,
                         "Da ngat ket noi A2DP (%s): reason=%d, state truoc=%d, "
                         "manual=%d, suspended=%d, heap=%u block=%u",
                         abnormal ? "mat tin hieu" : "binh thuong",
                         (int)param->conn_stat.disc_rsn, prev_state,
                         (int)s_manual_disconnect, (int)s_suspended,
                         (unsigned)esp_get_free_heap_size(),
                         (unsigned)heap_caps_get_largest_free_block(
                             MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
                /* Chi tu noi lai khi mat bat thuong (khong phai user go
                 * 'disconnect'): peer BDA con trong s_peer_bda. */
                if (abnormal && !s_manual_disconnect) {
                    s_auto_reconnect = true;
                    s_reconnect_deadline_us =
                        esp_timer_get_time() + A2DP_RECONNECT_WINDOW_US;
                    ESP_LOGW(TAG, "A2DP mat bat thuong -> tu noi lai trong 300s");
                    bt_link_broadcast_status("a2dp: mat ket noi, dang thu noi lai");
                }
            } else {
                bt_link_broadcast_status_code(BT_LINK_STATUS_A2DP_DISCONNECTED,
                                              "a2dp: da ngat ket noi");
            }
            break;
        }
        break;

    case ESP_A2D_AUDIO_CFG_EVT: {
        const esp_a2d_cie_sbc_t *s = &param->audio_cfg.mcc.cie.sbc_info;
        if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
            unsigned hz = 0;
            if (s->samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
                hz = 44100;
            } else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
                hz = 48000;
            } else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_32K) {
                hz = 32000;
            } else if (s->samp_freq & ESP_A2D_SBC_CIE_SF_16K) {
                hz = 16000;
            }
            ESP_LOGI(TAG, "Codec SBC: %u Hz, ch_mode 0x%x, bitpool %u..%u, subband 0x%x, block 0x%x",
                     hz, s->ch_mode, s->min_bitpool, s->max_bitpool,
                     s->num_subbands, s->block_len);
            {
                char line[BT_LINK_TEXT_LEN];
                snprintf(line, sizeof(line),
                         "a2dp: SBC %u Hz, mode 0x%x, bitpool %u..%u",
                         hz, s->ch_mode, s->min_bitpool, s->max_bitpool);
                bt_link_broadcast_status(line);
            }
        } else {
            ESP_LOGW(TAG, "Codec khong phai SBC (type %d)", (int)param->audio_cfg.mcc.type);
        }
        break;
    }

    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        if (param->media_ctrl_stat.status != ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            ESP_LOGW(TAG, "media ctrl %d that bai (status %d)",
                     (int)param->media_ctrl_stat.cmd, (int)param->media_ctrl_stat.status);
            /* Loi o bat ky buoc nao cung phai nha co "dang cho ACK", neu khong
             * s_start_pending ket true vinh vien -> retry timer va
             * bt_a2dp_resume() deu bo qua -> loa im lang mai mai. */
            s_start_pending = false;
            {
                char line[BT_LINK_TEXT_LEN];
                snprintf(line, sizeof(line), "a2dp: media ctrl %d THAT BAI (%d)",
                         (int)param->media_ctrl_stat.cmd,
                         (int)param->media_ctrl_stat.status);
                bt_link_broadcast_status(line);
            }
            break;
        }
        if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY) {
            if (s_suspended) {
                /* Pause arrived while the source was getting ready. */
                s_start_pending = false;
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
            } else {
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
                mark_start_pending();
            }
        } else if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_START) {
            s_state = BT_A2DP_STATE_STREAMING;
            s_start_pending = false;
            coex_stream(true);
            ESP_LOGI(TAG, "Bat dau stream A2DP");
            bt_link_broadcast_status_code(BT_LINK_STATUS_A2DP_STREAMING,
                                          "a2dp: DA BAT DAU stream");
            /* Bao S3 duong audio da san sang: bat dau bom OPUS_DATA. */
            bt_link_broadcast_status_code(BT_LINK_STATUS_OPUS_A2DP_READY,
                                          "opus:a2dp-ready");
        } else if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_SUSPEND) {
            if (s_state == BT_A2DP_STATE_STREAMING) {
                s_state = BT_A2DP_STATE_CONNECTED;
            }
            coex_stream(false);
        }
        break;

    case ESP_A2D_AUDIO_STATE_EVT:
        if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
            if (!s_suspended) {
                s_state = BT_A2DP_STATE_STREAMING;
                coex_stream(true);
            }
        } else if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_SUSPEND) {
            if (s_state == BT_A2DP_STATE_STREAMING) {
                s_state = BT_A2DP_STATE_CONNECTED;
            }
            coex_stream(false);
        }
        break;

    default:
        break;
    }
}

/* Neu da ket noi nhung media chua chay, thu bat lai moi 3 giay. */
static void retry_timer_cb(TimerHandle_t t)
{
    (void)t;
    if (s_state == BT_A2DP_STATE_CONNECTED && !s_start_pending && !s_suspended) {
        mark_start_pending();
        esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
    }
}

/* Kiem tra 100ms: neu A2DP vua mat bat thuong va state da ve IDLE/FAILED
 * thi thu noi lai ngay toi peer cu. Moi lan connect la async (page timeout
 * ~10s) nen state CONNECTING tu dong throttle; 300s window gioi han tong
 * thoi gian retry, sau do cho S3/user. */
static void reconnect_timer_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_auto_reconnect || s_manual_disconnect) {
        return;
    }
    if (esp_timer_get_time() >= s_reconnect_deadline_us) {
        s_auto_reconnect = false;
        ESP_LOGW(TAG, "Het 300s tu noi lai A2DP; ngat ket noi thiet bi");
        /* Don sach: huy ca attempt CONNECTING dang do (page timeout ~10s
         * van treo), roi ep state ve IDLE. */
        if (s_state == BT_A2DP_STATE_CONNECTING) {
            esp_a2d_source_disconnect(s_peer_bda);
        }
        bt_a2dp_disconnect();
        bt_link_broadcast_status_code(BT_LINK_STATUS_A2DP_DISCONNECTED,
                                      "a2dp: da ngat ket noi");
        return;
    }
    if (s_state != BT_A2DP_STATE_IDLE && s_state != BT_A2DP_STATE_FAILED) {
        return;
    }
    ESP_LOGI(TAG, "Tu noi lai A2DP toi peer cu...");
    s_state = BT_A2DP_STATE_CONNECTING;
    /* Giu suspended: chi audio that (OPUS_START tu S3) moi bat stream,
     * khong de A2DP tu phat tieng khi chua co decoder. */
    s_suspended = true;
    s_start_pending = false;
    if (esp_a2d_source_connect(s_peer_bda) != ESP_OK) {
        s_state = BT_A2DP_STATE_FAILED;
    } else if (s_manual_disconnect) {
        /* User/S3 vua 'disconnect' giua luc timer check flag va goi connect:
         * huy ngay de khong co "connect ma" sau khi da bao ngat. */
        esp_a2d_source_disconnect(s_peer_bda);
    }
}

esp_err_t bt_a2dp_init(void)
{
    esp_err_t ret;

    volume_load();           /* nap am luong da luu truoc khi AVRCP connect */
    ESP_LOGI(TAG, "Am luong da luu: %u%%", (unsigned)s_volume_pct);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_init: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bt_controller_enable: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_bluedroid_config_t bd_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ret = esp_bluedroid_init_with_cfg(&bd_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_init_with_cfg: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_bluedroid_enable: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap));

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
    esp_bt_pin_code_t pin_code = {0};
    esp_bt_gap_set_pin(pin_type, 0, pin_code);

    esp_bt_gap_set_device_name(LOCAL_DEVICE_NAME);
    esp_bt_gap_register_callback(gap_cb);

    /* Tang page timeout truoc khi ket noi (co hieu luc cho lan page ke tiep). */
    ret = esp_bt_gap_set_page_timeout(PAGE_TIMEOUT);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_bt_gap_set_page_timeout: %s", esp_err_to_name(ret));
    }

    /* Khoi tao AVRCP truoc A2DP de BTA dang ky ca AVRCP (nhieu loa can). */
    ret = esp_avrc_ct_init();
    if (ret == ESP_OK) {
        esp_avrc_ct_register_callback(avrc_ct_cb);
    } else {
        ESP_LOGW(TAG, "esp_avrc_ct_init: %s", esp_err_to_name(ret));
    }

    ret = esp_a2d_source_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_a2d_source_init: %s", esp_err_to_name(ret));
        return ret;
    }
    esp_a2d_register_callback(a2d_cb);
    esp_a2d_source_register_data_callback(a2d_data_cb);

    /* Khong cho thiet bi khac tu ket noi vao */
    esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);

    s_retry_timer = xTimerCreate("a2dp_retry", pdMS_TO_TICKS(3000), pdTRUE, NULL, retry_timer_cb);
    if (s_retry_timer != NULL) {
        xTimerStart(s_retry_timer, 0);
    }
    s_reconnect_timer = xTimerCreate("a2dp_reconn", pdMS_TO_TICKS(100), pdTRUE,
                                     NULL, reconnect_timer_cb);
    if (s_reconnect_timer != NULL) {
        xTimerStart(s_reconnect_timer, 0);
    }

    ESP_LOGI(TAG, "Bluetooth san sang, ten thiet bi: %s", LOCAL_DEVICE_NAME);
    return ESP_OK;
}

uint8_t bt_a2dp_volume_get(void)
{
    return s_volume_pct;
}

esp_err_t bt_a2dp_volume_set(uint8_t pct)
{
    if (pct > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    s_volume_pct = pct;
    volume_save();
    avrcp_send_volume();      /* no-op neu AVRCP chua ket noi */
    return ESP_OK;
}

esp_err_t bt_a2dp_start_scan(void)
{
    if (s_scanning) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_state == BT_A2DP_STATE_CONNECTING) {
        return ESP_ERR_INVALID_STATE;
    }
    s_dev_count = 0;
    s_scan_done = false;
    s_scanning = true;

    esp_err_t ret = esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, INQUIRY_SECONDS, 0);
    if (ret != ESP_OK) {
        s_scanning = false;
        ESP_LOGE(TAG, "Khong bat dau duoc qua trinh quet: %s", esp_err_to_name(ret));
    }
    return ret;
}

static esp_err_t save_connected_device_cache(void)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(DEVICE_CACHE_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        return ret;
    }

    bt_device_cache_t cache = {0};
    cache.magic = DEVICE_CACHE_MAGIC;
    cache.version = DEVICE_CACHE_VERSION;
    cache.count = s_saved_dev_count;
    memcpy(cache.devices, s_saved_devs,
           (size_t)s_saved_dev_count * sizeof(s_saved_devs[0]));

    ret = nvs_set_blob(handle, DEVICE_CACHE_KEY, &cache, sizeof(cache));
    if (ret == ESP_OK) {
        ret = nvs_commit(handle);
    }
    nvs_close(handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Da luu %u thiet bi A2DP da ket noi vao NVS",
                 (unsigned)cache.count);
    }
    return ret;
}

esp_err_t bt_a2dp_save_device_cache(void)
{
    if (!bt_a2dp_is_connected()) {
        return ESP_ERR_INVALID_STATE;
    }

    bt_dev_t connected = {0};
    bool found = false;
    for (int i = 0; i < s_dev_count; i++) {
        if (memcmp(s_devs[i].bda, s_peer_bda, ESP_BD_ADDR_LEN) == 0) {
            connected = s_devs[i];
            found = true;
            break;
        }
    }
    if (!found) {
        for (int i = 0; i < s_saved_dev_count; i++) {
            if (memcmp(s_saved_devs[i].bda, s_peer_bda, ESP_BD_ADDR_LEN) == 0) {
                connected = s_saved_devs[i];
                found = true;
                break;
            }
        }
    }
    if (!found) {
        ESP_LOGE(TAG, "Khong luu duoc: khong tim thay thiet bi A2DP dang ket noi");
        return ESP_ERR_NOT_FOUND;
    }

    int saved_index = -1;
    for (int i = 0; i < s_saved_dev_count; i++) {
        if (memcmp(s_saved_devs[i].bda, connected.bda, ESP_BD_ADDR_LEN) == 0) {
            saved_index = i;
            break;
        }
    }
    bool changed = false;
    if (saved_index > 0) {
        memmove(&s_saved_devs[1], &s_saved_devs[0],
                (size_t)saved_index * sizeof(s_saved_devs[0]));
        s_saved_devs[0] = connected;
        changed = true;
    } else if (saved_index == 0) {
        if (strcmp(s_saved_devs[0].name, connected.name) != 0 ||
            s_saved_devs[0].cod != connected.cod) {
            s_saved_devs[0] = connected;
            changed = true;
        }
    } else {
        if (s_saved_dev_count < BT_MAX_DEVICES) {
            memmove(&s_saved_devs[1], &s_saved_devs[0],
                    (size_t)s_saved_dev_count * sizeof(s_saved_devs[0]));
            s_saved_dev_count++;
        } else {
            memmove(&s_saved_devs[1], &s_saved_devs[0],
                    (BT_MAX_DEVICES - 1) * sizeof(s_saved_devs[0]));
        }
        s_saved_devs[0] = connected;
        changed = true;
    }

    if (!changed) {
        return ESP_OK;
    }

    return save_connected_device_cache();
}

esp_err_t bt_a2dp_load_device_cache(void)
{
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(DEVICE_CACHE_NAMESPACE, NVS_READONLY, &handle);
    if (ret != ESP_OK) {
        return ret;
    }

    bt_device_cache_t cache = {0};
    size_t size = sizeof(cache);
    ret = nvs_get_blob(handle, DEVICE_CACHE_KEY, &cache, &size);
    nvs_close(handle);
    if (ret != ESP_OK) {
        return ret;
    }
    if (size == sizeof(cache) && cache.magic == DEVICE_CACHE_MAGIC &&
        cache.version == 1) {
        ret = nvs_open(DEVICE_CACHE_NAMESPACE, NVS_READWRITE, &handle);
        if (ret != ESP_OK) {
            return ret;
        }
        ret = nvs_erase_key(handle, DEVICE_CACHE_KEY);
        if (ret == ESP_OK) {
            ret = nvs_commit(handle);
        }
        nvs_close(handle);
        if (ret != ESP_OK) {
            return ret;
        }
        ESP_LOGI(TAG, "Da xoa cache scan cu; chi luu thiet bi ket noi thanh cong");
        return ESP_ERR_NVS_NOT_FOUND;
    }
    if (size != sizeof(cache) || cache.magic != DEVICE_CACHE_MAGIC ||
        cache.version != DEVICE_CACHE_VERSION || cache.count > BT_MAX_DEVICES) {
        ESP_LOGW(TAG, "Danh sach Bluetooth luu tren NVS khong hop le");
        return ESP_ERR_INVALID_SIZE;
    }
    for (int i = 0; i < cache.count; i++) {
        if (memchr(cache.devices[i].name, '\0', sizeof(cache.devices[i].name)) == NULL) {
            ESP_LOGW(TAG, "Ten thiet bi trong cache NVS khong hop le");
            return ESP_ERR_INVALID_SIZE;
        }
    }

    memcpy(s_saved_devs, cache.devices,
           (size_t)cache.count * sizeof(s_saved_devs[0]));
    s_saved_dev_count = cache.count;
    memcpy(s_devs, s_saved_devs,
           (size_t)s_saved_dev_count * sizeof(s_devs[0]));
    s_dev_count = cache.count;
    ESP_LOGI(TAG, "Da nap %u thiet bi A2DP da ket noi tu NVS",
             (unsigned)cache.count);
    return ESP_OK;
}

void bt_a2dp_cancel_scan(void)
{
    if (s_scanning) {
        esp_bt_gap_cancel_discovery();
    }
}

bool bt_a2dp_scan_done(void)
{
    return s_scan_done;
}

bool bt_a2dp_is_scanning(void)
{
    return s_scanning;
}

int bt_a2dp_device_count(void)
{
    return s_dev_count;
}

const bt_dev_t *bt_a2dp_device(int index)
{
    if (index < 0 || index >= s_dev_count) {
        return NULL;
    }
    return &s_devs[index];
}

/* Danh sach thiet bi da tung ket noi thanh cong (luu NVS).  Khac voi danh
 * sach quet tam thoi: khong bi xoa moi lan 'scan', va van page duoc theo BDA
 * ke ca khi loa khong quang ba o thoi diem hien tai. */
int bt_a2dp_saved_device_count(void)
{
    return s_saved_dev_count;
}

const bt_dev_t *bt_a2dp_saved_device(int index)
{
    if (index < 0 || index >= s_saved_dev_count) {
        return NULL;
    }
    return &s_saved_devs[index];
}

/* Dua mot thiet bi (vd. lay tu danh sach da luu) vao mang s_devs de
 * bt_a2dp_connect(index) dung duoc.  Tra ve index, -1 neu mang day. */
int bt_a2dp_ensure_device(const bt_dev_t *dev)
{
    if (dev == NULL) {
        return -1;
    }
    for (int i = 0; i < s_dev_count; i++) {
        if (memcmp(s_devs[i].bda, dev->bda, ESP_BD_ADDR_LEN) == 0) {
            return i;
        }
    }
    if (s_dev_count >= BT_MAX_DEVICES) {
        return -1;
    }
    s_devs[s_dev_count] = *dev;
    return s_dev_count++;
}

/* Ten thiet bi dang ket noi A2DP (tra theo BDA trong danh sach quet duoc).
 * "" neu chua ket noi hoac khong tim thay trong cache. */
const char *bt_a2dp_peer_name(void)
{
    if (s_state != BT_A2DP_STATE_CONNECTED && s_state != BT_A2DP_STATE_STREAMING) {
        return "";
    }
    static const esp_bd_addr_t zero_bda = {0};
    if (memcmp(s_peer_bda, zero_bda, ESP_BD_ADDR_LEN) == 0) {
        return "";
    }
    for (int i = 0; i < s_dev_count; i++) {
        if (memcmp(s_devs[i].bda, s_peer_bda, ESP_BD_ADDR_LEN) == 0) {
            return s_devs[i].name;
        }
    }
    return "";
}

bool bt_a2dp_is_connected_to(int index)
{
    const bt_dev_t *device = bt_a2dp_device(index);
    return device != NULL && bt_a2dp_is_connected() &&
           memcmp(device->bda, s_peer_bda, ESP_BD_ADDR_LEN) == 0;
}

bool bt_a2dp_device_is_audio(int index)
{
    const bt_dev_t *d = bt_a2dp_device(index);
    if (d == NULL) {
        return false;
    }
    uint8_t major = (uint8_t)((d->cod & ESP_BT_COD_MAJOR_DEV_BIT_MASK) >> ESP_BT_COD_MAJOR_DEV_BIT_OFFSET);
    return major == ESP_BT_COD_MAJOR_DEV_AV;
}

esp_err_t bt_a2dp_connect(int index)
{
    if (index < 0 || index >= s_dev_count) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_state == BT_A2DP_STATE_CONNECTING || s_state == BT_A2DP_STATE_CONNECTED ||
        s_state == BT_A2DP_STATE_STREAMING) {
        return ESP_ERR_INVALID_STATE;
    }

    s_manual_disconnect = false;
    s_auto_reconnect = false;
    memcpy(s_peer_bda, s_devs[index].bda, ESP_BD_ADDR_LEN);
    s_state = BT_A2DP_STATE_CONNECTING;
    /* Bat stream ngay sau khi ket noi xong (im lang = toan so 0) thay vi de
     * A2DP "connected nhung suspend".
     *  - EW90 (va nhieu loa khac) tu ngat A2DP khi ket noi xong vai giay ma
     *    khong co stream -> "a2dp: disconnected reason=1" roi page timeout
     *    0x104. Day dung la hien tuong "bam connect xong tat/bat mic thi loa
     *    mat ket noi".
     *  - Co ESP_COEX_BT_ST_A2DP_STREAMING giu coex uu tien BT, nen burst WiFi
     *    (SSE/poll cua web UI) khong cat ACL A2DP.
     * Truoc day stream rong bi coi la ton heap (BTC_MEDIA_AA_BUF_SIZE 4112 B);
     * sau khi patch IDF xuong 768 B thi toi da 12 frame chi ~9 KB. */
    s_suspended = false;
    s_start_pending = false;
    s_feed_calls = 0;
    s_feed_empty = 0;

    esp_err_t ret = esp_a2d_source_connect(s_peer_bda);
    if (ret != ESP_OK) {
        s_state = BT_A2DP_STATE_FAILED;
        ESP_LOGE(TAG, "esp_a2d_source_connect: %s", esp_err_to_name(ret));
    }
    return ret;
}

void bt_a2dp_disconnect(void)
{
    /* Danh dau chu dong ngat: DISCONNECTED event di kem tuyet doi khong
     * duoc bat auto-reconnect. */
    s_manual_disconnect = true;
    s_auto_reconnect = false;
    if (s_state == BT_A2DP_STATE_CONNECTING) {
        /* Huy ca attempt dang do (page timeout ~10s): khong goi disconnect
         * thi connect co the van thanh cong SAU khi user da bao ngat.
         * Ve IDLE truoc de event DISCONNECTED khong bi doc thanh FAILED. */
        s_state = BT_A2DP_STATE_IDLE;
        esp_a2d_source_disconnect(s_peer_bda);
    } else if (s_state == BT_A2DP_STATE_CONNECTED || s_state == BT_A2DP_STATE_STREAMING) {
        esp_a2d_source_disconnect(s_peer_bda);
        s_state = BT_A2DP_STATE_IDLE;
    }
    s_start_pending = false;
    s_suspended = false;
}

void bt_a2dp_suspend(void)
{
    const bool was_suspended = s_suspended;
    const bool start_pending = s_start_pending;
    const int state = (int)s_state;
    s_suspended = true;
    s_start_pending = false;
    /* CHI gui AVDTP SUSPEND khi stream da START (hoac dang cho START).
     * Gui SUSPEND tren mot stream chua start (state CONNECTED) la loi giao
     * thuc voi sink: ESP-IDF nhan "bad state" roi ABORT stream, mot so loa
     * (vd EW90) ngat luon ket noi A2DP. Truoc day ham nay gui ca khi
     * CONNECTED nen "dung test mic"/PCM_STOP co the lam loa rot ket noi. */
    if (state == (int)BT_A2DP_STATE_STREAMING || start_pending) {
        const esp_err_t err = esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "SUSPEND (state %d) loi: %s", state,
                     esp_err_to_name(err));
        } else if (!was_suspended) {
            ESP_LOGI(TAG, "SUSPEND (state %d, pending %d)", state,
                     (int)start_pending);
        }
    } else if (!was_suspended) {
        ESP_LOGI(TAG, "Suspend co (state %d, chua stream -> khong gui AVDTP)",
                 state);
    }
}

void bt_a2dp_resume(void)
{
    s_suspended = false;
    if (!bt_a2dp_is_streaming()) {
        bt_a2dp_reset_feed_stats();
    }
    /* Da STREAMING (che do giu stream + im lang) th: gui them CHECK_SRC_RDY
     * giua luc dang stream bi mot so sink coi la "bad state" -> ABORT/ngat.
     * OPUS_START moi cua TTS chi can stream dang chay la du. */
    if (bt_a2dp_is_connected() && !bt_a2dp_is_streaming() && !s_start_pending) {
        mark_start_pending();
        esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
    }
}

/* Tu chua khi A2DP da ket noi nhung stream khong chay: xoa co "dang cho ACK"
 * (ACK co the bi mat) va yeu cau bat lai tu dau. Goi tu duong nhan Opus khi
 * thay loa chua phat, toi da 1 lan/giay. */
bool bt_a2dp_force_stream(void)
{
    if (!bt_a2dp_is_connected() || bt_a2dp_is_streaming()) {
        return false;
    }
    /* ACK START binh thuong < 300 ms. Neu vua gui yeu cau bat stream < 2 s
     * truoc thi coi nhu ACK con dang tren duong: gui them CHECK_SRC_RDY/
     * START lan nua se lam sink ABORT stream (mot so loa ngat ket noi). */
    if (s_start_pending &&
        esp_timer_get_time() - s_start_pending_us < 2000LL * 1000) {
        return false;
    }
    s_suspended = false;
    mark_start_pending();
    const esp_err_t ret = esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
    if (ret != ESP_OK) {
        s_start_pending = false;
        ESP_LOGW(TAG, "CHECK_SRC_RDY (force): %s", esp_err_to_name(ret));
        return false;
    }
    return true;
}

uint32_t bt_a2dp_feed_calls(void)
{
    return s_feed_calls;
}

void bt_a2dp_reset_feed_stats(void)
{
    s_feed_calls = 0;
    s_feed_empty = 0;
    s_feed_bytes = 0;
    s_underrun_reported = false;
}

uint32_t bt_a2dp_feed_empty(void)
{
    return s_feed_empty;
}

uint32_t bt_a2dp_feed_bytes(void)
{
    return s_feed_bytes;
}

bool bt_a2dp_is_suspended(void)
{
    return s_suspended;
}

bt_a2dp_state_t bt_a2dp_state(void)
{
    return s_state;
}

const char *bt_a2dp_state_str(void)
{
    /* Dang trong cua so auto-reconnect (mat bat thuong, dang thu lai
     * peer cu): hien 1 trang thai ro rang thay vi nhay giua
     * CONNECTING/FAILED. */
    if (s_auto_reconnect) {
        return "mat ket noi, dang thu noi lai";
    }
    switch (s_state) {
    case BT_A2DP_STATE_IDLE:       return s_ever_connected ? "da ngat ket noi"
                                                        : "chua ket noi";
    case BT_A2DP_STATE_CONNECTING: return "dang ket noi";
    case BT_A2DP_STATE_CONNECTED:  return "da ket noi, chua stream";
    case BT_A2DP_STATE_STREAMING:  return "dang phat nhac";
    case BT_A2DP_STATE_FAILED:     return "ket noi that bai";
    default:                       return "khong ro";
    }
}

bool bt_a2dp_is_connected(void)
{
    return s_state == BT_A2DP_STATE_CONNECTED || s_state == BT_A2DP_STATE_STREAMING;
}

bool bt_a2dp_is_streaming(void)
{
    return s_state == BT_A2DP_STATE_STREAMING;
}

bool bt_a2dp_data_callback_idle(void)
{
    bool idle;
    portENTER_CRITICAL(&s_feed_cb_mux);
    idle = s_feed_cb_active == 0;
    portEXIT_CRITICAL(&s_feed_cb_mux);
    return idle;
}

int bt_a2dp_link_rssi(void)
{
    return s_link_rssi;
}
