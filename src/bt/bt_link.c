#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_coexist.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "audio_stream.h"
#include "bt_a2dp.h"
#include "bt_link.h"

#define TAG                 "WROOM_LINK"
#define CMD_QUEUE_LEN       4
#define TX_QUEUE_LEN        6
#define WIFI_CONNECTED_BIT  BIT0

typedef struct {
    uint8_t src[6];
    uint8_t seq;
    char text[BT_LINK_TEXT_LEN];
} link_cmd_t;

typedef struct {
    uint8_t seq;
    char text[BT_LINK_TEXT_LEN];
} link_tx_t;

#define WIFI_REASON_NO_AP_FOUND_LOCAL 201

static QueueHandle_t s_cmd_queue;
static QueueHandle_t s_tx_queue;
static TaskHandle_t s_link_task;
static TaskHandle_t s_network_task;
static int s_udp_fd = -1;   /* UDP nghe OPUS_DATA tu S3 (port BT_LINK_UDP_PORT) */
static SemaphoreHandle_t s_tx_mutex;
static EventGroupHandle_t s_wifi_events;
static bt_link_command_cb_t s_command_cb;
static volatile bool s_ready;
static volatile bool s_connected;
static bool s_tx_paused;
static volatile bool s_connect_cancel;
static TaskHandle_t s_wifi_retry_task;
static volatile int s_last_wifi_reason = WIFI_REASON_NO_AP_FOUND_LOCAL;

/* WIFI_REASON_NO_AP_FOUND: S3 chua mo SoftAP AI_BOT -> cho lau hon (10s)
 * de khong spam log; loi khac (auth, beacon timeout...) -> thu lai nhanh (2s).
 * WROOM chay doc lap, khong block cho S3: chi ngam retry, thay AP la join.
 * Khi A2DP dang ket noi/stream: moi lan WiFi scan/deauth deu gay nhieu RF
 * tren cung radio 2.4GHz -> am thanh "re"; keo delay toi thieu 30s. */
#define RECONNECT_DELAY_NO_AP_US   (10LL * 1000 * 1000)
#define RECONNECT_DELAY_OTHER_US   (2LL * 1000 * 1000)
#define RECONNECT_DELAY_A2DP_US    (30LL * 1000 * 1000)
#define RECONNECT_DELAY_MAX_US     (300LL * 1000 * 1000)

static uint8_t s_noap_streak;   /* so lan lien tiep khong thay AP (backoff) */

static int64_t reconnect_delay_us(int reason)
{
    int64_t delay = (reason == WIFI_REASON_NO_AP_FOUND_LOCAL)
                        ? RECONNECT_DELAY_NO_AP_US
                        : RECONNECT_DELAY_OTHER_US;
    if (reason == WIFI_REASON_NO_AP_FOUND_LOCAL) {
        /* Exponential backoff: 10s -> 20 -> 40 -> ... cap 300s de S3 tat
         * lau khong bi WiFi scan spam (gay nhieu BT A2DP). */
        int64_t d = RECONNECT_DELAY_NO_AP_US;
        for (int i = 0; i < s_noap_streak && d < RECONNECT_DELAY_MAX_US; i++) {
            d *= 2;
        }
        if (d > RECONNECT_DELAY_MAX_US) {
            d = RECONNECT_DELAY_MAX_US;
        }
        if (d > delay) {
            delay = d;
        }
    }
    if (bt_a2dp_is_connected() || bt_a2dp_is_streaming()) {
        if (delay < RECONNECT_DELAY_A2DP_US) {
            delay = RECONNECT_DELAY_A2DP_US;
        }
    }
    return delay;
}

/* Task rieng chiu trach nhiem cho ket noi lai WiFi toi SoftAP S3:
 * ngu theo backoff (reconnect_delay_us), duoc event disconnect/goi ip
 * danh thuc. Tach khoi event handler de wifi_event_handler khong block
 * va retry co chu so huu ro rang. */
static void wifi_retry_task(void *arg)
{
    (void)arg;
    for (;;) {
        /* Dang ket noi -> ngu cho den khi co su kien (disconnect/ip). */
        while ((xEventGroupGetBits(s_wifi_events) & WIFI_CONNECTED_BIT) != 0) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }

        const int64_t delay_us = reconnect_delay_us(s_last_wifi_reason);
        ESP_LOGD(TAG, "wifi_retry: cho %lld ms roi thu lai",
                 (long long)(delay_us / 1000));
        vTaskDelay(pdMS_TO_TICKS(delay_us / 1000));

        if ((xEventGroupGetBits(s_wifi_events) & WIFI_CONNECTED_BIT) == 0) {
            esp_wifi_connect();
        }
        /* Cho ket qua connect: GOT_IP/DISCONNECTED notify -> tinh lai delay. */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20000));
    }
}

static void copy_text(char *dst, size_t len, const char *src)
{
    snprintf(dst, len, "%s", src != NULL ? src : "");
    size_t n = strlen(dst);
    while (n > 0 && (dst[n - 1] == '\r' || dst[n - 1] == '\n')) {
        dst[--n] = '\0';
    }
}

static bool send_all(int socket, const void *data, size_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;
    size_t sent = 0;
    while (sent < len) {
        int ret = send(socket, bytes + sent, len - sent, 0);
        if (ret <= 0) {
            return false;
        }
        sent += (size_t)ret;
    }
    return true;
}

static bool send_packet(int socket, uint8_t type, uint8_t seq, const char *text)
{
    bt_link_packet_t pkt = {0};
    pkt.magic = BT_LINK_MAGIC;
    pkt.version = BT_LINK_VERSION;
    pkt.type = type;
    pkt.seq = seq;
    copy_text(pkt.data.text, sizeof(pkt.data.text), text);
    pkt.length = (uint16_t)(strlen(pkt.data.text) + 1);
    return send_all(socket, &pkt, sizeof(pkt));
}

/* Status/heartbeat la du lieu PHU, idempotent va nho (~500B): gui
 * MSG_DONTWAIT all-or-nothing. EAGAIN (window/S3 dang ban) -> drop goi,
 * status sau bao lai. KHONG dung send_all blocking: (1) block toi 1s moi
 * vong lap -> recv TCP bi bo doi -> window khong thoat; (2) send fail
 * tung khi duoc coi la TCP chet -> dong socket -> S3 thay RST -> reconnect
 * lien tuc; (3) partial send lam lech framing fixed-record -> S3 huy
 * packet mai mai. Chi recv()==0/error hoac WiFi rot moi la chet that. */
static bool send_packet_nb(int socket, uint8_t type, uint8_t seq, const char *text)
{
    bt_link_packet_t pkt = {0};
    pkt.magic = BT_LINK_MAGIC;
    pkt.version = BT_LINK_VERSION;
    pkt.type = type;
    pkt.seq = seq;
    copy_text(pkt.data.text, sizeof(pkt.data.text), text);
    pkt.length = (uint16_t)(strlen(pkt.data.text) + 1);
    const int ret = send(socket, &pkt, sizeof(pkt), MSG_DONTWAIT);
    if (ret == (int)sizeof(pkt)) {
        return true;
    }
    if (ret < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return false;   /* drop goi, khong phai loi link */
    }
    if (ret > 0) {
        /* Partial write (rat hiem): bat buoc hoan tat de giu framing. */
        return send_all(socket, (uint8_t *)&pkt + ret,
                        sizeof(pkt) - (size_t)ret);
    }
    return false;
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *disc =
            (const wifi_event_sta_disconnected_t *)data;
        const int reason = disc != NULL ? (int)disc->reason : 0;
        if (reason == WIFI_REASON_NO_AP_FOUND_LOCAL && s_noap_streak < 250) {
            s_noap_streak++;
        }
        /* Chi log khi dang ket noi that su bi rot; qua trinh scan khong thay
         * AP (reason=201, chua tung connect) chi la debug -> khong spam log. */
        const bool was_connected =
            (xEventGroupGetBits(s_wifi_events) & WIFI_CONNECTED_BIT) != 0;
        if (was_connected) {
            ESP_LOGW(TAG, "Mat ket noi AP %s; reason=%u rssi=%d; ket noi lai sau %lld ms",
                     BT_LINK_AP_SSID,
                     (unsigned)reason,
                     disc != NULL ? (int)disc->rssi : 0,
                     (long long)reconnect_delay_us(reason) / 1000);
        } else {
            ESP_LOGD(TAG, "Chua thay AP %s; reason=%u; ket noi lai sau %lld ms",
                     BT_LINK_AP_SSID, (unsigned)reason,
                     (long long)reconnect_delay_us(reason) / 1000);
        }
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        s_connected = false;
        s_last_wifi_reason = reason;
        if (s_wifi_retry_task != NULL) {
            xTaskNotifyGive(s_wifi_retry_task);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        s_noap_streak = 0;
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
        if (s_wifi_retry_task != NULL) {
            xTaskNotifyGive(s_wifi_retry_task);
        }
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            ESP_LOGI(TAG, "Da nhan IP tu AP %s (rssi %d, chan %u)",
                     BT_LINK_AP_SSID, (int)ap_info.rssi,
                     (unsigned)ap_info.primary);
        } else {
            ESP_LOGI(TAG, "Da nhan IP tu AP %s", BT_LINK_AP_SSID);
        }
    }
}

static bool is_duplicate(uint8_t seq)
{
    static bool seen;
    static uint8_t previous_seq;
    static int64_t previous_us;
    const int64_t now = esp_timer_get_time();
    if (seen && seq == previous_seq && now - previous_us < 8000 * 1000) {
        return true;
    }
    seen = true;
    previous_seq = seq;
    previous_us = now;
    return false;
}

static void handle_command(const bt_link_packet_t *pkt)
{
    if (pkt->type != BT_LINK_MSG_COMMAND || pkt->length == 0 ||
        pkt->length > sizeof(pkt->data.text) ||
        memchr(pkt->data.text, '\0', pkt->length) == NULL ||
        is_duplicate(pkt->seq)) {
        return;
    }
    link_cmd_t cmd = {0};
    cmd.seq = pkt->seq;
    copy_text(cmd.text, sizeof(cmd.text), pkt->data.text);
    /* Lenh huy (disconnect/off/stop) phai co hieu luc NGAY, khong doi toi
     * khi bt_link_task ranh: connect dang chay trong task do co the mat
     * toi ~45s (3 lan thu). cmd_connect_device poll flag nay de abort. */
    if (strcmp(cmd.text, "disconnect") == 0 || strcmp(cmd.text, "off") == 0 ||
        strcmp(cmd.text, "stop") == 0 || strcmp(cmd.text, "opus-stop") == 0) {
        s_connect_cancel = true;
    }
    if (xQueueSend(s_cmd_queue, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Command queue full, drop: %s", cmd.text);
    }
}

/* Bao trang thai duong Opus -> PCM -> A2DP ve S3 de xem tren UART S3
 * ("[WROOM] opus: ..."). */
static void report_opus_status(void)
{
    opus_stream_stats_t st;
    opus_stream_get_stats(&st);
    char line[BT_LINK_TEXT_LEN];
    snprintf(line, sizeof(line),
             "opus: %d Hz %d kenh, %lu goi, %lu loi, PCM dinh %d, clip %lu, "
             "ring %u/%u B, feed %lu/%lu/%lu, a2dp %s",
             st.rate, st.channels, (unsigned long)st.packets,
             (unsigned long)st.failures, st.peak,
             (unsigned long)st.clipped, (unsigned)st.ring_used,
             (unsigned)st.ring_total,
             (unsigned long)bt_a2dp_feed_calls(),
             (unsigned long)bt_a2dp_feed_empty(),
             (unsigned long)bt_a2dp_feed_bytes(),
             bt_a2dp_state_str());
    ESP_LOGI(TAG, "%s", line);
    bt_link_broadcast_status(line);
}

/* Stream tu S3: chi con che do Opus (S3 decode MP3 -> PCM -> Opus encode,
 * hoac forward Opus voice tu server). OPUS_DATA di TCP nen nho va on dinh;
 * WROOM decode -> resample 44.1k stereo -> ring -> A2DP. */
static void handle_stream_packet(const bt_link_packet_t *pkt)
{
    switch (pkt->type) {
    case BT_LINK_MSG_OPUS_START: {
        /* payload: [0]=channels, [1..2]=sample_rate (LE). Mac dinh 2ch/48k. */
        int channels = 2;
        int rate = 48000;
        if (pkt->length >= 1 && pkt->data.pcm[0] >= 1 && pkt->data.pcm[0] <= 2) {
            channels = pkt->data.pcm[0];
        }
        if (pkt->length >= 3) {
            rate = (int)pkt->data.pcm[1] | ((int)pkt->data.pcm[2] << 8);
        }
        if (opus_stream_start(channels, rate) != ESP_OK) {
            ESP_LOGE(TAG, "Khong khoi dong duoc Opus decode (%d Hz, %d kenh)",
                     rate, channels);
            char fail_line[BT_LINK_TEXT_LEN];
            snprintf(fail_line, sizeof(fail_line),
                     "opus: KHONG tao duoc decoder/ring "
                     "(heap %u, block %u)",
                     (unsigned)esp_get_free_heap_size(),
                     (unsigned)heap_caps_get_largest_free_block(
                         MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
            bt_link_broadcast_status(fail_line);
        } else {
            bt_a2dp_reset_feed_stats();
            bt_a2dp_resume();
            ESP_LOGI(TAG, "Bat dau nhan Opus tu S3 (%d Hz, %d kenh)",
                     rate, channels);
            report_opus_status();
            if (bt_a2dp_is_streaming()) {
                /* A2DP da stream san: bao S3 bom OPUS_DATA ngay, khong can
                 * cho START ack (se mat ~2 s audio dau bai). */
                bt_link_broadcast_status("opus:a2dp-ready");
            }
        }
        break;
    }
    case BT_LINK_MSG_OPUS_DATA:
        /* Duong chinh la TCP (du lieu nho); chap nhan ca UDP neu co. */
        if (pkt->length == 0 || pkt->length > sizeof(pkt->data.pcm)) {
            return;
        }
        if (!opus_stream_write(pkt->data.pcm, pkt->length)) {
            if (!opus_stream_is_active()) {
                /* Decoder chua san sang (OPUS_START fail): tranh spam log
                 * moi goi (~50 goi/s). */
                static uint32_t dropped_opus;
                ++dropped_opus;
                if (dropped_opus <= 3 || (dropped_opus & 0x7F) == 0) {
                    ESP_LOGW(TAG, "Bo Opus DATA (chua co OPUS_START?) #%lu",
                             (unsigned long)dropped_opus);
                }
            }
        }
        break;
    case BT_LINK_MSG_OPUS_END:
        opus_stream_end();
        ESP_LOGI(TAG, "S3 da gui xong Opus stream");
        report_opus_status();
        break;
    case BT_LINK_MSG_PCM_STOP:
        if (pkt->length != 0) {
            ESP_LOGW(TAG, "Stream stop packet length: %u", (unsigned)pkt->length);
            return;
        }
        /* Dung khan cap stream Opus tu S3. */
        if (opus_stream_is_active()) {
            opus_stream_stop();
            bt_a2dp_suspend();
            ESP_LOGI(TAG, "Da dung Opus stream tu S3");
        }
        break;
    default:
        break;
    }
}

static void bt_link_network_task(void *arg)
{
    (void)arg;
    for (;;) {
        EventBits_t bits = xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT,
                                               pdFALSE, pdTRUE, pdMS_TO_TICKS(1000));
        if ((bits & WIFI_CONNECTED_BIT) == 0) {
            continue;
        }

        int socket_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
        if (socket_fd < 0) {
            ESP_LOGE(TAG, "TCP socket create failed: errno=%d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        struct timeval send_timeout = {1, 0};
        if (setsockopt(socket_fd, SOL_SOCKET, SO_SNDTIMEO,
                       &send_timeout, sizeof(send_timeout)) != 0) {
            ESP_LOGW(TAG, "TCP send timeout setup failed: errno=%d", errno);
        }
        /* recv() blocking toi da 20ms thay select(): lwIP select() co the
         * panic tcpip thread (select_cb_list hong - da gap tren S3). */
        struct timeval recv_timeout = {0, 20000};
        if (setsockopt(socket_fd, SOL_SOCKET, SO_RCVTIMEO,
                       &recv_timeout, sizeof(recv_timeout)) != 0) {
            ESP_LOGW(TAG, "TCP recv timeout setup failed: errno=%d", errno);
        }
        struct sockaddr_in server = {0};
        server.sin_family = AF_INET;
        server.sin_port = htons(BT_LINK_TCP_PORT);
        server.sin_addr.s_addr = inet_addr(BT_LINK_AP_IP);
        ESP_LOGI(TAG, "Ket noi TCP toi %s:%u", BT_LINK_AP_IP,
                 (unsigned)BT_LINK_TCP_PORT);
        if (connect(socket_fd, (struct sockaddr *)&server, sizeof(server)) != 0) {
            ESP_LOGW(TAG, "TCP connect failed: errno=%d", errno);
            close(socket_fd);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        s_connected = true;
        ESP_LOGI(TAG, "TCP link toi S3 da ket noi (heap %u)",
                 (unsigned)esp_get_free_heap_size());
        send_packet(socket_fd, BT_LINK_MSG_STATUS, 0, "link:connected");
        /* Bao ngay trang thai A2DP hien tai: neu S3 vua reboot trong luc
         * BT van song, no khong co flag nao va se bao sai precondition. */
        bt_link_broadcast_status(bt_a2dp_is_connected()
                                     ? "a2dp: da ket noi"
                                     : "a2dp: da ngat ket noi");

        bt_link_packet_t incoming = {0};
        size_t received = 0;
        int64_t last_heartbeat_us = esp_timer_get_time();
        int64_t last_opus_status_us = last_heartbeat_us;
        int64_t last_opus_fix_us = last_heartbeat_us;
        const char *drop_cause = "wifi down";
        bool connection_ok = true;
        while (connection_ok &&
               (xEventGroupGetBits(s_wifi_events) & WIFI_CONNECTED_BIT) != 0) {
            xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
            link_tx_t outgoing;
            if (!s_tx_paused && xQueueReceive(s_tx_queue, &outgoing, 0) == pdTRUE) {
                /* Status la du lieu phu: gui non-blocking, fail/EAGAIN chi
                 * mat goi nay (status sau se bao lai), KHONG dong link. */
                (void)send_packet_nb(socket_fd, BT_LINK_MSG_STATUS,
                                     outgoing.seq, outgoing.text);
            }
            xSemaphoreGive(s_tx_mutex);

            /* 1 recv()/vong (blocking toi da 20ms nho SO_RCVTIMEO): data
             * den lien tuc thi recv tra ngay -> vong lap tu drain het burst,
             * tuong duong vong burst 8 goi cu nhung khong dung select(). */
            int ret = recv(socket_fd, (uint8_t *)&incoming + received,
                           sizeof(incoming) - received, 0);
            if (ret == 0) {
                drop_cause = "peer closed";
                connection_ok = false;
            } else if (ret < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    drop_cause = "recv error";
                    connection_ok = false;
                }
                /* EAGAIN/EWOULDBLOCK/EINTR = timeout 20ms hoac tin hieu:
                 * roi xuong heartbeat/status nhu cu. */
            } else {
                received += (size_t)ret;
                if (received == sizeof(incoming)) {
                    uint8_t *raw = (uint8_t *)&incoming;
                    if (raw[0] == BT_LINK_MAGIC && raw[1] == BT_LINK_VERSION) {
                        if (incoming.type == BT_LINK_MSG_COMMAND) {
                            handle_command(&incoming);
                        } else if (incoming.type >= BT_LINK_MSG_PCM_STOP &&
                                   incoming.type <= BT_LINK_MSG_OPUS_END) {
                            handle_stream_packet(&incoming);
                        }
                        received = 0;
                    } else {
                        /* Desync framing: peer tung partial-send record
                         * (send() viet mot phan roi EAGAIN/timeout) ->
                         * moi record sau lech pha, magic sai mai mai ->
                         * OPUS_DATA bi vut het (goi dong bang, da gap).
                         * Quet header that trong block: magic+version
                         * dung dau, giu phan duoi lam dau record moi.
                         * False positive ~1/65536 vi tri, tu resync lai
                         * o block sau neu trung. */
                        size_t k = 1;
                        for (; k + 1 < sizeof(incoming); ++k) {
                            if (raw[k] == BT_LINK_MAGIC &&
                                raw[k + 1] == BT_LINK_VERSION) {
                                break;
                            }
                        }
                        static int s_resync_count;
                        if (k + 1 < sizeof(incoming)) {
                            memmove(raw, raw + k, sizeof(incoming) - k);
                            received = sizeof(incoming) - k;
                            if (++s_resync_count <= 5 ||
                                (s_resync_count % 100) == 0) {
                                ESP_LOGW(TAG,
                                         "TCP resync: lech %u byte, giu %u byte dau record moi (lan %d)",
                                         (unsigned)k, (unsigned)received,
                                         s_resync_count);
                            }
                        } else {
                            received = 0;
                        }
                    }
                }
            }

            /* UDP OPUS_DATA: datagram nguyen tu (khong framing/window/
             * retransmit) -> audio real-time khong bi TCP stall tren radio
             * chung WiFi+BT. Poll non-blocking moi vong lap (loop chay
             * nhanh, ~sub-ms khi idle). Chi decode khi OPUS_START (TCP)
             * da mo decoder - opus_stream_write tu loai khi chua active. */
            if (s_udp_fd >= 0) {
                uint8_t ubuf[BT_LINK_PCM_CHUNK_LEN + 8];
                const int ulen = recvfrom(s_udp_fd, ubuf, sizeof(ubuf),
                                          MSG_DONTWAIT, NULL, NULL);
                if (ulen > 0) {
                    opus_stream_write(ubuf, (size_t)ulen);
                }
            }

            const int64_t now = esp_timer_get_time();
            if (now - last_heartbeat_us >= 5 * 1000 * 1000) {
                /* Heartbeat cung la status phu: drop khi nghen, khong kill
                 * link. Link that su chet se lo qua recv()==0/err ngay. */
                (void)send_packet_nb(socket_fd, BT_LINK_MSG_STATUS, 0,
                                     "link:connected");
                last_heartbeat_us = now;
            }

            if (opus_stream_is_active()) {
                /* A2DP da ket noi nhung khong o STREAMING: ACK co the bi mat
                 * -> loa im lang du PCM van chay. Ep bat lai 1 lan/giay.
                 * Bo qua khi nguoi dung dang pause (s_suspended). */
                if (!bt_a2dp_is_streaming() && bt_a2dp_is_connected() &&
                    !bt_a2dp_is_suspended() &&
                    now - last_opus_fix_us >= 1000 * 1000) {
                    last_opus_fix_us = now;
                    if (bt_a2dp_force_stream()) {
                        ESP_LOGW(TAG, "A2DP chua stream -> yeu cau bat lai");
                    }
                }
                if (now - last_opus_status_us >= 2 * 1000 * 1000) {
                    last_opus_status_us = now;
                    report_opus_status();
                }
            } else {
                last_opus_status_us = now;
                last_opus_fix_us = now;
            }
        }

        s_connected = false;
        /* Xoa status ton trong queue: broadcast A2DP moi nhat sau khi TCP
         * noi lai phai la tin cuoi S3 nhan, khong bi status cu (vd 'a2dp:
         * da ket noi' truoc khi rot) ghi de trang thai that. */
        {
            link_tx_t stale;
            while (xQueueReceive(s_tx_queue, &stale, 0) == pdTRUE) {
            }
        }
        if (opus_stream_is_active()) {
            opus_stream_stop();
            bt_a2dp_suspend();
        }
        shutdown(socket_fd, SHUT_RDWR);
        close(socket_fd);
        ESP_LOGW(TAG, "TCP link da ngat (%s); se ket noi lai", drop_cause);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void bt_link_task(void *arg)
{
    (void)arg;
    link_cmd_t cmd;
    static const uint8_t no_mac[6] = {0};
    for (;;) {
        if (xQueueReceive(s_cmd_queue, &cmd, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue;
        }
        ESP_LOGI(TAG, "Lenh tu S3: %s", cmd.text);
        if (s_command_cb != NULL) {
            bt_link_send_status(no_mac, cmd.seq, "link:busy");
            s_command_cb(cmd.text, no_mac, cmd.seq);
            bt_link_send_status(no_mac, cmd.seq, "link:idle");
        }
    }
}

esp_err_t bt_link_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }
    s_cmd_queue = xQueueCreate(CMD_QUEUE_LEN, sizeof(link_cmd_t));
    s_tx_queue = xQueueCreate(TX_QUEUE_LEN, sizeof(link_tx_t));
    s_tx_mutex = xSemaphoreCreateMutex();
    s_wifi_events = xEventGroupCreate();
    if (s_cmd_queue == NULL || s_tx_queue == NULL ||
        s_tx_mutex == NULL || s_wifi_events == NULL) {
        ESP_LOGE(TAG, "Failed to create link queues/synchronization");
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default: %s", esp_err_to_name(err));
        return err;
    }
    if (esp_netif_create_default_wifi_sta() == NULL) {
        ESP_LOGE(TAG, "Failed to create Wi-Fi STA interface");
        return ESP_FAIL;
    }

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&wifi_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init: %s", esp_err_to_name(err));
        return err;
    }
    /* Share antenna 2.4GHz giua WiFi (TCP toi S3) va BT A2DP. PREFER_BT
     * tung duoc chon de bao ve SBC, nhung thuc te no lam WiFi ACK ì ach
     * hang giay trong luc stream -> TCP window day -> S3 send stall ->
     * audio dut. BALANCE cho 2 huong du airtime: A2DP van on, TCP qua duoc. */
    esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_storage: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                     wifi_event_handler, NULL);
    if (err == ESP_OK) {
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                         wifi_event_handler, NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register Wi-Fi handlers: %s", esp_err_to_name(err));
        return err;
    }
    /* Task rieng cho reconnect WiFi: boot connect lan dau o duoi, sau do
     * moi lan dut ket noi task nay tu retry theo backoff. Pin CPU1 (cung
     * core mp3_player) vi hau het thoi gian ngu. */
    if (xTaskCreatePinnedToCore(wifi_retry_task, "wifi_retry", 2048, NULL,
                                4, &s_wifi_retry_task, 1) != pdPASS) {
        ESP_LOGE(TAG, "Khong tao duoc task wifi_retry");
        return ESP_ERR_NO_MEM;
    }

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_mode(STA): %s", esp_err_to_name(err));
        return err;
    }

    wifi_config_t sta_config = {0};
    snprintf((char *)sta_config.sta.ssid, sizeof(sta_config.sta.ssid),
             "%s", BT_LINK_AP_SSID);
    snprintf((char *)sta_config.sta.password, sizeof(sta_config.sta.password),
             "%s", BT_LINK_AP_PASSWORD);
    sta_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    /* Khong advertise PMF: SoftAP S3 cung da tat PMF; neu STA van capable
     * thi PMF co the negotiate -> AP gui SA Query -> miss response (do BT
     * A2DP + decode tranh CPU/RF) -> disassoc reason 209 -> TCP rot. */
    sta_config.sta.pmf_cfg.capable = false;
    sta_config.sta.pmf_cfg.required = false;
    err = esp_wifi_set_config(WIFI_IF_STA, &sta_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_set_config(STA): %s", esp_err_to_name(err));
        return err;
    }
    esp_wifi_disable_pmf_config(WIFI_IF_STA);   /* best-effort, bo qua loi */
    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_ps: %s", esp_err_to_name(err));
    }
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_connect: %s", esp_err_to_name(err));
        return err;
    }

    /* Audio stream tu S3 di chung TCP port 3333 voi command/status: toan bo
     * la Opus nen du lieu nho (~2-12 KB/s), TCP on dinh va khong can UDP. */

    if (xTaskCreate(bt_link_task, "bt_link", 5120, NULL, 4, &s_link_task) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create TCP link tasks");
        return ESP_ERR_NO_MEM;
    }
    /* bt_tcp chi con recv->enqueue Opus (decode da tach sang task opus_dec
     * rieng): 6 KB du, giai phong ~6 KB stack ma ban cu 12 KB (cho
     * opus_decode inline) dang giu.
     * Pin core APP (1) + prio 13 (> opus_dec 12): opus_stream_write phai
     * lay s_opus_mux do opus_dec giu trong luc decode+resample (~5-35 ms);
     * prio thap hon -> bt_tcp bi bo doi, TCP recv <50 goi/s -> window day
     * -> S3 send stall hang giay. Prio cao hon + priority inheritance giup
     * mutex luon nhanh tra; khong anh huong WiFi/BT (core PRO). */
    if (xTaskCreatePinnedToCore(bt_link_network_task, "bt_tcp", 6144, NULL, 13,
                                &s_network_task, 1) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create TCP network task");
        vTaskDelete(s_link_task);
        s_link_task = NULL;
        return ESP_ERR_NO_MEM;
    }
    /* UDP listener cho OPUS_DATA tu S3: tao 1 lan, song suot vong doi
     * firmware. Bind port co dinh - S3 biet dia chi nay tu TCP peer +
     * hang so port. Loi bind -> chi mat duong UDP, TCP van chay. */
    s_udp_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s_udp_fd >= 0) {
        struct sockaddr_in udp_addr = {0};
        udp_addr.sin_family = AF_INET;
        udp_addr.sin_port = htons(BT_LINK_UDP_PORT);
        udp_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(s_udp_fd, (struct sockaddr *)&udp_addr,
                 sizeof(udp_addr)) != 0) {
            ESP_LOGW(TAG, "UDP bind :%u failed: errno=%d",
                     (unsigned)BT_LINK_UDP_PORT, errno);
            close(s_udp_fd);
            s_udp_fd = -1;
        }
    }
    s_ready = true;
    ESP_LOGI(TAG, "Joining S3 SoftAP '%s'; TCP port %u, UDP port %u",
             BT_LINK_AP_SSID, (unsigned)BT_LINK_TCP_PORT,
             (unsigned)BT_LINK_UDP_PORT);
    return ESP_OK;
}

bool bt_link_is_ready(void)
{
    return s_ready;
}

bool bt_link_is_connected(void)
{
    return s_connected;
}

void bt_link_set_command_handler(bt_link_command_cb_t cb)
{
    s_command_cb = cb;
}

esp_err_t bt_link_send_status(const uint8_t dest[6], uint8_t seq, const char *text)
{
    (void)dest;
    if (!s_ready || s_tx_queue == NULL || text == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    link_tx_t packet = {0};
    packet.seq = seq;
    copy_text(packet.text, sizeof(packet.text), text);
    if (xQueueSend(s_tx_queue, &packet, 0) != pdTRUE) {
        ESP_LOGW(TAG, "TCP status queue full, drop: %s", packet.text);
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t bt_link_broadcast_status(const char *text)
{
    return bt_link_send_status(NULL, 0, text);
}

void bt_link_pause_tx(void)
{
    if (s_tx_mutex == NULL) {
        return;
    }
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    s_tx_paused = true;
    xSemaphoreGive(s_tx_mutex);
}

void bt_link_resume_tx(void)
{
    if (s_tx_mutex == NULL) {
        return;
    }
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    s_tx_paused = false;
    xSemaphoreGive(s_tx_mutex);
}

bool bt_link_take_connect_cancel(void)
{
    bool v = s_connect_cancel;
    s_connect_cancel = false;
    return v;
}

