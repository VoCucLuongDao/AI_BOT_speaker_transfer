/*
 * Command dispatcher: cm00..cm04 + lenh chu, dung chung cho UART console
 * va TCP tu ESP32-S3. DEBUG_MODE=1 chuyen sang menu MP3 local (debug_menu.c).
 */
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "esp_bt.h"
#include "esp_gap_bt_api.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "audio_stream.h"
#include "bt_a2dp.h"
#include "bt_link.h"
#include "commands.h"
#include "config.h"
#include "console.h"
#include "debug_menu.h"
#include "mp3_player.h"

#include <sys/stat.h>

#define TAG "cmd"

static int s_last_device = -1;      /* thiet bi A2DP dung gan nhat */

/* Chi 1 lenh (UART hoac TCP) duoc chay tai 1 thoi diem: A2DP, bo giai ma
 * Opus va danh sach thiet bi deu la tai nguyen dung chung. */
static SemaphoreHandle_t s_cmd_mutex;
static bool s_scan_job_active;
static bool s_scan_suspended_a2dp;

void commands_init(void)
{
    s_cmd_mutex = xSemaphoreCreateMutex();
}

/* ------------------------------------------------------------------ */
/* Helper                                                              */
/* ------------------------------------------------------------------ */

static bool line_is_digits(const char *s)
{
    if (*s == '\0') {
        return false;
    }
    for (; *s != '\0'; s++) {
        if (*s < '0' || *s > '9') {
            return false;
        }
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* Menu (DEBUG_MODE=0: production - Opus tu S3)                        */
/* ------------------------------------------------------------------ */

#if !DEBUG_MODE
static void print_menu(void)
{
    console_printf("\r\n===== ESP32-WROOM -> Bluetooth (A2DP + Opus tu S3) =====\r\n");
    console_printf("0) [cm00] In lai menu + danh sach lenh\r\n");
    console_printf("1) [cm01] Quet Bluetooth tam thoi -> chon thiet bi\r\n");
    console_printf("2) [cm02] Dung phat / ngat ket noi\r\n");
    console_printf("3) [cm03] Trang thai he thong (gom Wi-Fi/TCP)\r\n");
    console_printf("4) [cm04] Am luong (volume <0-100>)\r\n");
    console_printf("Nhap cm00..cm04 hoac lenh chu: scan / devices / connect <n|ten> / stop / status / volume\r\n");
    console_printf("Lenh: ");
}

static void print_control_help(void)
{
    console_printf("---- Lenh dieu khien (UART WROOM hoac TCP tu ESP32-S3) ----\r\n");
    console_printf("  cm00..cm04       ma menu dung chung voi ESP32-S3\r\n");
    console_printf("  cm01            quet Bluetooth tam thoi; chi luu thiet bi ket noi thanh cong\r\n");
    console_printf("  cm02 1|2         1=dung Opus stream (giu ket noi), 2=ngat ket noi A2DP\r\n");
    console_printf("  cm04 <0-100>    dat am luong (gain phan mem, luu NVS)\r\n");
    console_printf("  status           trang thai A2DP, Opus stream, Wi-Fi/TCP\r\n");
    console_printf("  devices          liet ke thiet bi Bluetooth da quet/da luu\r\n");
    console_printf("  scan             quet BT (~13 giay), giu ket noi A2DP\r\n");
    console_printf("  connect <n|ten>  ket noi theo so thu tu hoac ten thiet bi\r\n");
    console_printf("  stop             dung Opus stream tu S3, GIU ket noi A2DP\r\n");
    console_printf("  test-mp3         phat sample.mp3 mot lan de thu loa Bluetooth\r\n");
    console_printf("  disconnect       dung stream + ngat ket noi A2DP\r\n");
    console_printf("  pause/resume     tam dung / tiep tuc stream Opus\r\n");
    console_printf("  volume [0-100]   xem/cai dat am luong (cm04)\r\n");
    console_printf("  ping             kiem tra duong Wi-Fi/TCP toi S3\r\n");
    console_printf("  help             in danh sach nay\r\n");
    console_printf("  Opus stream tu dong chay khi S3 gui OPUS_START (mic test / AI).\r\n");
}
#endif /* !DEBUG_MODE */

/* ------------------------------------------------------------------ */
/* Thao tac Bluetooth dung chung (UART + TCP + debug menu)              */
/* ------------------------------------------------------------------ */

void cmd_print_devices(void)
{
    int count = bt_a2dp_device_count();
    if (count == 0) {
        console_printf("Chua co thiet bi nao (chua quet / flash trong). Chon cm01 de quet.\r\n");
        return;
    }
    console_printf("Thiet bi Bluetooth (%d):\r\n", count);
    for (int i = 0; i < count; i++) {
        const bt_dev_t *d = bt_a2dp_device(i);
        uint8_t major = (uint8_t)((d->cod & ESP_BT_COD_MAJOR_DEV_BIT_MASK) >> ESP_BT_COD_MAJOR_DEV_BIT_OFFSET);
        const char *tag = "khac";
        if (major == ESP_BT_COD_MAJOR_DEV_AV) {
            tag = "audio";
        } else if (major == ESP_BT_COD_MAJOR_DEV_PHONE) {
            tag = "dien thoai";
        }
        console_printf("  %d) [%-9s] %-24s %02x:%02x:%02x:%02x:%02x:%02x rssi %d\r\n",
                       i, tag, d->name,
                       d->bda[0], d->bda[1], d->bda[2], d->bda[3], d->bda[4], d->bda[5],
                       d->rssi);
    }
    console_printf("(chon thiet bi [audio] la loa/tai nghe Bluetooth)\r\n");
}

/* The inquiry runs independently so the command task remains available for
 * commands such as test-mp3 while Bluetooth discovery is in progress. */
static bool wait_for_a2dp_state(bool streaming, uint32_t timeout_ms)
{
    for (uint32_t waited = 0; waited < timeout_ms; waited += 50) {
        if (bt_a2dp_is_streaming() == streaming &&
            (streaming || bt_a2dp_data_callback_idle())) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return bt_a2dp_is_streaming() == streaming &&
           (streaming || bt_a2dp_data_callback_idle());
}

static void cmd_wait_for_scan(void)
{
    uint32_t waited = 0;
    while (bt_a2dp_is_scanning() && waited < 40000) {
        vTaskDelay(pdMS_TO_TICKS(200));
        waited += 200;
        if (waited % 2000 < 200) {
            console_printf(".");
        }
    }
    if (bt_a2dp_is_scanning()) {
        bt_a2dp_cancel_scan();
        for (int i = 0; i < 25 && bt_a2dp_is_scanning(); ++i) {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    console_printf("\r\n");
    cmd_print_devices();
    if (bt_a2dp_scan_done()) {
        console_printf("Ket qua scan chi tam thoi; chi luu vao flash sau khi ket noi A2DP thanh cong.\r\n");
    } else {
        console_printf("Quet chua hoan tat; danh sach tam thoi chua duoc luu.\r\n");
    }
    console_send_event(bt_a2dp_device_count() > 0 ? "devices-ready"
                                                 : "devices-empty");
    if (s_scan_suspended_a2dp && bt_a2dp_is_connected()) {
        console_printf("A2DP van ket noi; media se tiep tuc khi co lenh phat.\r\n");
    }
    s_scan_suspended_a2dp = false;
    s_scan_job_active = false;
}

/* cm01 / scan: wait in the command task; the inquiry leaves too little heap
 * for a separate finalizer task on this memory-constrained WROOM. */
void cmd_do_scan(void)
{
    if (s_scan_job_active) {
        console_printf("Dang quet Bluetooth; vui long doi ket qua.\r\n");
        return;
    }
    if (bt_a2dp_state() == BT_A2DP_STATE_CONNECTING) {
        console_printf("A2DP dang bat tay ket noi; doi ket noi xong roi quet lai.\r\n");
        return;
    }
    if (opus_stream_is_active() || mp3_player_is_running()) {
        console_printf("Dang phat audio; dung phat xong roi quet Bluetooth de tranh loi bo dem.\r\n");
        return;
    }

    s_scan_job_active = true;
    if (bt_a2dp_is_connected() && !bt_a2dp_is_suspended()) {
        bt_a2dp_suspend();
        if (!wait_for_a2dp_state(false, 3000)) {
            bt_a2dp_resume();
            s_scan_job_active = false;
            console_printf("Khong tam dung duoc media A2DP; huy scan.\r\n");
            return;
        }
        /* Let Bluedroid unwind its media callbacks and queued SBC TX buffers before
         * releasing Opus/allocating MP3 resources. */
        vTaskDelay(pdMS_TO_TICKS(100));
        s_scan_suspended_a2dp = true;
    }

    esp_err_t ret = bt_a2dp_start_scan();
    if (ret != ESP_OK) {
        if (s_scan_suspended_a2dp) {
            bt_a2dp_resume();
            s_scan_suspended_a2dp = false;
        }
        s_scan_job_active = false;
        console_printf("Khong bat dau duoc qua trinh quet (%s).\r\n", esp_err_to_name(ret));
        return;
    }

    if (bt_a2dp_is_connected()) {
        console_printf("Giu ket noi A2DP, tam dung media va quet Bluetooth (~13 giay).\r\n");
    } else {
        console_printf("Bat dau quet Bluetooth (~13 giay).\r\n");
    }

    console_printf("Cac lenh khac se duoc xu ly sau khi scan ket thuc.\r\n");
    cmd_wait_for_scan();
}

#if !DEBUG_MODE
static void cmd_test_mp3(void)
{
    static const char *path = "/spiffs/sample.mp3";
    bool test_gate = false;
    bool buffers_released = false;
    bool fs_mounted = false;
    bool player_touched = false;
    uint32_t waited = 0;
    struct stat file_info;

    if (s_scan_job_active) {
        console_printf("Test MP3: doi scan Bluetooth ket thuc roi thu lai.\r\n");
        console_printf("Test MP3: ket thuc.\r\n");
        return;
    }
    if (!bt_a2dp_is_connected()) {
        console_printf("Chua ket noi loa Bluetooth; khong the test.\r\n");
        return;
    }
    bt_a2dp_suspend();
    if (!wait_for_a2dp_state(false, 3000)) {
        console_printf("Khong tam dung duoc A2DP; huy test de tranh loi audio.\r\n");
        bt_a2dp_resume();
        return;
    }

    bt_link_set_local_audio_test(true);
    test_gate = true;
    console_printf("Test MP3: dang bat dau tren WROOM.\r\n");
    audio_stream_stop();

    esp_err_t ret = audio_stream_release_buffers();
    if (ret != ESP_OK) {
        console_printf("Khong the giai phong bo dem Opus (%s).\r\n",
                       esp_err_to_name(ret));
        goto cleanup;
    }
    buffers_released = true;

    {
        const esp_vfs_spiffs_conf_t conf = {
            .base_path = "/spiffs",
            .partition_label = "storage",
            .max_files = 2,
            .format_if_mount_failed = false,
        };
        ret = esp_vfs_spiffs_register(&conf);
    }
    if (ret != ESP_OK) {
        console_printf("Khong mount duoc SPIFFS (%s); hay nap data/sample.mp3.\r\n",
                       esp_err_to_name(ret));
        goto cleanup;
    }
    fs_mounted = true;

    if (stat(path, &file_info) != 0 || file_info.st_size <= 0) {
        console_printf("Khong tim thay %s; nap SPIFFS bang tools/upload_fs.ps1.\r\n",
                       path);
        goto cleanup;
    }

    player_touched = true;
    ret = mp3_player_start_once(path);
    if (ret != ESP_OK) {
        console_printf("Khong bat dau duoc MP3 (%s).\r\n", esp_err_to_name(ret));
        goto cleanup;
    }

    bt_a2dp_resume();
    if (!wait_for_a2dp_state(true, 10000)) {
        console_printf("A2DP khong bat lai; dung bai test.\r\n");
        goto cleanup;
    }

    console_printf("Dang phat sample.mp3 mot lan...\r\n");
    while (!mp3_player_is_drained() && waited < 60000) {
        if (mp3_player_failed()) {
            console_printf("Giai ma sample.mp3 that bai.\r\n");
            goto cleanup;
        }
        if (!bt_a2dp_is_connected() || !bt_a2dp_is_streaming()) {
            console_printf("A2DP mat ket noi trong luc test.\r\n");
            goto cleanup;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
        waited += 100;
    }
    if (!mp3_player_is_drained()) {
        console_printf("Phat MP3 qua thoi gian cho 60 giay.\r\n");
        goto cleanup;
    }
    if (mp3_player_failed()) {
        console_printf("Giai ma sample.mp3 that bai.\r\n");
        goto cleanup;
    }
    console_printf("Da phat xong sample.mp3.\r\n");

cleanup:
    if (player_touched) {
        bt_a2dp_suspend();
        if (!wait_for_a2dp_state(false, 3000)) {
            mp3_player_stop();
            console_printf("Khong the suspend A2DP; giu tai nguyen test an toan, hay khoi dong lai WROOM.\r\n");
            console_printf("Test MP3: ket thuc (loi khoi phuc).\r\n");
            return;
        }
        ret = mp3_player_deinit();
        if (ret != ESP_OK) {
            console_printf("Khong the dong MP3 player (%s); hay khoi dong lai WROOM.\r\n",
                           esp_err_to_name(ret));
            console_printf("Test MP3: ket thuc (loi khoi phuc).\r\n");
            return;
        }
    }

    if (fs_mounted) {
        ret = esp_vfs_spiffs_unregister("storage");
        if (ret != ESP_OK) {
            console_printf("Canh bao: khong unmount duoc SPIFFS (%s).\r\n",
                           esp_err_to_name(ret));
        }
    }

    if (buffers_released) {
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = audio_stream_init();
        if (ret != ESP_OK) {
            console_printf("Khoi phuc audio Opus that bai (%s); hay khoi dong lai WROOM.\r\n",
                           esp_err_to_name(ret));
            console_printf("Test MP3: ket thuc (loi khoi phuc).\r\n");
            return;
        }
    }

    if (test_gate) {
        bt_link_set_local_audio_test(false);
    }
    /* No audio source remains after a one-shot test. Leave A2DP suspended;
     * the next OPUS_START resumes it when real audio is ready. */
    console_printf("Test MP3: ket thuc.\r\n");
}
#endif

/* Ket noi A2DP toi thiet bi so `dev` (thu toi 3 lan).
 * Huy duoc giua chung: S3 gui 'disconnect'/'stop' khi user thoat cm02 ->
 * bt_link_take_connect_cancel() bao hieu, ta ngat va tra ve false. Lenh
 * disconnect con nam trong hang se chay tiep sau do (idempotent). */
bool cmd_connect_device(int dev)
{
    bt_link_take_connect_cancel();   /* xoa flag cu con sot */
    if (s_scan_job_active) {
        console_printf("Dang quet Bluetooth; doi quet xong truoc khi ket noi.\r\n");
        return false;
    }
    if (dev < 0 || dev >= bt_a2dp_device_count()) {
        console_printf("Thiet bi khong hop le. Hay 'devices' de xem so thu tu.\r\n");
        return false;
    }
    const bt_dev_t *d = bt_a2dp_device(dev);
    if (d == NULL) {
        console_printf("Thiet bi khong hop le.\r\n");
        return false;
    }

    if (bt_a2dp_is_connected_to(dev)) {
        console_printf("Da ket noi voi '%s'; bo qua lenh ket noi lap.\r\n",
                       d->name);
        s_last_device = dev;
        esp_err_t save_ret = bt_a2dp_save_device_cache();
        if (save_ret != ESP_OK) {
            console_printf("Canh bao: khong luu duoc thiet bi da ket noi (%s).\r\n",
                           esp_err_to_name(save_ret));
        }
        return true;
    }

    audio_stream_stop();
    bt_a2dp_disconnect();
    bt_a2dp_cancel_scan();
    vTaskDelay(pdMS_TO_TICKS(500));

    bool ok = false;
    bool cancelled = false;
    for (int attempt = 1; attempt <= 3 && !ok && !cancelled; attempt++) {
        if (bt_link_take_connect_cancel()) {
            cancelled = true;
            break;
        }
        console_printf("Ket noi A2DP toi '%s' [%02x:%02x:%02x:%02x:%02x:%02x] (lan %d/3)",
                       d->name,
                       d->bda[0], d->bda[1], d->bda[2], d->bda[3], d->bda[4], d->bda[5],
                       attempt);

        esp_err_t ret = bt_a2dp_connect(dev);
        if (ret != ESP_OK) {
            console_printf(" -> loi gui yeu cau: %s\r\n", esp_err_to_name(ret));
            break;
        }

        uint32_t waited = 0;
        while (waited < 15000) {
            bt_a2dp_state_t st = bt_a2dp_state();
            if (st == BT_A2DP_STATE_CONNECTED || st == BT_A2DP_STATE_STREAMING) {
                ok = true;
                break;
            }
            if (st == BT_A2DP_STATE_FAILED) {
                break;
            }
            if (bt_link_take_connect_cancel()) {
                cancelled = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(250));
            waited += 250;
            if (waited % 1000 == 0) {
                console_printf(".");
            }
        }

        if (ok) {
            console_printf(" OK\r\n");
            s_last_device = dev;
            break;
        }
        if (cancelled) {
            break;
        }

        console_printf("\r\n  -> that bai (%s)\r\n", bt_a2dp_state_str());
        bt_a2dp_disconnect();
        if (attempt < 3) {
            console_printf("  Thu lai sau 2 giay...\r\n");
            for (int i = 0; i < 8 && !cancelled; i++) {
                vTaskDelay(pdMS_TO_TICKS(250));
                if (bt_link_take_connect_cancel()) {
                    cancelled = true;
                }
            }
        }
    }

    if (cancelled) {
        console_printf("Da huy ket noi theo yeu cau.\r\n");
        bt_a2dp_disconnect();
        return false;
    }
    if (!ok) {
        console_printf("KHONG KET NOI DUOC A2DP.\r\n");
        console_printf("Kiem tra:\r\n");
        console_printf(" - Loa da bat va dang o che do Bluetooth (khong phai AUX/USB)\r\n");
        console_printf(" - Loa CHUA ket noi voi dien thoai (tat Bluetooth dien thoai roi thu lai)\r\n");
        console_printf(" - Loa o gan board, roi 'scan' lai roi 'connect <n>'\r\n");
    } else {
        esp_err_t save_ret = bt_a2dp_save_device_cache();
        if (save_ret != ESP_OK) {
            console_printf("Canh bao: da ket noi nhung khong luu duoc thiet bi vao NVS (%s).\r\n",
                           esp_err_to_name(save_ret));
        }
    }
    return ok;
}

void cmd_print_status(void)
{
    console_printf("A2DP: %s%s\r\n", bt_a2dp_state_str(),
                   bt_a2dp_is_suspended() ? " (pause)" : "");
    if (bt_a2dp_is_connected()) {
        int rssi = bt_a2dp_link_rssi();
        const char *peer = bt_a2dp_peer_name();
        console_printf("Dang ket noi: %s\r\n",
                       peer[0] != '\0' ? peer : "(khong ro ten)");
        console_printf("Link BT: RSSI %d dBm%s\r\n", rssi,
                       rssi <= -80 ? " (yeu - de gay re)"
                       : (rssi >= -60 ? " (tot)" : ""));
    }
    console_printf("Opus stream tu S3: %s\r\n",
                   opus_stream_is_active() ? "dang nhan" : "dung");
    console_printf("Thiet bi BT: %d (dang dung: %d)\r\n",
                   bt_a2dp_device_count(), s_last_device);
    console_printf("Wi-Fi/TCP toi S3: %s (AP %s:%u), heap %u\r\n",
                   bt_link_is_connected() ? "da ket noi"
                   : (bt_link_is_ready() ? "dang cho ket noi" : "chua san sang"),
                   BT_LINK_AP_SSID, (unsigned)BT_LINK_TCP_PORT,
                   (unsigned)esp_get_free_heap_size());
}

bool cmd_parse_int_arg(const char *arg, int *out)
{
    if (arg == NULL || *arg == '\0') {
        return false;
    }
    errno = 0;
    char *end = NULL;
    long v = strtol(arg, &end, 10);
    if (end == arg || errno == ERANGE) {
        return false;
    }
    while (*end == ' ' || *end == '\t') {
        end++;
    }
    if (*end != '\0' || v < INT_MIN || v > INT_MAX) {
        return false;
    }
    *out = (int)v;
    return true;
}

int cmd_find_device_by_name(const char *name)
{
    if (name == NULL || *name == '\0') {
        return -1;
    }

    /* Khop chinh xac truoc, roi khop prefix (ten dai, go bang tay). */
    for (int i = 0; i < bt_a2dp_device_count(); i++) {
        const bt_dev_t *d = bt_a2dp_device(i);
        if (d != NULL && strcasecmp(name, d->name) == 0) {
            return i;
        }
    }
    size_t name_len = strlen(name);
    for (int i = 0; i < bt_a2dp_device_count(); i++) {
        const bt_dev_t *d = bt_a2dp_device(i);
        if (d != NULL && strncasecmp(name, d->name, name_len) == 0) {
            return i;
        }
    }

    /* Khong co trong lan quet hien tai -> tim trong danh sach da luu (NVS).
     * Loa da biet BDA van page/ket noi lai duoc ca khi no khong quang ba
     * (vd. sau khi WROOM bi xoa flash va chua 'scan' lan nao). */
    for (int pass = 0; pass < 2; pass++) {
        int saved_count = bt_a2dp_saved_device_count();
        for (int i = 0; i < saved_count; i++) {
            const bt_dev_t *d = bt_a2dp_saved_device(i);
            if (d == NULL) {
                continue;
            }
            bool hit = (pass == 0)
                           ? (strcasecmp(name, d->name) == 0)
                           : (strncasecmp(name, d->name, name_len) == 0);
            if (!hit) {
                continue;
            }
            int idx = bt_a2dp_ensure_device(d);
            if (idx >= 0) {
                return idx;
            }
        }
    }
    return -1;
}

int cmd_last_device(void)
{
    return s_last_device;
}

/* Am luong thiet bi BT: luu NVS + gui AVRCP absolute volume neu dang ket
 * noi. pct < 0 = chi hien thi gia tri hien tai. */
void cmd_volume(int pct)
{
    if (pct < 0) {
        console_printf("Am luong hien tai: %u%%\r\n", (unsigned)bt_a2dp_volume_get());
        return;
    }
    if (pct > 100) {
        console_printf("Am luong phai trong 0..100.\r\n");
        return;
    }
    if (bt_a2dp_volume_set((uint8_t)pct) != ESP_OK) {
        console_printf("Khong luu duoc am luong.\r\n");
        return;
    }
    console_printf("Am luong = %u%% (gain phan mem, ap dung ngay, luu NVS)\r\n",
                   (unsigned)pct);
}

/* ------------------------------------------------------------------ */
/* execute_command: parse + dispatch (UART va TCP di chung duong nay)  */
/* ------------------------------------------------------------------ */

static void execute_command(const char *raw)
{
    char line[BT_LINK_TEXT_LEN];
    snprintf(line, sizeof(line), "%s", raw != NULL ? raw : "");

    char *p = line;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    size_t n = strlen(p);
    while (n > 0 && (p[n - 1] == ' ' || p[n - 1] == '\t')) {
        p[--n] = '\0';
    }
    if (*p == '\0') {
        return;
    }

    char *arg = strchr(p, ' ');
    if (arg != NULL) {
        *arg++ = '\0';
        while (*arg == ' ' || *arg == '\t') {
            arg++;
        }
    }

    for (char *c = p; *c != '\0'; c++) {
        *c = (char)tolower((unsigned char)*c);
    }

#if !DEBUG_MODE
    /* DEBUG_MODE: so tron ("3", "03") cung la ma menu - debug_menu.c tu
     * map sang cm0X. Production van tu choi so tron. */
    if (line_is_digits(p)) {
        console_printf("So menu don khong duoc ho tro; hay dung cm00..cm04 hoac lenh chu.\r\n");
        return;
    }
#endif

#if !DEBUG_MODE
    int v1 = -1;
    if (arg != NULL && *arg != '\0') {
        char *end = NULL;
        v1 = (int)strtol(arg, &end, 10);
        if (end == arg) {
            v1 = -1;
        }
    }
#endif

#if DEBUG_MODE
    debug_execute_command(p, arg);
    return;
#else
    /* Ma menu dung chung voi ESP32-S3: cm00..cm04 (xem print_menu).
     *   cm01            quet BT -> flash     cm02 1|2  dung/ngat ket noi */
    if (p[0] == 'c' && p[1] == 'm' &&
        isdigit((unsigned char)p[2]) && isdigit((unsigned char)p[3]) &&
        p[4] == '\0') {
        int code = (p[2] - '0') * 10 + (p[3] - '0');
        switch (code) {
        case 0:
            print_menu();
            print_control_help();
            break;
        case 1:
            cmd_do_scan();
            break;
        case 2:
            if (v1 == 2) {
                audio_stream_stop();
                bt_a2dp_disconnect();
                console_printf("Da dung stream + ngat ket noi A2DP.\r\n");
            } else if (v1 == 1) {
                audio_stream_stop();
                bt_a2dp_suspend();
                console_printf("Da dung Opus stream (van giu ket noi A2DP).\r\n");
            } else if ((arg == NULL || *arg == '\0') && !console_reply_active()) {
                console_printf("1) Dung Opus stream (giu ket noi A2DP)\r\n");
                console_printf("2) Ngat ket noi A2DP\r\n");
                console_printf("Chon: cm02 1 hoac cm02 2\r\n");
            } else {
                console_printf("Dung: cm02 1|2 (1=dung stream, 2=ngat ket noi)\r\n");
            }
            break;
        case 3:
            cmd_print_status();
            break;
        case 4:
            if (v1 >= 0) {
                cmd_volume(v1);
            } else {
                cmd_volume(-1);
                console_printf("Cai dat: cm04 <0-100> hoac 'volume <0-100>'\r\n");
            }
            break;
        default:
            console_printf("Ma menu '%s' khong hop le (cm00..cm04).\r\n", p);
            break;
        }
        return;
    }

    if (strcmp(p, "help") == 0 || strcmp(p, "?") == 0) {
        print_control_help();
        return;
    }
    if (strcmp(p, "status") == 0 || strcmp(p, "state") == 0 ||
        strcmp(p, "wifi") == 0) {
        cmd_print_status();
        return;
    }
    if (strcmp(p, "devices") == 0 || strcmp(p, "devs") == 0 ||
        strcmp(p, "list") == 0) {
        cmd_print_devices();
        return;
    }
    if (strcmp(p, "scan") == 0) {
        cmd_do_scan();
        return;
    }
    if (strcmp(p, "test-mp3") == 0) {
        cmd_test_mp3();
        return;
    }
    if (strcmp(p, "ping") == 0) {
        console_printf("pong Wi-Fi/TCP connected=%d heap=%u\r\n",
                       (int)bt_link_is_connected(),
                       (unsigned)esp_get_free_heap_size());
        return;
    }
    if (strcmp(p, "connect") == 0) {
        int idx = -1;
        bool numeric = cmd_parse_int_arg(arg, &idx);
        if (numeric && (idx < 0 || idx >= bt_a2dp_device_count())) {
            idx = -1;   /* so thu tu cu (danh sach da doi) -> coi nhu chua tim thay */
        }
        if (!numeric) {
            idx = cmd_find_device_by_name(arg);
        }
        if (idx < 0 && arg != NULL && *arg != '\0') {
            /* WROOM vua bi xoa flash / chua 'scan' lan nao nen danh sach quet
             * trong, du ten da duoc luu ben S3. Tu quet lai mot lan roi thu
             * lai; S3 giu pending du lau de cho ca scan lan connect. */
            console_printf("Chua thay '%s'; dang quet lai Bluetooth...\r\n", arg);
            audio_stream_stop();
            vTaskDelay(pdMS_TO_TICKS(100));
            cmd_do_scan();
            idx = cmd_find_device_by_name(arg);
        }
        if (idx < 0) {
            console_printf("Khong tim thay '%s' (xem 'devices').\r\n", arg);
            console_send_event("connect-failed");
            return;
        }
        if (cmd_connect_device(idx)) {
            console_printf("Da ket noi thiet bi %d.\r\n", idx);
            console_send_event("connect-ok");
        } else {
            console_send_event("connect-failed");
        }
        return;
    }
    if (strcmp(p, "volume") == 0 || strcmp(p, "vol") == 0) {
        int v = -1;
        cmd_parse_int_arg(arg, &v);
        cmd_volume(v);
        return;
    }
    if (strcmp(p, "stop") == 0 || strcmp(p, "opus-stop") == 0) {
        audio_stream_stop();
        bt_a2dp_suspend();
        console_printf("Da dung Opus stream (van giu ket noi A2DP).\r\n");
        return;
    }
    if (strcmp(p, "disconnect") == 0 || strcmp(p, "off") == 0) {
        audio_stream_stop();
        bt_a2dp_disconnect();
        console_printf("Da dung stream + ngat ket noi A2DP.\r\n");
        return;
    }
    if (strcmp(p, "pause") == 0) {
        if (!bt_a2dp_is_connected()) {
            console_printf("Chua ket noi A2DP.\r\n");
            return;
        }
        audio_stream_pause();
        bt_a2dp_suspend();
        bt_link_broadcast_status_code(BT_LINK_STATUS_STREAM_PAUSE,
                                      "stream:pause");
        console_printf("Da pause (giu ket noi). Goi 'resume' de tiep tuc.\r\n");
        return;
    }
    if (strcmp(p, "resume") == 0 || strcmp(p, "continue") == 0) {
        if (!bt_a2dp_is_connected()) {
            console_printf("Chua ket noi A2DP.\r\n");
            return;
        }
        audio_stream_resume();
        bt_a2dp_resume();
        bt_link_broadcast_status_code(BT_LINK_STATUS_STREAM_RESUME,
                                      "stream:resume");
        console_printf("Da resume.\r\n");
        return;
    }

    console_printf("Lenh '%s' khong hop le. Goi 'help' de xem danh sach.\r\n", p);
#endif /* DEBUG_MODE */
}

/* ------------------------------------------------------------------ */
/* API cong khai                                                        */
/* ------------------------------------------------------------------ */

void commands_execute_uart(const char *line)
{
    if (s_cmd_mutex != NULL) {
        xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
    }
    execute_command(line);
    if (s_cmd_mutex != NULL) {
        xSemaphoreGive(s_cmd_mutex);
    }
}

/* Callback chay trong task bt_link khi co lenh TCP tu ESP32-S3. */
void commands_on_remote(const char *command, const uint8_t src[6], uint8_t seq)
{
    ESP_LOGI(TAG, "lenh TCP: %s", command);

    if (line_is_digits(command)) {
        bt_link_send_status(src, seq,
                            "tu choi so don qua TCP; dung ma cm00..cm04 hoac lenh chu");
        return;
    }

    /* ACK ngay truoc khi chay lenh: scan mat ~13-40 giay, connect co the thu
     * 3 lan. Neu khong ACK som, S3 se bao "khong nhan duoc phan hoi" trong
     * luc WROOM van dang lam viec binh thuong. Code = LINK_BUSY (khong phai
     * reply cuoi) nen S3 van tiep tuc cho. */
    char ack[BT_LINK_TEXT_LEN];
    snprintf(ack, sizeof(ack), "da nhan lenh: %s", command);
    bt_link_send_status_code(src, seq, BT_LINK_STATUS_LINK_BUSY, ack);

    if (s_cmd_mutex != NULL) {
        xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
    }
    console_reply_begin(src, seq);

    execute_command(command);

    console_reply_end();
    if (s_cmd_mutex != NULL) {
        xSemaphoreGive(s_cmd_mutex);
    }
}

void commands_print_boot_menu(void)
{
#if DEBUG_MODE
    debug_menu_boot();
#else
    print_menu();
#endif
}
