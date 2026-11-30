/*
 * DEBUG_MODE=1: menu MP3 local doc tu SPIFFS -> giai ma -> A2DP.
 * Doc lap voi ESP32-S3: cm01 quet BT -> flash, cm02 play music, cm03 doi
 * bai giu ket noi, cm04 status + ngat ket noi.
 */
#include "config.h"

#if DEBUG_MODE

#include <ctype.h>
#include <dirent.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "audio/mp3_player.h"
#include "bt_a2dp.h"
#include "commands.h"
#include "console.h"

#define MOUNT_POINT       "/spiffs"
#define PARTITION_LABEL   "storage"
#define MAX_MP3_FILES     32
#define MP3_NAME_LEN      64

static char s_mp3_files[MAX_MP3_FILES][MP3_NAME_LEN];
static int  s_mp3_count;
static int  s_current_file = -1;

static void scan_mp3_files(void)
{
    s_mp3_count = 0;
    DIR *dir = opendir(MOUNT_POINT);
    if (dir == NULL) {
        return;
    }
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL && s_mp3_count < MAX_MP3_FILES) {
        size_t n = strlen(ent->d_name);
        if (n > 4 && strcasecmp(ent->d_name + n - 4, ".mp3") == 0) {
            size_t copy = (n < MP3_NAME_LEN) ? n : (MP3_NAME_LEN - 1);
            memcpy(s_mp3_files[s_mp3_count], ent->d_name, copy);
            s_mp3_files[s_mp3_count][copy] = '\0';
            s_mp3_count++;
        }
    }
    closedir(dir);
}

static void print_mp3_files(void)
{
    if (s_mp3_count == 0) {
        console_printf("Khong co file .mp3 trong SPIFFS.\r\n");
        console_printf("Copy file vao data\\ roi chay: tools\\upload_fs.ps1\r\n");
        return;
    }
    console_printf("Danh sach file MP3 (%d):\r\n", s_mp3_count);
    for (int i = 0; i < s_mp3_count; i++) {
        char full[300];
        struct stat st;
        snprintf(full, sizeof(full), MOUNT_POINT "/%s", s_mp3_files[i]);
        long size = (stat(full, &st) == 0) ? (long)st.st_size : -1;
        console_printf("  %d) %-28s %ld byte\r\n", i, s_mp3_files[i], size);
    }
}

/* Prompt chon so thu tu: sai -> bao loi + hoi lai; Enter/q/quit/het gio
 * -> huy (tra -1) de quay ve menu. */
static int ask_index(const char *prompt, int max)
{
    char line[16];
    for (;;) {
        console_printf("\r\n%s", prompt);
        if (console_read_line(line, sizeof(line), 60000) != 1) {
            console_printf("\r\n(het thoi gian cho - da huy)\r\n");
            return -1;
        }
        if (line[0] == '\0' || !strcasecmp(line, "q") ||
            !strcasecmp(line, "quit") || !strcasecmp(line, "esc")) {
            console_printf("Da huy.\r\n");
            return -1;
        }
        char *end = NULL;
        long v = strtol(line, &end, 10);
        if (end != line && *end == '\0' && v >= 0 && v <= max) {
            return (int)v;
        }
        console_printf("So thu tu khong hop le (0..%d) - nhap lai, "
                       "Enter/q de huy.\r\n", max);
    }
}

static void debug_print_menu(void)
{
    console_printf("\r\n===== WROOM DEBUG: MP3 local (SPIFFS) -> Bluetooth =====\r\n");
    console_printf("0) [cm00] In lai menu\r\n");
    console_printf("1) [cm01] Quet Bluetooth tam thoi -> chon thiet bi\r\n");
    console_printf("2) [cm02] Play music\r\n");
    console_printf("3) [cm03] Doi bai (giu ket noi A2DP)\r\n");
    console_printf("4) [cm04] Trang thai he thong\r\n");
    console_printf("5) [cm05] Cai dat am luong\r\n");
    console_printf("Nhap cm00..cm05 (hoac so 0-5) / scan / devices / files / connect / play / stop / status / volume\r\n");
    console_printf("Lenh: ");
}

static void debug_print_help(void)
{
    console_printf("---- Lenh DEBUG_MODE (MP3 local) ----\r\n");
    console_printf("  cm01 / scan      quet tam thoi (~13s); chi luu thiet bi ket noi thanh cong\r\n");
    console_printf("  cm02             play music: chon loa + file (neu chua co) -> phat lap; 'q'+Enter dung\r\n");
    console_printf("  cm03             doi file khac, giu nguyen ket noi A2DP\r\n");
    console_printf("  cm04             trang thai he thong + chon tiep tuc/huy ket noi\r\n");
    console_printf("  cm05             cai dat am luong 0-100 (luu NVS, gui AVRCP)\r\n");
    console_printf("  devices          liet ke thiet bi Bluetooth\r\n");
    console_printf("  files / list     liet ke file .mp3 trong SPIFFS\r\n");
    console_printf("  connect <n|ten>  ket noi A2DP\r\n");
    console_printf("  play [n]         phat file so n (mac dinh: file hien tai)\r\n");
    console_printf("  stop             dung phat, GIU ket noi A2DP\r\n");
    console_printf("  pause/resume     tam dung / tiep tuc\r\n");
    console_printf("  disconnect       dung phat + ngat ket noi A2DP\r\n");
    console_printf("  status           trang thai A2DP + MP3\r\n");
    console_printf("  volume [0-100]   xem/cai dat am luong (cm05)\r\n");
}

static void debug_cm05(void);

/* Phat lap file s_current_file. Trong luc phat: 'q'/'quit'/'stop' -> dung
 * ve menu (giu ket noi A2DP); 'disconnect' -> ngat luon. Van dung duoc
 * status/cm04, volume/cm05 ngay trong luc phat. Mat ket noi BT thi
 * thu reconnect 1 lan toi thiet bi dang dung truoc khi bo cuoc. */
static void debug_play_loop(void)
{
    if (s_current_file < 0 || s_current_file >= s_mp3_count) {
        console_printf("Chua chon file. Dung cm02/cm03 de chon.\r\n");
        return;
    }
    char path[300];
    snprintf(path, sizeof(path), MOUNT_POINT "/%s", s_mp3_files[s_current_file]);

    bt_a2dp_suspend();
    mp3_player_stop();
    if (mp3_player_start(path) != ESP_OK) {
        console_printf("Khong khoi dong duoc bo giai ma.\r\n");
        bt_a2dp_resume();
        return;
    }
    bt_a2dp_resume();
    console_printf("Dang phat lap: %s  (q=dung, disconnect=ngat, status, volume)\r\n",
                   s_mp3_files[s_current_file]);

    char line[32];
    bool reconnect_tried = false;
    while (1) {
        /* mp3_player tu lap file (gapless); o day chi giam sat ket noi BT
         * moi 300 ms (console_read_line timeout) de thu reconnect khi rot. */
        if (!mp3_player_is_running()) {
            console_printf("\r\n[bo giai ma da dung]\r\n");
            return;
        }
        if (!bt_a2dp_is_connected()) {
            if (!reconnect_tried && cmd_last_device() >= 0) {
                reconnect_tried = true;
                console_printf("\r\n[mat ket noi Bluetooth - thu ket noi lai...]\r\n");
                if (!cmd_connect_device(cmd_last_device())) {
                    console_printf("Khong ket noi lai duoc.\r\n");
                    mp3_player_stop();
                    return;
                }
                bt_a2dp_resume();
            } else {
                console_printf("\r\n[mat ket noi A2DP - da dung phat]\r\n");
                mp3_player_stop();
                return;
            }
        } else {
            reconnect_tried = false;
        }

        if (console_read_line(line, sizeof(line), 300) == 1) {
            if (!strcasecmp(line, "q") || !strcasecmp(line, "quit") ||
                !strcasecmp(line, "stop")) {
                mp3_player_stop();
                bt_a2dp_suspend();
                console_printf("\r\nDa dung phat (giu ket noi A2DP).\r\n");
                return;
            }
            if (!strcasecmp(line, "disconnect")) {
                mp3_player_stop();
                bt_a2dp_disconnect();
                console_printf("\r\nDa dung phat + ngat ket noi A2DP.\r\n");
                return;
            }
            /* Lenh dung duoc ngay trong luc phat: status + am luong. */
            if (!strcasecmp(line, "status") || !strcasecmp(line, "cm04")) {
                cmd_print_status();
                console_printf("MP3: dang phat\r\n");
                continue;
            }
            if (!strcasecmp(line, "volume") || !strcasecmp(line, "vol")) {
                cmd_volume(-1);
                continue;
            }
            if (!strncasecmp(line, "volume ", 7) ||
                !strncasecmp(line, "vol ", 4)) {
                const char *arg = strchr(line, ' ');
                int v = -1;
                if (arg != NULL && cmd_parse_int_arg(arg + 1, &v)) {
                    cmd_volume(v);
                } else {
                    cmd_volume(-1);
                }
                continue;
            }
            if (!strcasecmp(line, "cm05") || !strcasecmp(line, "5")) {
                debug_cm05();
                continue;
            }
            console_printf("Dang phat: chi nhan q / disconnect / status / volume.\r\n");
        }
    }
}

/* Chon file MP3: in ds + hoi so thu tu. Tra ve index hoac -1 (da huy). */
static int debug_pick_file(void)
{
    scan_mp3_files();
    if (s_mp3_count == 0) {
        print_mp3_files();
        return -1;
    }
    print_mp3_files();
    return ask_index("Chon so thu tu file MP3: ", s_mp3_count - 1);
}

/* Dam bao da ket noi A2DP: neu chua co ds thiet bi -> quet; chua ket noi
 * -> chon thiet bi + connect. Tra ve true neu da san sang phat. */
static bool debug_ensure_connected(void)
{
    if (bt_a2dp_device_count() == 0) {
        console_printf("Chua co danh sach thiet bi - quet truoc (cm01)...\r\n");
        cmd_do_scan();
    }
    if (bt_a2dp_device_count() == 0) {
        return false;
    }
    if (bt_a2dp_is_connected()) {
        return true;
    }
    cmd_print_devices();
    int dev = ask_index("Chon so thu tu thiet bi: ", bt_a2dp_device_count() - 1);
    if (dev < 0) {
        return false;
    }
    if (!cmd_connect_device(dev)) {
        return false;
    }
    console_printf("Da ket noi thiet bi %d.\r\n", dev);
    return true;
}

/* cm02 "Play music": phat file hien tai; thieu ket noi/file thi hoi chon
 * phan con thieu roi vao vong phat lap. */
static void debug_cm02(void)
{
    if (!debug_ensure_connected()) {
        return;
    }
    if (s_mp3_count == 0) {
        scan_mp3_files();
    }
    if (s_current_file < 0 || s_current_file >= s_mp3_count) {
        int f = debug_pick_file();
        if (f < 0) {
            return;
        }
        s_current_file = f;
    }
    debug_play_loop();
}

/* cm03: doi file khac, giu nguyen ket noi A2DP. */
static void debug_cm03(void)
{
    if (!bt_a2dp_is_connected()) {
        console_printf("Chua ket noi A2DP - dung cm02 de ket noi truoc.\r\n");
        return;
    }
    scan_mp3_files();
    if (s_mp3_count == 0) {
        print_mp3_files();
        return;
    }
    if (s_mp3_count == 1) {
        /* Chi co 1 file: khong co gi de "doi" - phat lai luon file do. */
        console_printf("Chi co 1 file MP3 - phat lai: %s\r\n", s_mp3_files[0]);
        s_current_file = 0;
        debug_play_loop();
        return;
    }
    print_mp3_files();
    int f = ask_index("Chon so thu tu file MP3 moi: ", s_mp3_count - 1);
    if (f < 0) {
        return;
    }
    s_current_file = f;
    debug_play_loop();
}

/* cm04: trang thai he thong; neu dang ket noi A2DP thi hoi tiep tuc hay
 * huy ket noi (mac dinh Enter = tiep tuc). */
static void debug_cm04(void)
{
    cmd_print_status();
    console_printf("MP3: %s (%s)\r\n",
                   mp3_player_is_running() ? "dang phat" : "dung",
                   mp3_player_is_paused() ? "pause" : "");
    if (!bt_a2dp_is_connected()) {
        console_printf("Chua ket noi A2DP.\r\n");
        return;
    }
    console_printf("1) Tiep tuc ket noi\r\n");
    console_printf("2) Huy ket noi\r\n");
    console_printf("Chon (Enter = 1): ");
    char line[16];
    if (console_read_line(line, sizeof(line), 30000) != 1) {
        console_printf("\r\n(het thoi gian cho - giu ket noi)\r\n");
        return;
    }
    if (line[0] == '2') {
        mp3_player_stop();
        bt_a2dp_disconnect();
        console_printf("Da dung phat + huy ket noi A2DP.\r\n");
    }
}

/* cm05: hoi am luong 0-100 -> luu NVS + gui AVRCP neu dang ket noi. */
static void debug_cm05(void)
{
    console_printf("Am luong hien tai: %u%%\r\n", (unsigned)bt_a2dp_volume_get());
    char line[16];
    console_printf("Nhap am luong 0-100 (Enter = giu nguyen, q = huy): ");
    if (console_read_line(line, sizeof(line), 60000) != 1) {
        console_printf("\r\n(het thoi gian cho - da huy)\r\n");
        return;
    }
    if (line[0] == '\0') {
        return;
    }
    if (!strcasecmp(line, "q") || !strcasecmp(line, "quit")) {
        console_printf("Da huy.\r\n");
        return;
    }
    char *end = NULL;
    long v = strtol(line, &end, 10);
    if (end == line || *end != '\0' || v < 0 || v > 100) {
        console_printf("Gia tri khong hop le (0..100).\r\n");
        return;
    }
    cmd_volume((int)v);
}

void debug_execute_command(const char *p, char *arg)
{
    /* So tron = ma menu: "3"/"03" -> cm03 (phong truong hop 'cm' bi mat
     * do go cham/nhieu, hoac user chi go so menu). */
    char cm_buf[8];
    if (p[0] != '\0' && p[0] >= '0' && p[0] <= '9') {
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end != p && *end == '\0' && v >= 0 && v <= 40) {
            snprintf(cm_buf, sizeof(cm_buf), "cm%02ld", v);
            p = cm_buf;
        }
    }
    if (p[0] == 'c' && p[1] == 'm' &&
        isdigit((unsigned char)p[2]) && isdigit((unsigned char)p[3]) &&
        p[4] == '\0') {
        switch ((p[2] - '0') * 10 + (p[3] - '0')) {
        case 0: debug_print_menu(); return;
        case 1: cmd_do_scan(); return;
        case 2: debug_cm02(); return;
        case 3: debug_cm03(); return;
        case 4: debug_cm04(); return;
        case 5: debug_cm05(); return;
        default:
            console_printf("Ma menu '%s' khong hop le (cm00..cm05).\r\n", p);
            return;
        }
    }
    if (strcmp(p, "help") == 0 || strcmp(p, "?") == 0) {
        debug_print_help();
        return;
    }
    if (strcmp(p, "status") == 0 || strcmp(p, "state") == 0) {
        cmd_print_status();
        console_printf("MP3: %s (%s)\r\n",
                       mp3_player_is_running() ? "dang phat" : "dung",
                       mp3_player_is_paused() ? "pause" : "");
        return;
    }
    if (strcmp(p, "volume") == 0 || strcmp(p, "vol") == 0) {
        int v = -1;
        cmd_parse_int_arg(arg, &v);
        cmd_volume(v);
        return;
    }
    if (strcmp(p, "devices") == 0 || strcmp(p, "devs") == 0) {
        cmd_print_devices();
        return;
    }
    if (strcmp(p, "scan") == 0) {
        cmd_do_scan();
        return;
    }
    if (strcmp(p, "files") == 0 || strcmp(p, "list") == 0) {
        if (s_mp3_count == 0) {
            scan_mp3_files();
        }
        print_mp3_files();
        return;
    }
    if (strcmp(p, "connect") == 0) {
        int idx = -1;
        if (cmd_parse_int_arg(arg, &idx)) {
        } else {
            idx = cmd_find_device_by_name(arg);
        }
        if (idx < 0) {
            console_printf("Dung: connect <so thu tu|ten thiet bi>\r\n");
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
    if (strcmp(p, "play") == 0) {
        if (arg != NULL && *arg != '\0') {
            int f = atoi(arg);
            if (f < 0 || f >= s_mp3_count) {
                console_printf("File khong hop le (0..%d).\r\n", s_mp3_count - 1);
                return;
            }
            s_current_file = f;
        }
        if (s_current_file < 0 && s_mp3_count > 0) {
            s_current_file = 0;
        }
        debug_play_loop();
        return;
    }
    if (strcmp(p, "stop") == 0 || strcmp(p, "q") == 0 ||
        strcmp(p, "quit") == 0) {
        mp3_player_stop();
        bt_a2dp_suspend();
        console_printf("Da dung phat (giu ket noi A2DP).\r\n");
        return;
    }
    if (strcmp(p, "disconnect") == 0 || strcmp(p, "off") == 0) {
        mp3_player_stop();
        bt_a2dp_disconnect();
        console_printf("Da dung phat + ngat ket noi A2DP.\r\n");
        return;
    }
    if (strcmp(p, "pause") == 0) {
        mp3_player_pause();
        bt_a2dp_suspend();
        console_printf("Da pause.\r\n");
        return;
    }
    if (strcmp(p, "resume") == 0 || strcmp(p, "continue") == 0) {
        mp3_player_resume();
        bt_a2dp_resume();
        console_printf("Da resume.\r\n");
        return;
    }
    console_printf("Lenh '%s' khong hop le. Goi 'help' de xem danh sach.\r\n", p);
}

/* Khoi tao phan DEBUG_MODE trong app_main: mount SPIFFS + nap danh sach
 * file MP3 + tao decoder MP3. Khong khoi tao audio_stream (Opus) de tiet
 * kiem heap cho Helix. */
esp_err_t debug_menu_init(void)
{
    esp_vfs_spiffs_conf_t spiffs_conf = {
        .base_path = MOUNT_POINT,
        .partition_label = PARTITION_LABEL,
        .max_files = 4,
        .format_if_mount_failed = false,
    };
    esp_err_t ret = esp_vfs_spiffs_register(&spiffs_conf);
    if (ret != ESP_OK) {
        console_printf("Mount SPIFFS that bai (%s). Nap filesystem: tools\\upload_fs.ps1\r\n",
                       esp_err_to_name(ret));
    } else {
        size_t total = 0, used = 0;
        if (esp_spiffs_info(PARTITION_LABEL, &total, &used) == ESP_OK) {
            console_printf("SPIFFS: %u/%u byte da dung\r\n",
                           (unsigned)used, (unsigned)total);
        }
        scan_mp3_files();
        console_printf("Tim thay %d file MP3.\r\n", s_mp3_count);
    }
    if (mp3_player_init() != ESP_OK) {
        console_printf("Khoi tao MP3 player that bai.\r\n");
    }
    return ESP_OK;
}

void debug_menu_boot(void)
{
    debug_print_menu();
}

#endif /* DEBUG_MODE */
