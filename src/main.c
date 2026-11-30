/*
 * ESP32-WROOM -> Bluetooth (A2DP Source + Opus stream)
 *
 * Module:
 *   console/   - UART1 console (COM3) + mirror output ve S3 qua TCP
 *   control/   - command dispatcher cm00..cm04 (UART + TCP), DEBUG_MODE menu
 *   audio/     - audio_stream (Opus tu S3 -> PCM -> A2DP), mp3_player (DEBUG)
 *   bt/        - bt_a2dp (A2DP source + device cache NVS), bt_link (Wi-Fi STA
 *                + TCP toi SoftAP AI_BOT tren ESP32-S3)
 *   config.h   - moi define chung (AP, UART, DEBUG_MODE) - dong bo voi S3
 *
 * DEBUG_MODE=0 (mac dinh): nhan Opus stream tu S3, menu cm00..cm04.
 * DEBUG_MODE=1          : menu MP3 local tu SPIFFS (cm01 quet / cm02 phat
 *                          lap / cm03 doi bai), doc lap voi S3.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "audio_stream.h"
#include "bt_a2dp.h"
#include "bt_link.h"
#include "commands.h"
#include "config.h"
#include "console.h"
#include "debug_menu.h"

#define TAG "app"

void app_main(void)
{
    console_init();
    vTaskDelay(pdMS_TO_TICKS(200));
    console_flush_rx();

    commands_init();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        console_printf("NVS init that bai: %s\r\n", esp_err_to_name(ret));
        return;
    }

#if DEBUG_MODE
    /* DEBUG_MODE: mount SPIFFS + nap danh sach file MP3 + tao decoder MP3.
     * Khong khoi tao audio_stream (Opus) de tiet kiem heap cho Helix. */
    debug_menu_init();
#else
    /* Tao ring PCM + mutex + hang doi Opus TRUOC khi Bluetooth chiem heap. */
    if (audio_stream_init() != ESP_OK) {
        console_printf("Khoi tao audio stream that bai (het RAM).\r\n");
    }
#endif

    console_printf("Khoi tao Bluetooth...\r\n");
    ret = bt_a2dp_init();
    if (ret != ESP_OK) {
        console_printf("Khoi tao Bluetooth that bai: %s\r\n", esp_err_to_name(ret));
        return;
    }
    ret = bt_a2dp_load_device_cache();
    if (ret == ESP_OK) {
        console_printf("Da nap %d thiet bi A2DP tung ket noi thanh cong tu NVS.\r\n",
                       bt_a2dp_device_count());
    } else if (ret == ESP_ERR_NVS_NOT_FOUND) {
        console_printf("Chua co thiet bi A2DP da ket noi trong NVS; cm01 de quet.\r\n");
    } else {
        console_printf("Nap danh sach thiet bi A2DP da ket noi that bai: %s\r\n",
                       esp_err_to_name(ret));
    }
    console_printf("Bluetooth san sang (ten: \"%s\")\r\n", BT_SPEAKER_NAME);

    /* Wi-Fi STA client joins the S3 SoftAP and opens a TCP control link. */
    console_printf("Ket noi Wi-Fi AP %s cua ESP32-S3...\r\n", BT_LINK_AP_SSID);
    bt_link_set_command_handler(commands_on_remote);
    ret = bt_link_init();
    if (ret == ESP_OK) {
        console_printf("Wi-Fi/TCP dang ket noi S3 (port %u).\r\n",
                       (unsigned)BT_LINK_TCP_PORT);
    } else {
        console_printf("Wi-Fi/TCP init that bai (%s) - chi dieu khien duoc qua UART.\r\n",
                       esp_err_to_name(ret));
    }

    console_printf("RAM trong: %u byte\r\n", (unsigned)esp_get_free_heap_size());
    commands_print_boot_menu();
    console_flush_rx();     /* bo nhieu sinh ra trong luc khoi tao Bluetooth */

    char line[64];
#if !DEBUG_MODE
    bool s_link_lost_reported = false;
#endif
    while (1) {
        if (console_read_line(line, sizeof(line), 200) == 1) {
            char *p = line;
            while (*p == ' ' || *p == '\t') {
                p++;
            }
            if (*p == '\0') {
                console_printf("Lenh: ");
                continue;
            }

            bool menu_only = strcasecmp(p, "cm00") == 0;

            commands_execute_uart(p);

            if (menu_only) {
                continue;
            }
            console_printf("[trang thai: %s]\r\n", bt_a2dp_state_str());
            console_printf("Lenh: ");
        }

#if !DEBUG_MODE
        /* Mat ket noi BT thi dung Opus stream (ring day -> drop PCM,
         * A2DP reconnect lai phat tiep duoc). Chi dung khi da ngat han,
         * tranh dung som luc A2DP vua bat stream. */
        if (opus_stream_is_active() && !bt_a2dp_is_connected()) {
            if (!s_link_lost_reported) {
                s_link_lost_reported = true;
                console_printf("\r\n[mat ket noi Bluetooth - da dung Opus stream]\r\nLenh: ");
            }
            audio_stream_stop();
        } else if (bt_a2dp_is_connected()) {
            s_link_lost_reported = false;
        }
#endif /* !DEBUG_MODE */
    }
}
