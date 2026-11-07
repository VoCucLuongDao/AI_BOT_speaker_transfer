#pragma once

/* ================================================================== */
/* Cau hinh chung ESP32-WROOM speaker                                   */
/* File nay PHAI dong bo voi src/config.h trong project ESP32-S3       */
/* (D:\git\AI_BOT) — cung mot he thong AI_BOT.                         */
/* ================================================================== */

/* --- Wi-Fi: WROOM la STA client, join SoftAP do ESP32-S3 phat --- */
#define AI_BOT_AP_SSID       "AI_BOT"        /* AP_NAME  (SoftAP tren S3) */
#define AI_BOT_AP_PASSWORD   "123456789"     /* AP_PASSWORD              */
#define BT_LINK_TCP_PORT     3333            /* TCP control + Opus stream */
#define BT_LINK_AP_IP        "192.168.4.1"   /* IP cua S3 tren SoftAP    */

/* --- Bluetooth: ten thiet bi A2DP source --- */
#define BT_SPEAKER_NAME      "ESP32_BT_Speaker"

/* --- Console UART1 (COM3 tren PC): GPIO16 RX / GPIO17 TX --- */
#define CONSOLE_UART_NUM     1
#define CONSOLE_UART_BAUD    115200
#define CONSOLE_UART_TX_PIN  17
#define CONSOLE_UART_RX_PIN  16

/* ================================================================== */
/* DEBUG_MODE                                                          */
/*   0 (mac dinh): firmware production - nhan Opus stream tu ESP32-S3   */
/*                 qua TCP, menu cm00..cm05 dong bo voi S3.             */
/*   1          : firmware test local - menu MP3 rieng: cm01 quet BT->flash, */
/*                 cm02 play music (chon loa+file neu chua co, phat lap,    */
/*                 'q' de dung), cm03 doi bai giu ket noi, cm04 status +     */
/*                 chon tiep tuc/huy ket noi. File doc tu SPIFFS            */
/*                 (partition "storage", nap bang tools/upload_fs.ps1).     */
/* ================================================================== */
#define DEBUG_MODE           0
