#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* Chi dung khi DEBUG_MODE=1: giai ma MP3 tu SPIFFS -> PCM 44.1 kHz stereo
 * -> ring buffer -> A2DP. Duong Opus tu S3 nam trong audio_stream.c/h. */

/* Tao task giai ma + ring buffer 1 lan luc khoi dong (nen goi truoc khi init
 * Bluetooth de tranh phan manh heap). Goi lai nhieu lan khong sao. */
esp_err_t mp3_player_init(void);

/* Bat dau giai ma file mp3 va day PCM (44.1 kHz, 16-bit, stereo) vao ring buffer.
 * File duoc tu dong lap lai (gapless, khong reset ring) cho toi khi goi
 * mp3_player_stop(). Tra ve ESP_OK neu task giai ma duoc tao. */
esp_err_t mp3_player_start(const char *path);

/* Dung phat, giai phong task. */
void mp3_player_stop(void);

/* Doc PCM cho A2DP data callback (khong block). Tra ve so byte doc duoc (0..len). */
int32_t mp3_player_read(void *buf, int32_t len);

bool mp3_player_is_running(void);

/* Ring PCM 44.1 kHz stereo cho A2DP (~93 ms muc tieu, fallback 46/23 ms khi
 * heap 320 KB khong du cho BT A2DP media buffers). */
#define MP3_STREAM_RING_TRY_BYTES   (16 * 1024)
#define MP3_STREAM_RING_MIN_BYTES   (4 * 1024)

/* Tam dung / tiep tuc.  Vi tri trong file duoc giu nguyen, A2DP gui im lang
 * trong luc pause (data callback van duoc goi). */
void mp3_player_pause(void);
void mp3_player_resume(void);
bool mp3_player_is_paused(void);

/* Ket qua test giai ma (khong phat ra Bluetooth). */
typedef struct {
    bool ok;
    uint32_t frames;
    uint32_t errors;
    uint32_t pcm_samples;       /* sample stereo 44100 Hz sau resample */
    uint32_t duration_ms;
    int sample_rate;
    int channels;
    int bitrate_kbps;
} mp3_selftest_result_t;

/* Giai ma toan bo file de kiem tra bo giai ma Helix (khong can Bluetooth). */
esp_err_t mp3_player_selftest(const char *path, mp3_selftest_result_t *out);
