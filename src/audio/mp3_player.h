#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* Giai ma MP3 tu SPIFFS -> PCM 44.1 kHz stereo -> ring buffer -> A2DP. */

/* Tao ring buffer; task decode chi duoc tao khi start phat MP3. */
esp_err_t mp3_player_init(void);

/* Bat dau giai ma file mp3 va day PCM (44.1 kHz, 16-bit, stereo) vao ring buffer.
 * File duoc tu dong lap lai (gapless) cho toi khi goi mp3_player_stop(). */
esp_err_t mp3_player_start(const char *path);
/* Phat mot lan, khong lap file. */
esp_err_t mp3_player_start_once(const char *path);

/* Dung phat va cho decoder task ket thuc. */
void mp3_player_stop(void);
/* Giai phong ring/semaphore/task sau khi da phat xong. */
esp_err_t mp3_player_deinit(void);

/* Doc PCM cho A2DP data callback (khong block). Tra ve so byte doc duoc (0..len). */
int32_t mp3_player_read(void *buf, int32_t len);

bool mp3_player_is_running(void);
bool mp3_player_has_data(void);
bool mp3_player_is_drained(void);
bool mp3_player_failed(void);

/* Keep a contiguous internal-heap reserve for Bluetooth's SBC media buffers. */
#define MP3_STREAM_RING_TRY_BYTES   (6 * 1024)
#define MP3_STREAM_RING_MIN_BYTES   (4 * 1024)

/* Tam dung / tiep tuc.  Vi tri trong file duoc giu nguyen, A2DP gui im lang
 * trong luc pause (data callback van duoc goi). */
void mp3_player_pause(void);
void mp3_player_resume(void);
bool mp3_player_is_paused(void);
