#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* ================================================================== */
/* Audio stream: PCM 44.1 kHz stereo -> A2DP source                    */
/* ================================================================== */

/* Khoi tao ring PCM + mutex + hang doi Opus. Goi o app_main TRUOC
 * bt_a2dp_init de claim RAM khi heap con nguyen ven. */
esp_err_t audio_stream_init(void);

/* Doc PCM cho A2DP data callback (khong block, KHONG decode Opus o day).
 * Tra ve so byte doc duoc (0..len); 0 = im lang / chua co stream. */
int32_t audio_stream_read(void *buf, int32_t len);

/* Dung moi stream audio (Opus tu S3). */
void audio_stream_stop(void);

bool audio_stream_is_running(void);
void audio_stream_pause(void);
void audio_stream_resume(void);
bool audio_stream_is_paused(void);

/* ================================================================== */
/* Opus stream tu ESP32-S3                                             */
/* ================================================================== */
/* S3 doc mic -> PCM -> Opus encode (24 kHz mono 24 kbps), hoac forward
 * Opus voice tu AI server. WROOM decode Opus -> resample 44.1 kHz
 * stereo -> ring -> A2DP. OPUS_DATA di TCP (nho, can tin cay). */

esp_err_t opus_stream_start(int channels, int sample_rate);
bool opus_stream_write(const void *data, size_t length);
void opus_stream_end(void);      /* S3 bao het stream: drain queue */
void opus_stream_stop(void);     /* dung khan cap, giai phong decoder */
bool opus_stream_is_active(void);

/* Thong ke chan doan duong Opus -> PCM -> A2DP (gui nguoc ve S3 qua
 * bt_link_broadcast_status de xem tren UART S3). */
typedef struct {
    uint32_t packets;       /* so goi OPUS_DATA da giai ma duoc */
    uint32_t failures;      /* so goi decode loi / bi drop vi ring day */
    int peak;               /* dinh |sample| PCM sau decode (0 = im lang) */
    uint32_t clipped;       /* so sample cham +-32767 sau decode (meo/clip) */
    uint32_t pcm_bytes;     /* byte PCM 44.1k stereo da day vao ring */
    size_t ring_used;       /* byte dang co trong ring */
    size_t ring_total;      /* suc chua ring */
    int rate;               /* sample rate decoder */
    int channels;
    bool paused;
    bool input_closed;      /* da nhan OPUS_END */
    uint8_t pending;        /* so goi Opus dang cho decode */
    uint8_t pending_max;    /* suc chua hang doi */
} opus_stream_stats_t;

void opus_stream_get_stats(opus_stream_stats_t *out);
