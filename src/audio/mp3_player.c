#include "config.h"

#if DEBUG_MODE

/*
 * Giai ma MP3 tu SPIFFS -> PCM 44100 Hz / 16-bit / stereo trong ring buffer.
 * A2DP source data callback se doc tu day.
 *
 * Bo giai ma: Helix (component esp-libhelix-mp3).
 *
 * Task giai ma duoc tao 1 lan luc khoi dong va giu nguyen (khong tao huy moi
 * lan phat) de tranh loi cap phat stack khi heap da bi phan manh boi A2DP.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "mp3_player.h"
#include "mp3dec.h"

#define TAG                 "mp3"
#define OUT_HZ              44100
#define OUT_CH              2
#define READ_CHUNK          1024
#define MAX_FRAME_BYTES     2048            /* > frame MP3 lon nhat (1441 byte) */
#define IN_CAP              (READ_CHUNK + MAX_FRAME_BYTES)
#define MAX_SRC_SAMPLES     1152            /* 1 frame MP3: toi da 1152 sample/kenh */
#define OUT_SAMPLES         1280            /* du cho 1152 sample @ 48 kHz -> 44.1 kHz */
#define PLAYER_TASK_STACK   (8 * 1024)

typedef struct {
    uint32_t frames;
    uint32_t errors;
    uint32_t pcm_samples;       /* so sample stereo sau resample */
    int sample_rate;
    int channels;
    int bitrate_kbps;
} decode_stats_t;

static StreamBufferHandle_t s_ring;
static TaskHandle_t s_task;
static SemaphoreHandle_t s_done;        /* task bao da giai ma xong */
static volatile bool s_running;
static volatile bool s_paused;          /* tam dung, giu nguyen vi tri file */
static char s_path[300];


/* Bo dem dung chung, cap static de khong phu thuoc malloc luc dang phat.
 * s_in KHONG de static: .bss chiem DRAM moi luc ke ca khi khong phat ->
 * cap heap chi khi thuc su phat MP3 (player_task/selftest_task). s_out
 * giu static vi resample can buffer lien tuc. */
static int16_t s_out[OUT_SAMPLES * OUT_CH];

/* Bo resample tuyen tinh, giu trang thai giua cac frame de khong bi dut */
static int16_t s_last[OUT_CH];
/* float thay double: ESP32 khong co double-precision FPU -> double bi
 * software-emulate, resample 44.1kHz stereo qua double qua cham. */
static float s_t;

static void player_task(void *arg);

static inline int16_t sample_at(const int16_t *pcm, int idx, int ch, int channels)
{
    if (idx < 0) {
        return 0;
    }
    if (ch >= channels) {
        return pcm[idx * channels];             /* mono -> nhan doi kenh */
    }
    return pcm[idx * channels + ch];
}

/* Chuyen 1 frame da giai ma sang 44100 Hz stereo, ghi vao out (toi da out_cap sample).
 * Tra ve so sample stereo da tao. */
static size_t resample_frame(const int16_t *pcm, int samples, int channels, int hz,
                             int16_t *out, size_t out_cap)
{
    if (samples <= 0 || hz <= 0) {
        return 0;
    }

    float step = (float)hz / (float)OUT_HZ;  /* so sample nguon cho 1 sample ra */
    size_t produced = 0;

    /* s_t = 0 ung voi s_last[]; s_t = k+1 ung voi pcm[k] */
    while (s_t < samples) {
        int idx = (int)s_t;
        float frac = s_t - idx;

        /* produced dem stereo frame; out_cap = so frame toi da (1280).
         * Frame MP3 1152 sample @48k can ~1058 frame @44.1k. */
        if (produced >= out_cap) {
            break;
        }
        for (int c = 0; c < OUT_CH; c++) {
            int16_t a = (idx == 0) ? s_last[c] : sample_at(pcm, idx - 1, c, channels);
            int16_t b = sample_at(pcm, idx, c, channels);
            out[produced * OUT_CH + c] = (int16_t)(a + (b - a) * frac);
        }
        produced++;
        s_t += step;
    }

    s_t -= samples;
    if (s_t < 0) {
        s_t = 0;
    }
    for (int c = 0; c < OUT_CH; c++) {
        s_last[c] = sample_at(pcm, samples - 1, c, channels);
    }

    return produced;
}

/* Dang phat (file local MP3 hoac Opus stream tu S3)? */
static inline bool playback_active(void)
{
    return s_running;
}

/* Doc them du lieu MP3 tu file vao in[] cho day IN_CAP. Tra ve so byte
 * hien co. eof chi bat khi file het. */
static size_t fill_input(FILE *file, uint8_t *in, size_t len, bool *eof)
{
    if (*eof || len >= IN_CAP) {
        return len;
    }
    size_t n = fread(in + len, 1, IN_CAP - len, file);
    if (n == 0) {
        *eof = true;
    }
    return len + n;
}

/* Thieu du lieu de giai ma: doc them / bo 1 byte khi frame hong.
 * Tra ve false neu phai dung giai ma. */
static bool refill_or_resync(FILE *file, uint8_t *in, size_t *len, bool *eof)
{
    const size_t nl = fill_input(file, in, *len, eof);
    if (nl > *len) {
        *len = nl;
        return true;
    }
    if (*len >= IN_CAP || *eof) {
        /* Frame hong hoac het du lieu: nhay 1 byte thu lai. */
        if (*len <= 1) {
            return false;
        }
        memmove(in, in + 1, *len - 1);
        (*len)--;
        return true;
    }
    return false;
}

/*
 * Vong lap giai ma chung.
 * to_ring = true : day PCM vao ring cho A2DP (dung khi dang phat).
 * to_ring = false: chi dem sample (dung cho test giai ma).
 */
static void decode_loop(FILE *file, HMP3Decoder dec, uint8_t *in, int16_t *pcm,
                        int16_t *out, bool to_ring, decode_stats_t *st)
{
    bool eof = false;
    size_t len = fill_input(file, in, 0, &eof);

    s_t = 0;
    memset(s_last, 0, sizeof(s_last));

    while (to_ring ? playback_active() : true) {
        /* Pause: block here so the file position is preserved.  A2DP keeps
         * asking for PCM but mp3_player_read() returns 0 -> the data callback
         * sends silence, which is exactly what a paused source should do. */
        if (to_ring) {
            while (playback_active() && s_paused) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            if (!playback_active()) {
                break;
            }
        }

        if (len < 4) {
            if (!refill_or_resync(file, in, &len, &eof)) {
                break;
            }
            continue;
        }

        int off = MP3FindSyncWord(in, (int)len);
        if (off < 0) {
            /* Chua thay sync word: o che do stream rat co the chi la chua nhan
             * du byte -> uu tien doc them truoc khi vut du lieu. */
            if (!eof && len < IN_CAP && refill_or_resync(file, in, &len, &eof)) {
                continue;
            }
            /* Giu lai byte 0xFF cuoi cung (co the la nua dau sync word) */
            size_t keep = (in[len - 1] == 0xFF) ? 1 : 0;
            if (keep) {
                in[0] = in[len - 1];
            }
            len = keep;
            if (eof) {
                break;
            }
            if (!refill_or_resync(file, in, &len, &eof)) {
                break;
            }
            continue;
        }
        if (off > 0) {
            memmove(in, in + off, len - off);
            len -= off;
        }

        const unsigned char *p = in;
        size_t avail = len;
        int rc = MP3Decode(dec, &p, &avail, pcm, 0);

        if (rc == ERR_MP3_INDATA_UNDERFLOW) {
            /* Frame chua du du lieu: doc them / cho them */
            if (!refill_or_resync(file, in, &len, &eof)) {
                break;
            }
            continue;
        }

        size_t used = len - avail;      /* so byte MP3Decode da tieu thu */
        if (used == 0) {
            if (!refill_or_resync(file, in, &len, &eof)) {
                break;
            }
            continue;
        }
        memmove(in, in + used, len - used);
        len -= used;

        if (rc == 0) {
            MP3FrameInfo info;
            MP3GetLastFrameInfo(dec, &info);
            int samples = (info.nChans > 0) ? info.outputSamps / info.nChans : 0;

            if (samples > 0 && samples <= MAX_SRC_SAMPLES) {
                size_t out_samples = resample_frame(pcm, samples, info.nChans,
                                                    info.samprate, out, OUT_SAMPLES);
                size_t bytes = out_samples * OUT_CH * sizeof(int16_t);

                if (to_ring) {
                    size_t sent = 0;
                    while (sent < bytes && playback_active() && !s_paused) {
                        sent += xStreamBufferSend(s_ring, (uint8_t *)out + sent, bytes - sent,
                                                  pdMS_TO_TICKS(100));
                    }
                } else {
                    st->pcm_samples += out_samples;
                }

                st->frames++;
                if (st->frames == 1) {
                    st->sample_rate = info.samprate;
                    st->channels = info.nChans;
                    st->bitrate_kbps = info.bitrate / 1000;
                    ESP_LOGI(TAG, "Frame dau: %d Hz, %d kenh, %d kbps",
                             info.samprate, info.nChans, info.bitrate / 1000);
                }
                if (to_ring && st->frames == 200) {
                    ESP_LOGI(TAG, "stack con lai: %u byte",
                             (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
                }
            }
        } else if (rc != ERR_MP3_MAINDATA_UNDERFLOW) {
            st->errors++;
            if (st->errors <= 5 || (st->errors % 200) == 0) {
                ESP_LOGW(TAG, "Loi giai ma %d (da gap %lu lan)", rc,
                         (unsigned long)st->errors);
            }
        }

        len = fill_input(file, in, len, &eof);
    }
}

esp_err_t mp3_player_init(void)
{
    if (s_task != NULL) {
        return ESP_OK;
    }

    if (s_ring == NULL) {
        /* Cap dong 1 lan luc init (main goi truoc bt_a2dp_init khi heap con
         * trong); static .bss 48 KB khong vua DRAM 320 KB cua WROOM.
         * Thu 16 KB truoc, giam dan khi heap chat (BT A2DP buffers). */
        for (size_t want = MP3_STREAM_RING_TRY_BYTES;
             want >= MP3_STREAM_RING_MIN_BYTES; want -= 4 * 1024) {
            s_ring = xStreamBufferCreate(want, OUT_CH * sizeof(int16_t));
            if (s_ring != NULL) {
                break;
            }
        }
        if (s_ring == NULL) {
            ESP_LOGE(TAG, "Khong tao duoc ring buffer");
            return ESP_ERR_NO_MEM;
        }
    }

    if (s_done == NULL) {
        s_done = xSemaphoreCreateBinary();
        if (s_done == NULL) {
            ESP_LOGE(TAG, "Khong tao duoc semaphore");
            return ESP_ERR_NO_MEM;
        }
    }

    /* Khong tao player_task o day: task can 8 KB stack nhung chi dung khi
     * phat MP3 local. O stream mode (S3 decode) task khong bao gio chay ->
     * de viec tao trong mp3_player_start() de tiet kiem ~8 KB heap cho BT. */
    return ESP_OK;
}

static void player_task(void *arg)
{
    (void)arg;
    uint8_t *in = NULL;
    int16_t *pcm = NULL;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (!s_running) {
            continue;
        }

        /* Cap buffer decode cap 1 lan, tai dung cho moi vong lap file
         * (heap 320 KB cua WROOM rat chat). */
        in = (uint8_t *)heap_caps_malloc(IN_CAP, MALLOC_CAP_8BIT);
        pcm = (int16_t *)heap_caps_malloc(
            MAX_SRC_SAMPLES * 2 * sizeof(int16_t), MALLOC_CAP_8BIT);
        if (in == NULL || pcm == NULL) {
            ESP_LOGE(TAG, "Thieu RAM cho buffer decode MP3");
            heap_caps_free(in);
            heap_caps_free(pcm);
            in = NULL;
            pcm = NULL;
            s_running = false;
            xSemaphoreGive(s_done);
            continue;
        }

        /* Lap file gapless: het file -> fopen lai ngay, decoder init lai
         * nhanh, ring KHONG reset -> A2DP doc tail buffer trong luc decoder
         * nap frame dau (~93 ms ring du de lap khe ho). */
        while (s_running) {
            FILE *f = fopen(s_path, "rb");
            if (f == NULL) {
                ESP_LOGE(TAG, "Khong mo duoc '%s'", s_path);
                s_running = false;
                break;
            }

            ESP_LOGI(TAG, "Bat dau phat: %s", s_path);

            HMP3Decoder dec = MP3InitDecoder();
            if (dec == NULL) {
                ESP_LOGE(TAG, "Khong tao duoc bo giai ma");
                fclose(f);
                s_running = false;
                break;
            }

            decode_stats_t st = {0};
            decode_loop(f, dec, in, pcm, s_out, true, &st);
            ESP_LOGI(TAG, "Het file (%lu frame MP3, %lu loi)",
                     (unsigned long)st.frames, (unsigned long)st.errors);

            MP3FreeDecoder(dec);
            fclose(f);
            /* s_running van true -> het file that -> vong lap mo lai file.
             * s_running false -> user da stop -> thoat. */
        }

        heap_caps_free(in);
        heap_caps_free(pcm);
        in = NULL;
        pcm = NULL;
        s_running = false;
        xSemaphoreGive(s_done);
    }
}

/* ------------------------------ test giai ma ------------------------------ */

static char s_test_path[300];
static mp3_selftest_result_t s_test_result;
static SemaphoreHandle_t s_test_done;

static void selftest_task(void *arg)
{
    (void)arg;

    memset(&s_test_result, 0, sizeof(s_test_result));

    FILE *f = fopen(s_test_path, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Khong mo duoc '%s'", s_test_path);
        goto done;
    }

    HMP3Decoder dec = MP3InitDecoder();
    if (dec == NULL) {
        ESP_LOGE(TAG, "Khong tao duoc bo giai ma");
        fclose(f);
        goto done;
    }

    uint8_t *in = (uint8_t *)heap_caps_malloc(IN_CAP, MALLOC_CAP_8BIT);
    int16_t *pcm = (int16_t *)heap_caps_malloc(
        MAX_SRC_SAMPLES * 2 * sizeof(int16_t), MALLOC_CAP_8BIT);
    if (in == NULL || pcm == NULL) {
        ESP_LOGE(TAG, "Thieu RAM cho buffer decode MP3 (selftest)");
        heap_caps_free(in);
        heap_caps_free(pcm);
        MP3FreeDecoder(dec);
        fclose(f);
        goto done;
    }

    decode_stats_t st = {0};
    decode_loop(f, dec, in, pcm, s_out, false, &st);
    heap_caps_free(in);
    heap_caps_free(pcm);
    MP3FreeDecoder(dec);
    fclose(f);

    s_test_result.frames = st.frames;
    s_test_result.errors = st.errors;
    s_test_result.pcm_samples = st.pcm_samples;
    s_test_result.duration_ms = (uint32_t)((uint64_t)st.pcm_samples * 1000 / OUT_HZ);
    s_test_result.sample_rate = st.sample_rate;
    s_test_result.channels = st.channels;
    s_test_result.bitrate_kbps = st.bitrate_kbps;
    s_test_result.ok = (st.frames > 0);

done:
    xSemaphoreGive(s_test_done);
    vTaskDelete(NULL);
}

esp_err_t mp3_player_selftest(const char *path, mp3_selftest_result_t *out)
{
    if (s_running || path == NULL || out == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_test_done == NULL) {
        s_test_done = xSemaphoreCreateBinary();
        if (s_test_done == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    snprintf(s_test_path, sizeof(s_test_path), "%s", path);
    if (xTaskCreatePinnedToCore(selftest_task, "mp3_selftest", PLAYER_TASK_STACK,
                                NULL, 5, NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    if (xSemaphoreTake(s_test_done, pdMS_TO_TICKS(120000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    *out = s_test_result;
    return out->ok ? ESP_OK : ESP_FAIL;
}

/* ------------------------------ API phat nhac ------------------------------ */

esp_err_t mp3_player_start(const char *path)
{
    if (path == NULL || s_running) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = mp3_player_init();
    if (ret != ESP_OK) {
        return ret;
    }

    /* Task decode chi duoc tao khi can phat local (8 KB stack).
     * Pin sang CPU1: CPU0 da chay WiFi/BT/TCP; decode MP3 la CPU-bound,
     * de chung core se bop IDLE0 (task_wdt) va giam throughput -> underrun. */
    if (s_task == NULL &&
        xTaskCreatePinnedToCore(player_task, "mp3_player", PLAYER_TASK_STACK,
                                NULL, 5, &s_task, 1) != pdPASS) {
        s_task = NULL;
        ESP_LOGE(TAG, "Khong tao duoc task phat nhac");
        return ESP_ERR_NO_MEM;
    }

    snprintf(s_path, sizeof(s_path), "%s", path);

    xStreamBufferReset(s_ring);
    xSemaphoreTake(s_done, 0);          /* xoa tin hieu "xong" cu */

    s_paused = false;
    s_running = true;
    xTaskNotifyGive(s_task);
    return ESP_OK;
}

void mp3_player_stop(void)
{
    s_paused = false;

    if (!s_running) {
        if (s_ring != NULL) {
            xStreamBufferReset(s_ring);
        }
        return;
    }

    s_running = false;

    /* Cho task nha bo dem va ket thuc file hien tai (toi da 1 giay) */
    if (s_done != NULL) {
        xSemaphoreTake(s_done, pdMS_TO_TICKS(1000));
    }

    if (s_ring != NULL) {
        xStreamBufferReset(s_ring);
    }
}

int32_t mp3_player_read(void *buf, int32_t len)
{
    if (buf == NULL || len <= 0) {
        return 0;
    }
    if (s_ring == NULL) {
        return 0;
    }
    return (int32_t)xStreamBufferReceive(s_ring, buf, (size_t)len, 0);
}

bool mp3_player_is_running(void)
{
    return s_running;
}

void mp3_player_pause(void)
{
    if (s_running) {
        s_paused = true;
    }
}

void mp3_player_resume(void)
{
    s_paused = false;
}

bool mp3_player_is_paused(void)
{
    return s_running && s_paused;
}

#endif /* DEBUG_MODE */
