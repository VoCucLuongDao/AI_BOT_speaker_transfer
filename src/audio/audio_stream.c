/*
 * Nhan Opus stream tu ESP32-S3 -> decode -> PCM 44100 Hz / 16-bit / stereo
 * -> ring buffer -> A2DP source data callback doc ra loa Bluetooth.
 *
 * Nguon Opus (S3 doc mic INMP441 -> encode, hoac forward voice AI tu server).
 * Nguon duy nhat la Opus stream tu S3 (MP3 local da bo). */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "audio_stream.h"
#include "bt_link.h"
#include "opus.h"

#define TAG                 "audio_stream"
#define OUT_HZ              44100
#define OUT_CH              2
#define OUT_SAMPLES         1280            /* du cho slice resample lon nhat */
#define PCM_RING_TRY_BYTES   (8 * 1024)    /* ~46 ms PCM stereo 44.1k */
#define PCM_RING_MIN_BYTES   (4 * 1024)
#define OPUS_DECODE_MS       60
#define OPUS_PCM_RESERVE_RATE 24000
/* `uxTaskGetStackHighWaterMark` tra ve so byte CON TRONG (khong phai da dung):
 * log cu `stack HWM=1748 byte` tren stack 10 KB => opus_decode da dung ~8.5 KB.
 * Vi vay KHONG duoc cat stack: ha xuong 5 KB lam log ra `stack HWM=0 byte` roi
 * `RTCWDT_RTC_RESET` (tran stack). Giu 10 KB; heap duoc giai phong bang patch
 * `BTC_MEDIA_AA_BUF_SIZE` 4112 -> 768 (xem scripts/patch_idf_a2dp_buf.py). */
#define OPUS_DECODE_TASK_STACK (10 * 1024)

static StreamBufferHandle_t s_pcm_ring; /* PCM 44.1k stereo sau decode Opus tu S3 */
static size_t s_pcm_ring_bytes;         /* suc chua thuc te cua s_pcm_ring */
static volatile bool s_pcm_mode;        /* dang nhan Opus tu S3 */
static volatile bool s_pcm_input_closed;/* S3 da gui OPUS_END */
static volatile bool s_paused;          /* tam dung, decoder van chay de dong bo */

/* Opus stream tu S3 (OPUS_DATA qua TCP/UDP; decode tren worker rieng). */
static OpusDecoder *s_opus_dec;
static void *s_opus_dec_state;
static size_t s_opus_dec_state_size;
static bool s_opus_dec_owned;
static int16_t *s_opus_pcm;      /* buffer PCM sau decode Opus */
static bool s_opus_pcm_owned;
static int16_t *s_opus_pcm_reserve;
static size_t s_opus_pcm_reserve_size;
static int s_opus_channels;
static int s_opus_rate;          /* sample rate decoder xuat ra */
static int s_opus_frame_samples; /* sample toi da/kenh moi frame decode */
static size_t s_opus_slice;      /* so sample/kenh moi lan resample */
/* Thong ke chan doan: goi da giai ma, goi loi, dinh bien do PCM (0 = im lang). */
static volatile uint32_t s_opus_packets;
static volatile uint32_t s_opus_failures;
static volatile uint32_t s_opus_ring_full;  /* frame bo vi ring PCM/hang doi day */
/* UDP seq/PLC (protocol v3): datagram OPUS_DATA mang seq 16-bit. */
static uint16_t s_udp_next_seq;
static bool s_udp_seq_valid;
static volatile uint32_t s_opus_lost;       /* so frame UDP bi mat (theo seq) */
static volatile uint32_t s_opus_plc;        /* so frame PLC da chen */
static volatile uint32_t s_opus_reorder;    /* so datagram cu/den tre bi bo */
static volatile int s_opus_peak;
static volatile uint32_t s_opus_pcm_bytes;
static volatile uint32_t s_opus_clipped;  /* sample cham +-32767: dau hieu clip */

/* Hang doi Opus packet tho khi A2DP chua kip stream (media ctrl mat vai
 * giay sau connect/reconnect): giai nen ton RAM nhung Opus chi vai tram
 * byte/goi nen buffer nen re hon PCM rat nhieu. Packets duoc drain dan
 * theo toc do A2DP doc ring -> audio khong mat, chi tre vai giay. */
/* Phai >= BT_LINK_PCM_CHUNK_LEN: S3 gui OPUS_DATA toi da 512 byte
 * (1 frame Opus 20-60 ms o 24-48 kHz). Truoc day 384 -> frame >384B bi
 * opus_stream_write tu choi lang le = mat audio. */
#define OPUS_PKT_MAX_LEN    BT_LINK_PCM_CHUNK_LEN
/* S3 mic/pcm streamer gui frame 20 ms (480 sample @24kHz).  Giu 4 goi
 * (~0.08 s) thay vi 8 (~0.16 s): du de vuot jitter ngan, nhung bot ~2 KB
 * heap cho buffer SBC cua A2DP (xem scripts/patch_idf_a2dp_buf.py). */
#define OPUS_PENDING_TRY     4      /* ~0.08 s @ 20 ms/goi */
#define OPUS_PENDING_MIN     2      /* ~0.04 s fallback */

typedef struct {
    uint16_t len;
    uint8_t  data[OPUS_PKT_MAX_LEN];
} opus_pending_t;

static opus_pending_t *s_opus_pending;      /* NULL = khong du RAM, fallback decode ngay */
static uint8_t s_opus_pend_max;             /* suc chua thuc te cua s_opus_pending */
static volatile uint8_t s_opus_pend_head;
static volatile uint8_t s_opus_pend_tail;
static volatile uint8_t s_opus_pend_count;
/* Bao ve hang doi + decoder/ring dung chung: opus_stream_write (task TCP),
 * opus_decode_task va audio_stream_read (A2DP data cb) deu co the drain. */
static SemaphoreHandle_t s_opus_mux;
static TaskHandle_t s_opus_task;

static void opus_drain_pending_locked(int max_packets);

/* Task decode rieng: bt_tcp chi recv->enqueue (vai us) roi thoat, khong con
 * decode+resample inline -> TCP recv khong bi stall -> S3 khong bi backpressure
 * -> goi Opus ve deu 50/s thay vi burst. Decode tap trung o day, uu tien thap
 * hon WiFi/BT (prio 12, core APP) nen khong anh huong beacon/A2DP. */
static void opus_decode_task(void *arg)
{
    (void)arg;
    for (;;) {
        /* Thuc day boi opus_stream_write (notify) hoac timeout 10 ms de
         * drain not phan con lai sau OPUS_END / khi ring vua duoc doc. */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        /* Decode tung goi mot, nha mutex giua cac goi: bt_tcp enqueue chi
         * cho toi da ~1 goi decode (~3-5 ms) thay vi ca batch -> TCP recv
         * khong bi stall. Toi da 8 goi/lan thuc (du >> toc do 50 goi/s). */
        for (int i = 0; i < 8; i++) {
            if (s_opus_mux == NULL ||
                xSemaphoreTake(s_opus_mux, portMAX_DELAY) != pdTRUE) {
                break;
            }
            const bool can_drain = s_pcm_mode && s_opus_dec != NULL &&
                                   s_opus_pending != NULL &&
                                   s_opus_pend_count > 0;
            if (can_drain) {
                opus_drain_pending_locked(1);
            }
            xSemaphoreGive(s_opus_mux);
            if (!can_drain) {
                break;
            }
            taskYIELD();
        }
    }
}

/* Bo dem dung chung, cap static de khong phu thuoc malloc luc dang phat. */
static int16_t s_out[OUT_SAMPLES * OUT_CH];

/* Bo resample tuyen tinh, giu trang thai giua cac frame de khong bi dut */
static int16_t s_last[OUT_CH];
/* float thay double: ESP32 khong co double-precision FPU -> double bi
 * software-emulate, resample 44.1kHz stereo qua double qua cham. */
static float s_t;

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

        /* produced dem stereo frame; out_cap = so frame toi da (1280). */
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

esp_err_t audio_stream_init(void)
{
    if (s_opus_mux == NULL) {
        s_opus_mux = xSemaphoreCreateMutex();
        if (s_opus_mux == NULL) {
            ESP_LOGE(TAG, "Khong tao duoc mutex Opus");
            return ESP_ERR_NO_MEM;
        }
    }
    /* Reserve decoder memory before Bluetooth fragments the internal heap.
     * audio_stream_release_buffers() frees this during local MP3 playback;
     * reinitialization reserves it before recreating the larger buffers. */
    if (s_opus_dec_state == NULL) {
        /* Current S3 sources send mono. Keep the larger stereo path available
         * through opus_decoder_create() only if a stereo stream is requested. */
        const int decoder_state_size = opus_decoder_get_size(1);
        if (decoder_state_size <= 0) {
            ESP_LOGE(TAG, "Kich thuoc Opus decoder khong hop le: %d",
                     decoder_state_size);
            return ESP_FAIL;
        }
        s_opus_dec_state = heap_caps_malloc(
            (size_t)decoder_state_size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_opus_dec_state == NULL) {
            /* Fragmentation at a later reconnect must not disable the whole
             * Opus path. opus_stream_start() can still allocate a decoder
             * dynamically when a contiguous reserved block is unavailable. */
            ESP_LOGW(TAG, "Khong reserve duoc Opus decoder state %d byte; dung dynamic fallback",
                     decoder_state_size);
        } else {
            s_opus_dec_state_size = (size_t)decoder_state_size;
            ESP_LOGI(TAG, "Opus decoder state reserve %u byte (heap %u)",
                     (unsigned)s_opus_dec_state_size,
                     (unsigned)esp_get_free_heap_size());
        }
    }
    /* Reserve the common 24 kHz mono decode scratch before BT fragments heap.
     * Larger/stereo formats retain the existing dynamic-allocation fallback. */
    if (s_opus_pcm_reserve == NULL) {
        s_opus_pcm_reserve_size =
            (size_t)OPUS_PCM_RESERVE_RATE * OPUS_DECODE_MS / 1000 *
            sizeof(int16_t);
        s_opus_pcm_reserve = heap_caps_malloc(
            s_opus_pcm_reserve_size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_opus_pcm_reserve == NULL) {
            s_opus_pcm_reserve_size = 0;
            ESP_LOGW(TAG, "Khong reserve duoc Opus PCM scratch; se cap phat khi stream start");
        } else {
            ESP_LOGI(TAG, "Opus PCM scratch reserve %u byte (heap %u)",
                     (unsigned)s_opus_pcm_reserve_size,
                     (unsigned)esp_get_free_heap_size());
        }
    }
    /* Tao san ring PCM truoc khi Bluetooth chiem heap. */
    if (s_pcm_ring == NULL) {
        for (size_t want = PCM_RING_TRY_BYTES; want >= PCM_RING_MIN_BYTES;
             want /= 2) {
            s_pcm_ring = xStreamBufferCreate(want, OUT_CH * sizeof(int16_t));
            if (s_pcm_ring != NULL) {
                s_pcm_ring_bytes = want;
                ESP_LOGI(TAG, "Ring PCM %u byte (heap %u)",
                         (unsigned)want, (unsigned)esp_get_free_heap_size());
                break;
            }
        }
        if (s_pcm_ring == NULL) {
            ESP_LOGE(TAG, "Khong tao duoc ring PCM cho Opus");
            return ESP_ERR_NO_MEM;
        }
    }
    /* Cap phat hang doi Opus truoc Bluetooth: heap luc nay con nguyen ven
     * (~160 KB, truoc khi WiFi/BT phan manh). Neu cap phat luc stream start
     * thi khoanh 12 KB cat giua heap dang von -> cac block 768 B cua BT
     * media (SBC) khong con cho contiguous -> malloc failed -> A2DP stall.
     * Giu suot Opus mode; release_buffers() giai phong khi test MP3. */
    if (s_opus_pending == NULL) {
        for (int want = OPUS_PENDING_TRY; want >= OPUS_PENDING_MIN; want -= 2) {
            s_opus_pending = heap_caps_malloc(
                (size_t)want * sizeof(opus_pending_t), MALLOC_CAP_8BIT);
            if (s_opus_pending != NULL) {
                s_opus_pend_max = (uint8_t)want;
                ESP_LOGI(TAG, "Opus pending queue %d goi (~%u byte), heap %u",
                         want, (unsigned)(want * sizeof(opus_pending_t)),
                         (unsigned)esp_get_free_heap_size());
                break;
            }
        }
        if (s_opus_pending == NULL) {
            ESP_LOGW(TAG, "Khong cap phat duoc Opus pending queue, decode truc tiep");
        }
    }
    s_opus_pend_head = s_opus_pend_tail = s_opus_pend_count = 0;
    /* Keep margin for opus_decode's measured stack use; pin to APP core so
     * decoding does not compete with WiFi/BT on PRO core. */
    if (s_opus_task == NULL) {
        if (xTaskCreatePinnedToCore(opus_decode_task, "opus_dec",
                                    OPUS_DECODE_TASK_STACK, NULL, 12,
                                    &s_opus_task, 1) != pdPASS) {
            ESP_LOGE(TAG, "Khong tao duoc opus_dec task");
            return ESP_ERR_NO_MEM;
        }
    }
    return ESP_OK;
}

void audio_stream_stop(void)
{
    /* Diem dung chung: luon tat Opus mode tu S3. */
    opus_stream_stop();
}

esp_err_t audio_stream_release_buffers(void)
{
    opus_stream_stop();
    if (s_opus_mux == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_opus_mux, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    /* Local MP3 playback does not use this worker. Delete it while holding
     * the decoder mutex so its task stack is available to BT's SBC TX. */
    if (s_opus_task != NULL) {
        vTaskDelete(s_opus_task);
        s_opus_task = NULL;
    }

    if (s_pcm_ring != NULL) {
        vStreamBufferDelete(s_pcm_ring);
        s_pcm_ring = NULL;
        s_pcm_ring_bytes = 0;
    }
    heap_caps_free(s_opus_pending);
    s_opus_pending = NULL;
    s_opus_pend_max = 0;
    s_opus_pend_head = s_opus_pend_tail = s_opus_pend_count = 0;
    heap_caps_free(s_opus_dec_state);
    s_opus_dec_state = NULL;
    s_opus_dec_state_size = 0;
    heap_caps_free(s_opus_pcm_reserve);
    s_opus_pcm_reserve = NULL;
    s_opus_pcm_reserve_size = 0;
    xSemaphoreGive(s_opus_mux);
    return ESP_OK;
}

int32_t audio_stream_read(void *buf, int32_t len)
{
    if (buf == NULL || len <= 0) {
        return 0;
    }
    /* Khong co Opus stream -> im lang (MP3 local da bo). */
    if (!s_pcm_mode) {
        return 0;
    }
    /* KHONG decode Opus trong ham nay: audio_stream_read chay trong A2DP
     * callback. bt_tcp chi enqueue; opus_decode chay tren worker rieng voi
     * stack 12 KB. Callback nay chi doc ring PCM. */
    StreamBufferHandle_t ring = s_pcm_ring;
    if (ring == NULL) {
        return 0;
    }
    /* OPUS_END da nhan va ring + hang doi da can -> thoat che do stream
     * tu S3. */
    if (s_pcm_mode && s_pcm_input_closed && s_opus_pend_count == 0 &&
        xStreamBufferBytesAvailable(ring) == 0) {
        s_pcm_mode = false;
        s_pcm_input_closed = false;
        /* Giu s_opus_pending da cap phat tu init: free+alloc lai moi stream
         * gay fragment heap -> BT media malloc 768 fail. */
        s_opus_pend_head = s_opus_pend_tail = s_opus_pend_count = 0;
        ESP_LOGI(TAG, "Opus stream tu S3 ket thuc");
        return 0;
    }
    return (int32_t)xStreamBufferReceive(ring, buf, (size_t)len, 0);
}

bool audio_stream_is_running(void)
{
    return s_pcm_mode;
}

void audio_stream_pause(void)
{
    if (s_pcm_mode) {
        s_paused = true;
    }
}

void audio_stream_resume(void)
{
    s_paused = false;
}

bool audio_stream_is_paused(void)
{
    return s_pcm_mode && s_paused;
}

/* ------------------------------ Ring PCM cho stream tu S3 ------------------------------
 * Ring lon de hut jitter: S3 chi gui Opus theo nhip thoi gian thuc, A2DP doc
 * nho hon -> can dem du. */

static StreamBufferHandle_t pcm_ring(void)
{
    if (s_pcm_ring != NULL) {
        return s_pcm_ring;
    }
    /* Thu cap lon truoc, giam dan neu heap khong du (A2DP dang chiem nhieu). */
    for (size_t want = PCM_RING_TRY_BYTES; want >= PCM_RING_MIN_BYTES; want /= 2) {
        s_pcm_ring = xStreamBufferCreate(want, OUT_CH * sizeof(int16_t));
        if (s_pcm_ring != NULL) {
            s_pcm_ring_bytes = want;
            ESP_LOGI(TAG, "Ring PCM %u byte (heap %u)",
                     (unsigned)want, (unsigned)esp_get_free_heap_size());
            return s_pcm_ring;
        }
    }
    return NULL;
}

/* ------------------------------ Opus stream tu S3 ------------------------------
 * S3 encode mic/music -> Opus, hoac forward voice Opus tu server.
 * WROOM decode Opus -> PCM -> resample_frame -> s_pcm_ring (A2DP doc qua
 * audio_stream_read). OPUS_DATA di UDP khi co IP S3 (real-time, khong
 * retransmit): mat datagram = mat 1 frame, decoder tu decode tiep frame
 * sau (khong co seq de phat hien gap). Fallback TCP bao toan du lieu khi
 * chua biet IP WROOM hoac UDP send loi. */

/* Cac Fs ma libopus decoder ho tro. */
static int opus_valid_rate(int rate)
{
    switch (rate) {
    case 8000: case 12000: case 16000: case 24000: case 48000:
        return rate;
    default:
        return 48000;
    }
}

/* Opus decode: voice server/mic = frame 20-60 ms -> cap 60 ms.
 * Frame lon hon (120 ms) se bi opus_decode tu choi, hiem gap trong thuc te. */
/* Slice nho de resample_frame khong tran OUT_SAMPLES ke ca khi upsample
 * manh (8 kHz -> 44.1 kHz ~ x5.5). */
#define OPUS_RESAMPLE_SLICE    192

esp_err_t opus_stream_start(int channels, int sample_rate)
{
    if (channels < 1) {
        channels = 1;
    }
    if (channels > 2) {
        channels = 2;
    }
    const int rate = opus_valid_rate(sample_rate);

    /* Dung stream cu truoc (neu con). */
    opus_stream_stop();

    /* Prefer the state reserved before Bluetooth startup. */
    int err = OPUS_OK;
    const int decoder_state_size = opus_decoder_get_size(channels);
    ESP_LOGI(TAG, "opus_decoder_get_size(%d ch) = %u byte, reserved %u, heap %u, block %u",
             channels, (unsigned)decoder_state_size,
             (unsigned)s_opus_dec_state_size,
             (unsigned)esp_get_free_heap_size(),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT |
                                                         MALLOC_CAP_INTERNAL));
    OpusDecoder *dec = NULL;
    bool dec_owned = false;
    const bool use_reserved_state =
        s_opus_dec_state != NULL &&
        s_opus_dec_state_size >= (size_t)decoder_state_size;
    if (use_reserved_state) {
        dec = (OpusDecoder *)s_opus_dec_state;
        err = opus_decoder_init(dec, rate, channels);
    } else {
        dec = opus_decoder_create(rate, channels, &err);
        dec_owned = dec != NULL;
    }
    if (dec == NULL || err != OPUS_OK) {
        ESP_LOGE(TAG, "opus decoder %s(%d Hz, %d ch) failed: %d (heap %u, block %u)",
                 use_reserved_state ? "init" : "create", rate, channels, err,
                 (unsigned)esp_get_free_heap_size(),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT |
                                                             MALLOC_CAP_INTERNAL));
        return ESP_FAIL;
    }
    const int frame_samples = rate * OPUS_DECODE_MS / 1000;  /* sample/kenh */
    const size_t pcm_bytes =
        (size_t)frame_samples * channels * sizeof(int16_t);
    int16_t *pcm_buf = NULL;
    bool pcm_owned = false;
    if (s_opus_pcm_reserve != NULL &&
        pcm_bytes <= s_opus_pcm_reserve_size) {
        pcm_buf = s_opus_pcm_reserve;
    } else {
        pcm_buf = heap_caps_malloc(pcm_bytes, MALLOC_CAP_8BIT);
        pcm_owned = pcm_buf != NULL;
    }
    if (pcm_buf == NULL) {
        ESP_LOGE(TAG, "Thieu RAM cho Opus decode buffer %u byte",
                 (unsigned)pcm_bytes);
        if (dec_owned) {
            opus_decoder_destroy(dec);
        }
        return ESP_ERR_NO_MEM;
    }

    StreamBufferHandle_t ring = pcm_ring();
    if (ring == NULL) {
        ESP_LOGE(TAG, "Khong tao duoc ring PCM cho Opus");
        if (dec_owned) {
            opus_decoder_destroy(dec);
        }
        if (pcm_owned) {
            heap_caps_free(pcm_buf);
        }
        return ESP_ERR_NO_MEM;
    }

    /* Gan state duoi mutex: stop/start tu task khac co the xen vao giua
     * (stop giai phong decoder ngay sau khi ta gan -> stream chet). */
    if (s_opus_mux != NULL) {
        xSemaphoreTake(s_opus_mux, portMAX_DELAY);
    }
    /* Neu da co decoder cu (stream truoc chua stop) thi giai phong. */
    if (s_opus_dec != NULL) {
        if (s_opus_dec_owned) {
            opus_decoder_destroy(s_opus_dec);
        }
    }
    if (s_opus_pcm_owned) {
        heap_caps_free(s_opus_pcm);
    }
    s_opus_dec = dec;
    s_opus_dec_owned = dec_owned;
    s_opus_pcm = pcm_buf;
    s_opus_pcm_owned = pcm_owned;
    s_opus_channels = channels;
    s_opus_rate = rate;
    s_opus_frame_samples = frame_samples;
    /* Slice sao cho output resample luon < OUT_SAMPLES: out ~ slice*44100/rate. */
    s_opus_slice = OPUS_RESAMPLE_SLICE;
    if (rate < 16000) {
        s_opus_slice = 128;   /* 8 kHz upsample x5.5: 128 -> ~782 stereo sample */
    }

    /* Hang doi da cap phat tu audio_stream_init; chi reset con tro. */
    s_opus_pend_head = s_opus_pend_tail = s_opus_pend_count = 0;
    s_pcm_input_closed = false;
    s_paused = false;
    s_opus_packets = 0;
    s_opus_failures = 0;
    s_opus_ring_full = 0;
    s_opus_lost = 0;
    s_opus_plc = 0;
    s_opus_reorder = 0;
    s_udp_seq_valid = false;
    s_udp_next_seq = 0;
    s_opus_peak = 0;
    s_opus_pcm_bytes = 0;
    s_opus_clipped = 0;
    s_pcm_mode = true;
    if (s_opus_mux != NULL) {
        xSemaphoreGive(s_opus_mux);
    }
    xStreamBufferReset(ring);
    s_t = 0;
    memset(s_last, 0, sizeof(s_last));
    ESP_LOGI(TAG, "Bat dau nhan Opus tu S3 (%d Hz, %d kenh, heap %u)",
             rate, channels, (unsigned)esp_get_free_heap_size());
    return ESP_OK;
}

/* Giai ma 1 goi Opus -> resample -> day vao ring PCM.
 * length == 0 = frame PLC: opus_decode(NULL, 0) sinh frame noi suy tu
 * trang thai decoder truoc do (cheo qua 1..5 goi UDP bi mat).
 * Tra ve: 0 = OK, 1 = goi loi (bo qua), 2 = ring day (dung drain). */
static int opus_decode_packet(const uint8_t *data, size_t length)
{
    const bool plc = (length == 0);
    StreamBufferHandle_t ring = s_pcm_ring;
    int decoded = opus_decode(s_opus_dec, plc ? NULL : data, (opus_int32)length,
                              s_opus_pcm, s_opus_frame_samples, 0);
    {
        /* Do stack HWM sau decode: biet chinh xac opus_decode can bao nhieu
         * de chinh stack bt_tcp (task goi ham nay). */
        static bool s_hwm_logged;
        if (!s_hwm_logged) {
            s_hwm_logged = true;
            ESP_LOGI(TAG, "opus_decode dau tien: stack HWM=%u byte",
                     (unsigned)(uxTaskGetStackHighWaterMark(NULL) *
                                sizeof(StackType_t)));
        }
    }
    if (decoded <= 0) {
        if (!plc) {
            ++s_opus_failures;
            ESP_LOGW(TAG, "opus_decode loi %d (%u byte)", decoded,
                     (unsigned)length);
        }
        return 1;
    }
    if (plc) {
        ++s_opus_plc;
    } else {
        ++s_opus_packets;
    }
    {
        /* Dinh bien do PCM sau decode: 0 => stream toan im lang (loi encoder
         * phia S3 hoac sai thu tu byte), >0 => co am thanh that. */
        const int total = decoded * s_opus_channels;
        int peak = 0;
        for (int i = 0; i < total; ++i) {
            int v = s_opus_pcm[i];
            if (v < 0) {
                v = -v;
            }
            if (v > peak) {
                peak = v;
            }
            if (v >= 32767) {
                ++s_opus_clipped;
            }
        }
        if (peak > s_opus_peak) {
            s_opus_peak = peak;
        }
    }
    if (s_paused) {
        /* Pause: van decode de giu decoder dong bo nhung bo PCM, A2DP
         * doc ring rong -> phat im lang. */
        return 0;
    }

    /* Resample tung slice nho -> PCM stereo 44.1 kHz -> ring A2DP. */
    int offset = 0;
    while (offset < decoded) {
        const int slice = (decoded - offset > (int)s_opus_slice)
                              ? (int)s_opus_slice : (decoded - offset);
        const size_t produced = resample_frame(
            s_opus_pcm + (size_t)offset * s_opus_channels, slice,
            s_opus_channels, s_opus_rate, s_out, OUT_SAMPLES);
        offset += slice;
        const size_t bytes = produced * OUT_CH * sizeof(int16_t);
        if (bytes == 0) {
            continue;
        }
        const uint8_t *out = (const uint8_t *)s_out;
        size_t sent = 0;
        while (sent < bytes) {
            /* Timeout ngan: drain bi goi tu nhieu ngu canh (TCP task, A2DP
             * data cb), khong duoc block lau. Het cho -> dung, phan PCM con
             * lai cua goi nay bi bo (glitch nho, tu recover goi sau). */
            size_t n = xStreamBufferSend(ring, out + sent, bytes - sent,
                                         pdMS_TO_TICKS(10));
            if (n == 0) {
                ++s_opus_ring_full;
                return 2;
            }
            sent += n;
            s_opus_pcm_bytes += (uint32_t)n;
        }
    }
    return 0;
}

/* Decode toi da `max_packets` goi pending -> ring. Dung som khi ring
 * khong con cho (A2DP chua stream / dang busy): tranh decode ton CPU
 * va block task goi trong khi ket qua cung bi day.
 * GOI KHI DANG GIU s_opus_mux. */
static void opus_drain_pending_locked(int max_packets)
{
    StreamBufferHandle_t ring = s_pcm_ring;
    if (s_opus_pending == NULL || ring == NULL || s_opus_dec == NULL) {
        return;
    }
    while (s_opus_pend_count > 0 && max_packets-- > 0) {
        /* Uoc luong: 1 frame Opus 20ms -> ~3.5 KB PCM stereo. Duoi muc nay
         * gan nhu chac chan day -> dung, cho A2DP doc them (tran nho hon
         * se decode frame khong vua -> mat phan cuoi frame = glitch). */
        if (xStreamBufferSpacesAvailable(ring) < 3584) {
            break;
        }
        opus_pending_t *p = &s_opus_pending[s_opus_pend_head];
        const uint16_t len = p->len;
        /* Copy ra buffer cuc bo truoc khi pop: drain co the bi cat giua
         * chung boi stop tu task khac. */
        uint8_t tmp[OPUS_PKT_MAX_LEN];
        memcpy(tmp, p->data, len);
        s_opus_pend_head = (uint8_t)((s_opus_pend_head + 1) % s_opus_pend_max);
        --s_opus_pend_count;
        if (opus_decode_packet(tmp, len) == 2) {
            break;
        }
    }
}

/* Dua 1 frame (hoac marker PLC khi length == 0) vao hang doi decode, giu
 * dung thu tu. GOI KHI DANG GIU s_opus_mux. */
static bool opus_enqueue_locked(const void *data, size_t length)
{
    if (s_opus_pending != NULL) {
        /* Queue day (A2DP down qua lau) -> drop frame moi nhat. */
        if (s_opus_pend_count >= s_opus_pend_max) {
            ++s_opus_ring_full;
            return false;
        }
        opus_pending_t *p = &s_opus_pending[s_opus_pend_tail];
        if (length > 0) {
            memcpy(p->data, data, length);
        }
        p->len = (uint16_t)length;
        s_opus_pend_tail = (uint8_t)((s_opus_pend_tail + 1) % s_opus_pend_max);
        ++s_opus_pend_count;
        return true;
    }
    /* Khong du RAM cho hang doi: decode ngay. */
    return opus_decode_packet((const uint8_t *)data, length) != 1;
}

/* GOI KHI DANG GIU s_opus_mux: danh thuc task decode (hoac drain truc tiep
 * neu task chua tao duoc). */
static void opus_kick_locked(void)
{
    if (s_opus_pending == NULL) {
        return;
    }
    if (s_opus_task != NULL) {
        xTaskNotifyGive(s_opus_task);
    } else {
        opus_drain_pending_locked(s_opus_pend_max);
    }
}

bool opus_stream_write(const void *data, size_t length)
{
    if (!s_pcm_mode || s_opus_dec == NULL || data == NULL || length == 0 ||
        length > OPUS_PKT_MAX_LEN) {
        return false;
    }
    StreamBufferHandle_t ring = s_pcm_ring;
    if (ring == NULL) {
        return false;
    }

    if (s_opus_mux != NULL) {
        xSemaphoreTake(s_opus_mux, portMAX_DELAY);
    }
    /* Check lai duoi mutex: stop tu task khac co the vua giai phong decoder
     * sau khi check o tren -> tranh decode bang con tro da free. */
    bool ok = (s_pcm_mode && s_opus_dec != NULL);
    if (ok) {
        /* Frame qua TCP (fallback): khong co seq. Neu sau do chuyen lai UDP,
         * seq ben gui da nhay -> coi datagram ke tiep la baseline moi thay
         * vi chen PLC cho ca khoang trang. */
        s_udp_seq_valid = false;
        ok = opus_enqueue_locked(data, length);
        /* Decode chay o opus_decode_task rieng: bt_tcp chi enqueue roi thoat
         * ngay -> TCP recv khong bi stall boi decode+resample. */
        opus_kick_locked();
    }
    if (s_opus_mux != NULL) {
        xSemaphoreGive(s_opus_mux);
    }
    return ok;
}

/* UDP OPUS_DATA co seq: phat hien mat goi va chen PLC cho toi da
 * BT_LINK_UDP_MAX_PLC frame. Goi tu bt_tcp (da tach 2 byte seq). */
bool opus_stream_write_udp(uint16_t seq, const void *data, size_t length)
{
    if (!s_pcm_mode || s_opus_dec == NULL || data == NULL || length == 0 ||
        length > OPUS_PKT_MAX_LEN) {
        return false;
    }
    StreamBufferHandle_t ring = s_pcm_ring;
    if (ring == NULL) {
        return false;
    }

    if (s_opus_mux != NULL) {
        xSemaphoreTake(s_opus_mux, portMAX_DELAY);
    }
    bool ok = (s_pcm_mode && s_opus_dec != NULL);
    if (ok) {
        if (!s_udp_seq_valid) {
            /* Datagram dau tien cua phien: khong biet truoc do mat bao nhieu
             * -> lay seq nay lam baseline, khong chen PLC. */
            s_udp_seq_valid = true;
            s_udp_next_seq = seq;
        }
        const int16_t gap = (int16_t)(uint16_t)(seq - s_udp_next_seq);
        if (gap > 0) {
            s_opus_lost += (uint32_t)gap;
            if (gap <= BT_LINK_UDP_MAX_PLC) {
                /* 1..5 frame thieu: noi suy de tai khong bi "ho" ngan. */
                for (int i = 0; i < gap && ok; ++i) {
                    ok = opus_enqueue_locked(NULL, 0);
                }
            } else {
                ESP_LOGW(TAG, "UDP mat %d frame (> %d) - resync, khong PLC",
                         (int)gap, BT_LINK_UDP_MAX_PLC);
            }
        } else if (gap < 0) {
            /* Datagram cu den tre (reorder): ring da co frame moi hon, phat
             * them se lui audio -> bo. */
            ++s_opus_reorder;
            ok = true;
        }
        s_udp_next_seq = (uint16_t)(seq + 1);
        if (gap >= 0) {
            ok = opus_enqueue_locked(data, length) && ok;
        }
        opus_kick_locked();
    }
    if (s_opus_mux != NULL) {
        xSemaphoreGive(s_opus_mux);
    }
    return ok;
}

void opus_stream_end(void)
{
    /* Giu decoder + ring: phan PCM con lai van duoc A2DP phat het
     * (audio_stream_read tu tat s_pcm_mode khi ring can). Drain not cac
     * goi Opus con nam trong hang doi. */
    s_pcm_input_closed = true;
    if (s_opus_mux != NULL &&
        xSemaphoreTake(s_opus_mux, portMAX_DELAY) == pdTRUE) {
        opus_drain_pending_locked(s_opus_pend_max);
        xSemaphoreGive(s_opus_mux);
    }
    if (s_opus_task != NULL) {
        xTaskNotifyGive(s_opus_task);   /* drain not phan con lai */
    }
    ESP_LOGI(TAG, "S3 bao het Opus stream");
}

void opus_stream_stop(void)
{
    s_pcm_input_closed = true;
    /* Destroy decoder/PCM PHAI nam trong mutex: opus_stream_write/end tren
     * bt_tcp co the dang decode bang s_opus_dec/s_opus_pcm khi stop duoc goi
     * tu task khac (bt_link khi lenh 'stop', main khi mat BT) -> use-after-
     * free / wild pointer neu giai phong ngoai critical section. */
    if (s_opus_mux != NULL &&
        xSemaphoreTake(s_opus_mux, portMAX_DELAY) == pdTRUE) {
        s_pcm_mode = false;
        if (s_opus_dec != NULL) {
            if (s_opus_dec_owned) {
                opus_decoder_destroy(s_opus_dec);
            }
            s_opus_dec = NULL;
        }
        s_opus_dec_owned = false;
        if (s_opus_pcm_owned) {
            heap_caps_free(s_opus_pcm);
        }
        s_opus_pcm = NULL;
        s_opus_pcm_owned = false;
        /* Giu pending queue cap phat tu init (xem audio_stream_init). */
        s_opus_pend_head = s_opus_pend_tail = s_opus_pend_count = 0;
        xSemaphoreGive(s_opus_mux);
    } else {
        s_pcm_mode = false;
    }
    if (s_opus_task != NULL) {
        xTaskNotifyGive(s_opus_task);   /* cho no thay s_pcm_mode=false */
    }
    if (s_pcm_ring != NULL) {
        xStreamBufferReset(s_pcm_ring);
    }
}

bool opus_stream_is_active(void)
{
    return s_pcm_mode && s_opus_dec != NULL;
}

void opus_stream_get_stats(opus_stream_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    const size_t ring_total = s_pcm_ring != NULL ? s_pcm_ring_bytes : 0;
    const size_t ring_used = s_pcm_ring != NULL
                                 ? xStreamBufferBytesAvailable(s_pcm_ring) : 0;
    out->packets = s_opus_packets;
    out->failures = s_opus_failures;
    out->ring_full = s_opus_ring_full;
    out->lost = s_opus_lost;
    out->plc = s_opus_plc;
    out->reorder = s_opus_reorder;
    out->peak = s_opus_peak;
    out->clipped = s_opus_clipped;
    out->pcm_bytes = s_opus_pcm_bytes;
    out->ring_used = ring_used;
    out->ring_total = ring_total;
    out->rate = s_opus_rate;
    out->channels = s_opus_channels;
    out->paused = s_paused;
    out->input_closed = s_pcm_input_closed;
    out->pending = s_opus_pend_count;
    out->pending_max = s_opus_pend_max;
}
