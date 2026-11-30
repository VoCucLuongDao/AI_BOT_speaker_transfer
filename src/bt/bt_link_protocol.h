/* AUTO-GENERATED - DO NOT EDIT.
 * Source: AI_BOT/shared/bt_link_protocol.h
 * Regenerate from D:\git\AI_BOT with:
 *     python scripts/sync_protocol.py
 */
/*
 * ==================================================================
 *  bt_link_protocol.h -- CANONICAL wire protocol for the AI_BOT link
 *  between ESP32-S3 (D:\git\AI_BOT) and ESP32-WROOM
 *  (D:\git\AI_BOT_speaker_transfer).
 *
 *  THIS IS THE ONLY FILE TO EDIT. The copies under
 *      AI_BOT/src/link/bt_link_protocol.h
 *      AI_BOT_speaker_transfer/src/bt/bt_link_protocol.h
 *  are generated. After editing run (from D:\git\AI_BOT):
 *
 *      python scripts/sync_protocol.py
 *      python scripts/sync_protocol.py --check   # verify only
 *
 *  Both firmwares MUST be built from the same protocol version: the
 *  receiver rejects frames whose version byte differs (fail loudly
 *  instead of silently mis-parsing). Flash S3 and WROOM together after
 *  any change here.
 *
 *  Deliberately dependency-free C: no ESP-IDF, no lwIP, no stdbool so
 *  it can be included from both C (WROOM) and C++ (S3) sources.
 * ==================================================================
 */
#ifndef BT_LINK_PROTOCOL_H
#define BT_LINK_PROTOCOL_H

#include <stdint.h>

/* ------------------------------- Link identity ------------------------------- */
#define BT_LINK_MAGIC          0xB7
/* Bump whenever the wire layout or the STATUS/UDP payload changes.
 * v3: STATUS payload carries a status code byte; UDP OPUS_DATA carries a
 *     16-bit sequence number. */
#define BT_LINK_VERSION        3

#define BT_LINK_TEXT_LEN       192   /* max NUL-terminated text payload */
#define BT_LINK_PCM_CHUNK_LEN  512   /* max Opus frame (TCP + UDP payload) */

#define BT_LINK_TCP_PORT       3333  /* S3 = TCP server, WROOM = client */
#define BT_LINK_UDP_PORT       3334  /* WROOM binds; S3 sends OPUS_DATA */

/* SoftAP created by the S3 and joined by the WROOM. */
#define BT_LINK_AP_SSID        "AI_BOT"
#define BT_LINK_AP_PASSWORD    "123456789"
#define BT_LINK_AP_IP          "192.168.4.1"  /* S3 address on the SoftAP */
#define BT_LINK_AP_CHANNEL     1
#define BT_LINK_AP_MAX_CLIENTS 4              /* WROOM + phones opening the web UI */

/* ------------------------------- Message types ------------------------------- */
typedef enum {
    BT_LINK_MSG_COMMAND = 1,
    BT_LINK_MSG_STATUS = 2,
    /* 3..9 were raw PCM / MP3 passthrough - removed, numbers reserved. */
    BT_LINK_MSG_PCM_STOP = 6,     /* emergency stop of every stream mode */
    /* Opus stream S3 -> WROOM (voice AI forwarded packet, mic, music/radio).
     * OPUS_START payload: [0]=channels, [1..2]=sample_rate (LE, 24 kHz).
     * OPUS_DATA: UDP datagram [seq u16 LE][opus frame] when the S3 knows the
     *            WROOM IP; framed TCP (no seq) otherwise.
     * OPUS_END:   no payload; WROOM plays out ring/queue then keeps A2DP in
     *             STREAMING for 10 s before suspending. */
    BT_LINK_MSG_OPUS_START = 10,
    BT_LINK_MSG_OPUS_DATA = 11,
    BT_LINK_MSG_OPUS_END = 12,
} bt_link_msg_type_t;

/* ------------------------------- Status codes -------------------------------
 * BT_LINK_MSG_STATUS payload layout (version 3):
 *
 *     [0]      = code (bt_link_status_code_t)
 *     [1..]    = NUL-terminated human-readable text (may be empty)
 *     length   = 1 + strlen(text) + 1
 *
 * Decisions are made on `code`; `text` is only for logs / the web console,
 * so wording and language can change without breaking the peer.
 * --------------------------------------------------------------------------- */
typedef enum {
    /* Free-form informational text: no side effects. */
    BT_LINK_STATUS_INFO = 0,
    /* WROOM opened the TCP link (broadcast, seq 0). */
    BT_LINK_STATUS_LINK_CONNECTED = 1,
    /* WROOM accepted a command and is still working on it (early ACK,
     * echoes the command seq). Never treat as the final reply. */
    BT_LINK_STATUS_LINK_BUSY = 2,
    /* WROOM finished the command (echoes the command seq). */
    BT_LINK_STATUS_LINK_IDLE = 3,
    /* Periodic Opus/A2DP statistics line (broadcast). */
    BT_LINK_STATUS_OPUS_STATS = 4,
    /* A2DP is actually streaming: S3 may start pumping OPUS_DATA. */
    BT_LINK_STATUS_OPUS_A2DP_READY = 5,
    /* Opus decoder / ring allocation failed (broadcast). */
    BT_LINK_STATUS_OPUS_START_FAILED = 6,
    /* Bluetooth A2DP sink connected / disconnected (broadcast). */
    BT_LINK_STATUS_A2DP_CONNECTED = 7,
    BT_LINK_STATUS_A2DP_DISCONNECTED = 8,
    /* A2DP entered STREAMING state (broadcast). */
    BT_LINK_STATUS_A2DP_STREAMING = 9,
    /* User paused / resumed playback on the WROOM (broadcast). */
    BT_LINK_STATUS_STREAM_PAUSE = 10,
    BT_LINK_STATUS_STREAM_RESUME = 11,
    /* Final reply to a command (echoes the command seq). */
    BT_LINK_STATUS_COMMAND_DONE = 12,
} bt_link_status_code_t;

/* ------------------------------- Packet layout ------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t magic;      /* BT_LINK_MAGIC */
    uint8_t version;    /* BT_LINK_VERSION */
    uint8_t type;       /* bt_link_msg_type_t */
    uint8_t seq;        /* 0 = broadcast, non-zero = command/reply id */
    uint16_t length;    /* payload bytes used (little endian on the wire) */
    union {
        char text[BT_LINK_TEXT_LEN];
        uint8_t pcm[BT_LINK_PCM_CHUNK_LEN];
    } data;
} bt_link_packet_t;

/* ------------------------------- UDP framing ------------------------------- */
/* OPUS_DATA datagram: [seq u16 LE][Opus frame ...]. The 16-bit sequence wraps;
 * the receiver inserts Opus PLC (packet loss concealment) for gaps of 1..5
 * frames and simply resynchronises on larger gaps. */
#define BT_LINK_UDP_SEQ_LEN   2
#define BT_LINK_UDP_MAX_LEN   (BT_LINK_UDP_SEQ_LEN + BT_LINK_PCM_CHUNK_LEN)
#define BT_LINK_UDP_MAX_PLC   5

#if defined(__cplusplus)
static_assert(sizeof(bt_link_packet_t) == 6 + BT_LINK_PCM_CHUNK_LEN,
              "S3/WROOM TCP packet layout must remain synchronized");
#else
_Static_assert(sizeof(bt_link_packet_t) == 6 + BT_LINK_PCM_CHUNK_LEN,
               "S3/WROOM TCP packet layout must remain synchronized");
#endif

#endif /* BT_LINK_PROTOCOL_H */
