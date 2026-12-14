/*
 * Haylou S40 Clean-Slate Open Firmware — GATT Frame Codec & Command Router
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_PROTO_GATT_ROUTER_H
#define S40_PROTO_GATT_ROUTER_H

#include "s40/proto/gatt_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t        seq;
    uint8_t        opcode;
    uint16_t       payload_len;
    const uint8_t *payload;
} s40_gatt_parsed_frame_t;

/* CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000) */
uint16_t s40_crc16_ccitt(const uint8_t *data, size_t len);

/* Build & validate "S4" v1 binary packets */
int s40_gatt_build_frame(uint8_t seq, uint8_t opcode, const uint8_t *payload,
                         uint16_t payload_len, uint8_t *out_frame, uint16_t out_cap);
s40_gatt_status_t s40_gatt_parse_frame(const uint8_t *rx, uint16_t rx_len,
                                       s40_gatt_parsed_frame_t *out_parsed);

/* Command (...0002), Telemetry (...0003), and Fast OTA (...0004) Router */
void s40_gatt_router_reset(void);
int s40_gatt_handle_packet(const uint8_t *rx, uint16_t rx_len,
                           uint8_t *tx_out, uint16_t *tx_inout_len);
int s40_gatt_handle_ota_stream(const uint8_t *chunk, uint16_t len);
void s40_gatt_notify_event(uint8_t event_id, const uint8_t *payload, uint16_t len);

/* Telemetry & OTA window inspection */
void s40_gatt_ota_prepare_poll(void);
void s40_gatt_ota_session_start(uint32_t total_size);
void s40_gatt_ota_session_close(void);
void s40_gatt_get_ota_progress(uint32_t *out_rx_offset, uint32_t *out_total_size,
                               bool *out_active);
bool s40_gatt_ota_is_busy(void);
uint16_t s40_gatt_get_last_notification(uint8_t *out_buf, uint16_t max_len,
                                        uint32_t *out_count);

/* Live Audio FX (Psychoacoustics C1-C3 & Convolver C4) platform bridge */
typedef struct {
    uint8_t  flags;                 /* S40_PSYCHO_FLAG_* */
    uint8_t  loud_ref_spl;          /* 60..95 dB SPL */
    uint8_t  loud_strength_pct;     /* 0..100 */
    uint8_t  bs2b_preset;           /* 0..4 */
    uint16_t crossfeed_fcut_hz;     /* 300..2000 Hz */
    uint8_t  crossfeed_feed_db_x10; /* 10..150 (1.0..15.0 dB) */
    uint8_t  ms_width_pct;          /* 0..200 (100 = 1.0x) */
    uint8_t  tube_drive_pct;        /* 0..100 */
    uint8_t  tube_warmth_pct;       /* 0..100 */
    uint8_t  tube_blend_pct;        /* 0..100 */
    uint8_t  pbass_cutoff_hz;       /* 40..160 Hz */
    uint8_t  pbass_blend_pct;       /* 0..100 */
    uint8_t  pbass_drive_x10;       /* 5..20 (0.5..2.0x) */
    uint8_t  loud_vol_override_pct; /* 0..100 or 0xFF=follow live A2DP volume */
} s40_psycho_wire_cfg_t;

typedef struct {
    uint8_t  enabled;
    uint8_t  channels;              /* 0, 1 or 2 */
    uint8_t  wet_pct;               /* 0..100 */
    int8_t   gain_db_x10;           /* -120..+120 (-12.0..+12.0 dB) */
    uint16_t loaded_taps;           /* 0..1024 */
    uint16_t max_taps;              /* 1024 */
    uint32_t sample_rate_hz;        /* 48000 */
} s40_convolver_status_t;

typedef struct {
    int  (*apply_psycho)(const s40_psycho_wire_cfg_t *cfg);
    int  (*conv_set_params)(bool enabled, uint8_t wet_pct, int8_t gain_db_x10);
    int  (*conv_load_ir)(const float *ir_l, const float *ir_r,
                         uint16_t taps, uint8_t src_channels, uint32_t sr_hz);
    void (*conv_clear)(void);
    void (*conv_get_status)(s40_convolver_status_t *out);
    /* Optional zero-heap scratch hook: detaches active convolver and returns
     * caller-owned float[max_taps] L/R buffers (e.g. aliased over st->fdl[0..1]). */
    int  (*conv_get_upload_buf)(float **out_l, float **out_r, uint16_t *out_max_taps);
} s40_audio_fx_ops_t;

void s40_proto_register_audio_fx_ops(const s40_audio_fx_ops_t *ops);
void s40_proto_restore_saved_configs(void);
bool s40_proto_get_saved_bt_mode(uint8_t *out_mode);
/* Async debounced NOR KV flush — MUST run from app_core (never BLE ATT ISR/callback). */
void s40_proto_kv_request_urgent_flush(void);
bool s40_proto_kv_flush_poll(uint32_t now_ms);
void s40_proto_kv_flush_now(void);

/* Alignment-safe little-endian wire codec helpers */
static inline uint16_t s40_wire_rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline uint32_t s40_wire_rd_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static inline void s40_wire_wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static inline void s40_wire_wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif /* S40_PROTO_GATT_ROUTER_H */
