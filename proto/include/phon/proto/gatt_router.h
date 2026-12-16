/*
 * Phon S40 Firmware — GATT Frame Codec & Command Router
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_PROTO_GATT_ROUTER_H
#define PHON_PROTO_GATT_ROUTER_H

#include "phon/proto/gatt_wire.h"
#include "phon/proto/smart_anc_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t        seq;
    uint8_t        opcode;
    uint16_t       payload_len;
    const uint8_t *payload;
} phon_gatt_parsed_frame_t;

/* Build & validate "PH" v1 binary packets */
int phon_gatt_build_frame(uint8_t seq, uint8_t opcode, const uint8_t *payload,
                         uint16_t payload_len, uint8_t *out_frame, uint16_t out_cap);
phon_gatt_status_t phon_gatt_parse_frame(const uint8_t *rx, uint16_t rx_len,
                                        phon_gatt_parsed_frame_t *out_parsed);

/* Command (...0002), Telemetry (...0003), and Fast OTA (...0004) Router */
void phon_gatt_router_reset(void);
int phon_gatt_handle_packet(const uint8_t *rx, uint16_t rx_len,
                           uint8_t *tx_out, uint16_t *tx_inout_len);
int phon_gatt_handle_ota_stream(const uint8_t *chunk, uint16_t len);
void phon_gatt_notify_event(uint8_t event_id, const uint8_t *payload, uint16_t len);

/* Telemetry & OTA window inspection */
void phon_gatt_ota_prepare_poll(void);
void phon_gatt_ota_session_start(uint32_t total_size);
void phon_gatt_ota_session_close(void);
void phon_gatt_get_ota_progress(uint32_t *out_rx_offset, uint32_t *out_total_size,
                               bool *out_active);
bool phon_gatt_ota_is_busy(void);
uint16_t phon_gatt_get_last_notification(uint8_t *out_buf, uint16_t max_len,
                                        uint32_t *out_count);

/* Live Audio FX (Psychoacoustics C1-C3 & Convolver C4) platform bridge */
typedef struct {
    uint8_t  flags;                 /* PHON_PSYCHO_FLAG_* */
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
} phon_psycho_wire_cfg_t;

typedef struct {
    uint8_t  enabled;
    uint8_t  channels;              /* 0, 1 or 2 */
    uint8_t  wet_pct;               /* 0..100 */
    int8_t   gain_db_x10;           /* -120..+120 (-12.0..+12.0 dB) */
    uint16_t loaded_taps;           /* 0..1024 */
    uint16_t max_taps;              /* 1024 */
    uint32_t sample_rate_hz;        /* 48000 */
} phon_convolver_status_t;

typedef struct {
    int  (*apply_psycho)(const phon_psycho_wire_cfg_t *cfg);
    int  (*conv_set_params)(bool enabled, uint8_t wet_pct, int8_t gain_db_x10);
    int  (*conv_load_ir)(const float *ir_l, const float *ir_r,
                         uint16_t taps, uint8_t src_channels, uint32_t sr_hz);
    void (*conv_clear)(void);
    void (*conv_get_status)(phon_convolver_status_t *out);
    /* Optional zero-heap scratch hook: detaches active convolver and returns
     * caller-owned float[max_taps] L/R buffers (e.g. aliased over st->fdl[0..1]). */
    int  (*conv_get_upload_buf)(float **out_l, float **out_r, uint16_t *out_max_taps);
} phon_audio_fx_ops_t;

void phon_proto_register_audio_fx_ops(const phon_audio_fx_ops_t *ops);
void phon_proto_restore_saved_configs(void);
void phon_proto_restore_saved_device_name(void);
void phon_proto_restore_saved_pnp_id(void);
void phon_proto_kv_mark_pnp_dirty(void);
bool phon_proto_get_saved_bt_mode(uint8_t *out_mode);
/* Async debounced NOR KV flush — MUST run from app_core (never BLE ATT ISR/callback). */
void phon_proto_kv_request_urgent_flush(void);
bool phon_proto_kv_flush_poll(uint32_t now_ms);
void phon_proto_kv_flush_now(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_PROTO_GATT_ROUTER_H */
