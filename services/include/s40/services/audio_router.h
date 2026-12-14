/*
 * Haylou S40 Clean-Slate Open Firmware — 24-Bit Audio Router & Cue Player
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_AUDIO_ROUTER_H
#define S40_SERVICES_AUDIO_ROUTER_H

#include "s40/dsp/cue_synth.h"
#include "s40/dsp/peq_engine.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S40_STREAM_IDLE         = 0,
    S40_STREAM_A2DP         = 1,
    S40_STREAM_LE_CIS       = 2,
    S40_STREAM_AURACAST_BIS = 3,
    S40_STREAM_HFP_CALL     = 4,
    S40_STREAM_USB_UAC      = 5,
    S40_STREAM_TONE         = 6
} s40_audio_stream_t;

/* 24-bit stream & hardware PEQ slot router */
int s40_audio_router_init(void);
int s40_audio_router_open_stream(s40_audio_stream_t stream,
                                 uint32_t sample_rate_hz,
                                 uint8_t bit_depth);
int s40_audio_router_close_stream(s40_audio_stream_t stream);
s40_audio_stream_t s40_audio_router_get_active_stream(void);
uint32_t s40_audio_router_get_sample_rate_hz(void);
uint8_t s40_audio_router_get_bit_depth(void);
uint16_t s40_audio_router_resolve_uuid(const char *scene_name);
int s40_audio_router_sync_peq(uint32_t sample_rate_hz);
int s40_audio_router_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled);

/* Audio Cue Player Service */
int s40_cues_play(s40_cue_id_t id, bool blocking);
int s40_cues_play_sync_now(s40_cue_id_t id, bool blocking);
int s40_cues_set_config(bool enabled, uint8_t vol_pct, uint32_t mask);
void s40_cues_get_config(bool *out_enabled, uint8_t *out_vol_pct, uint32_t *out_mask);
uint32_t s40_cues_get_played_count(void);
s40_cue_id_t s40_cues_get_last_played(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_AUDIO_ROUTER_H */
