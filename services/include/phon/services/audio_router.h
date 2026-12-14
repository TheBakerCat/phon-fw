/*
 * Phon S40 Firmware — 24-Bit Audio Router & Cue Player
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_AUDIO_ROUTER_H
#define PHON_SERVICES_AUDIO_ROUTER_H

#include "phon/dsp/cue_synth.h"
#include "phon/dsp/peq_engine.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHON_STREAM_IDLE         = 0,
    PHON_STREAM_A2DP         = 1,
    PHON_STREAM_LE_CIS       = 2,
    PHON_STREAM_AURACAST_BIS = 3,
    PHON_STREAM_HFP_CALL     = 4,
    PHON_STREAM_USB_UAC      = 5,
    PHON_STREAM_TONE         = 6
} phon_audio_stream_t;

/* 24-bit stream & hardware PEQ slot router */
int phon_audio_router_init(void);
int phon_audio_router_open_stream(phon_audio_stream_t stream,
                                 uint32_t sample_rate_hz,
                                 uint8_t bit_depth);
int phon_audio_router_close_stream(phon_audio_stream_t stream);
phon_audio_stream_t phon_audio_router_get_active_stream(void);
uint32_t phon_audio_router_get_sample_rate_hz(void);
uint8_t phon_audio_router_get_bit_depth(void);
uint16_t phon_audio_router_resolve_uuid(const char *scene_name);
int phon_audio_router_sync_peq(uint32_t sample_rate_hz);
int phon_audio_router_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled);

/* Audio Cue Player Service */
int phon_cues_play(phon_cue_id_t id, bool blocking);
int phon_cues_play_sync_now(phon_cue_id_t id, bool blocking);
int phon_cues_set_config(bool enabled, uint8_t vol_pct, uint32_t mask);
void phon_cues_get_config(bool *out_enabled, uint8_t *out_vol_pct, uint32_t *out_mask);
uint32_t phon_cues_get_played_count(void);
phon_cue_id_t phon_cues_get_last_played(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_AUDIO_ROUTER_H */
