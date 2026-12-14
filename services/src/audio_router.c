/*
 * Phon S40 Firmware — 24-Bit Audio Router & Cue Player
 *
 * Coordinates 24-bit stream scenes (A2DP, LE_CIS, AURACAST_BIS, USB_UAC, HFP),
 * syncs 64-band peq_engine SOS slots -> phon_hal_eq_push_slots(), and streams
 * zero-DC polyphonic audio cues in 256-frame chunks via phon_cue_synth_stream -> phon_hal_audio_write_cue_pcm.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/audio_router.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/smart_anc.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_PIPELINE_UUID_TONE      0x7674u
#define PHON_PIPELINE_UUID_A2DP      0xD96Fu
#define PHON_PIPELINE_UUID_LE_AUDIO  0x99AAu
#define PHON_PIPELINE_UUID_ESCO      0xBA11u
#define PHON_PIPELINE_UUID_PC_AUDIO  0xDC8Du

typedef struct {
    bool               initialized;
    phon_audio_stream_t active_stream;
    uint32_t           sample_rate_hz;
    uint8_t            bit_depth;
    uint16_t           pipeline_uuid;
    bool               cues_enabled;
    uint8_t            cues_vol_pct;
    uint32_t           cues_mask;
    uint32_t           cues_played_count;
    phon_cue_id_t       last_cue_id;
} phon_audio_router_state_t;

static phon_audio_router_state_t g_audio = {
    .initialized    = false,
    .active_stream  = PHON_STREAM_IDLE,
    .sample_rate_hz = 48000u,
    .bit_depth      = 24u,
    .pipeline_uuid  = 0u,
    .cues_enabled   = true,
    .cues_vol_pct   = PHON_CUE_DEFAULT_VOL_PCT,
    .cues_mask      = PHON_CUE_ALL_ENABLED_MASK,
    .last_cue_id    = PHON_CUE_NONE
};

uint16_t phon_audio_router_resolve_uuid(const char *scene_name)
{
    if (scene_name == NULL) {
        return 0u;
    }
    if (strcmp(scene_name, "tone") == 0 || strcmp(scene_name, "ring") == 0 ||
        strcmp(scene_name, "key_tone") == 0) {
        return PHON_PIPELINE_UUID_TONE;
    }
    if (strcmp(scene_name, "a2dp") == 0 || strcmp(scene_name, "linein") == 0) {
        return PHON_PIPELINE_UUID_A2DP;
    }
    if (strcmp(scene_name, "le_audio") == 0 || strcmp(scene_name, "auracast") == 0) {
        return PHON_PIPELINE_UUID_LE_AUDIO;
    }
    if (strcmp(scene_name, "esco") == 0 || strcmp(scene_name, "le_audio_call") == 0 ||
        strcmp(scene_name, "mic_le_audio_call") == 0) {
        return PHON_PIPELINE_UUID_ESCO;
    }
    if (strcmp(scene_name, "pc_spk") == 0 || strcmp(scene_name, "pc_mic") == 0) {
        return PHON_PIPELINE_UUID_PC_AUDIO;
    }
    return 0u;
}

int phon_audio_router_sync_peq(uint32_t sample_rate_hz)
{
    const uint32_t output_rate = phon_hal_eq_output_rate();
    if (output_rate != 0u) { sample_rate_hz = output_rate; }
    if (sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        sample_rate_hz = 48000u;
    }
    int rc = phon_peq_commit(sample_rate_hz);
    if (rc != PHON_OK) {
        return rc;
    }
    g_audio.sample_rate_hz = sample_rate_hz;
    float pre_l = 0.0f;
    float pre_r = 0.0f;
    (void)phon_peq_get_preamp(&pre_l, &pre_r);
    return phon_hal_eq_push_slots_lr(phon_peq_get_slots_l(),
                                    phon_peq_get_slots_r(),
                                    PHON_PEQ_MAX_BANDS,
                                    sample_rate_hz,
                                    pre_l,
                                    pre_r,
                                    phon_peq_get_driver_slots(),
                                    phon_peq_get_driver_slots_r(),
                                    PHON_DRIVER_COMP_BANDS);
}

int phon_audio_router_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled)
{
    phon_peq_set_fit_comp(boost_l_db, boost_r_db, enabled);
    if (!g_audio.initialized) {
        return PHON_OK;
    }
    const uint32_t target_sr = (g_audio.active_stream != PHON_STREAM_IDLE)
                                   ? g_audio.sample_rate_hz
                                   : phon_peq_get_sample_rate();
    int rc = phon_audio_router_sync_peq(target_sr);
    return (rc == PHON_ERR_NOSUP) ? PHON_OK : rc;
}

int phon_audio_router_init(void)
{
    int rc = phon_hal_audio_init_diff_dac();
    if (rc != 0) {
        return rc;
    }
    phon_peq_init();
    rc = phon_anc_mgr_init();
    if (rc != 0) {
        return rc;
    }
    (void)phon_smart_anc_init();

    g_audio.active_stream     = PHON_STREAM_IDLE;
    g_audio.sample_rate_hz    = 48000u;
    g_audio.bit_depth         = 24u;
    g_audio.pipeline_uuid     = 0u;
    g_audio.cues_enabled      = true;
    g_audio.cues_vol_pct      = PHON_CUE_DEFAULT_VOL_PCT;
    g_audio.cues_mask         = PHON_CUE_ALL_ENABLED_MASK;
    g_audio.cues_played_count = 0u;
    g_audio.last_cue_id       = PHON_CUE_NONE;

    rc = phon_audio_router_sync_peq(g_audio.sample_rate_hz);
    if (rc != PHON_OK && rc != PHON_ERR_NOSUP) {
        return rc;
    }
    g_audio.initialized = true;
    return PHON_OK;
}

int phon_audio_router_open_stream(phon_audio_stream_t stream,
                                 uint32_t sample_rate_hz,
                                 uint8_t bit_depth)
{
    if (!g_audio.initialized) {
        int irc = phon_audio_router_init();
        if (irc != 0) {
            return irc;
        }
    }
    if ((int)stream < (int)PHON_STREAM_A2DP || (int)stream > (int)PHON_STREAM_TONE ||
        sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        (bit_depth != 16u && bit_depth != 24u && bit_depth != 32u)) {
        return PHON_ERR_ARG;
    }

    uint16_t uuid = PHON_PIPELINE_UUID_TONE;
    bool media_peq = false;
    if (stream == PHON_STREAM_A2DP) {
        uuid = PHON_PIPELINE_UUID_A2DP;
        media_peq = true;
    } else if (stream == PHON_STREAM_LE_CIS || stream == PHON_STREAM_AURACAST_BIS) {
        uuid = PHON_PIPELINE_UUID_LE_AUDIO;
        media_peq = true;
    } else if (stream == PHON_STREAM_USB_UAC) {
        uuid = PHON_PIPELINE_UUID_PC_AUDIO;
        media_peq = true;
    } else if (stream == PHON_STREAM_HFP_CALL) {
        uuid = PHON_PIPELINE_UUID_ESCO;
    }

    if (media_peq) {
        int rc = phon_audio_router_sync_peq(sample_rate_hz);
        if (rc != PHON_OK && rc != PHON_ERR_NOSUP) {
            return rc;
        }
    }

    g_audio.active_stream  = stream;
    g_audio.sample_rate_hz = sample_rate_hz;
    g_audio.bit_depth      = media_peq ? 24u : bit_depth;
    g_audio.pipeline_uuid  = uuid;
    return PHON_OK;
}

int phon_audio_router_close_stream(phon_audio_stream_t stream)
{
    if (g_audio.active_stream == stream || stream == PHON_STREAM_IDLE) {
        g_audio.active_stream = PHON_STREAM_IDLE;
        g_audio.pipeline_uuid = 0u;
    }
    return PHON_OK;
}

phon_audio_stream_t phon_audio_router_get_active_stream(void) { return g_audio.active_stream; }
uint32_t phon_audio_router_get_sample_rate_hz(void) { return g_audio.sample_rate_hz; }
uint8_t phon_audio_router_get_bit_depth(void) { return g_audio.bit_depth; }

int phon_cues_set_config(bool enabled, uint8_t vol_pct, uint32_t mask)
{
    if (vol_pct > 100u) {
        return PHON_ERR_ARG;
    }
    g_audio.cues_enabled = enabled;
    g_audio.cues_vol_pct = vol_pct;
    g_audio.cues_mask    = mask & PHON_CUE_ALL_ENABLED_MASK;
    return PHON_OK;
}

void phon_cues_get_config(bool *out_enabled, uint8_t *out_vol_pct, uint32_t *out_mask)
{
    if (out_enabled != NULL) { *out_enabled = g_audio.cues_enabled; }
    if (out_vol_pct != NULL) { *out_vol_pct = g_audio.cues_vol_pct; }
    if (out_mask != NULL)    { *out_mask    = g_audio.cues_mask; }
}

int phon_cues_play_sync_now(phon_cue_id_t id, bool blocking)
{
    if ((int)id < (int)PHON_CUE_POWER_ON || (int)id > (int)PHON_CUE_DFU_OR_OTA) {
        return PHON_ERR_ARG;
    }
    uint32_t bit = 1u << ((uint32_t)id - 1u);
    if (!g_audio.cues_enabled || g_audio.cues_vol_pct == 0u ||
        (g_audio.cues_mask & bit) == 0u) {
        return PHON_OK;
    }

    int rc = phon_hal_audio_begin_cue(blocking);
    if (rc != PHON_OK) { return rc; }

    phon_cue_stream_t stream;
    rc = phon_cue_synth_stream_init(&stream, id, PHON_CUE_DEFAULT_SR_HZ, g_audio.cues_vol_pct);
    bool done = false;
    size_t total_frames = 0u;
    int16_t chunk[PHON_CUE_STREAM_CHUNK_FRAMES * 2u];
    while (rc == PHON_OK && !done) {
        size_t frames = 0u;
        rc = phon_cue_synth_stream(&stream, chunk, PHON_CUE_STREAM_CHUNK_FRAMES, &frames, &done);
        if (rc != PHON_OK) { break; }
        if (frames > 0u) {
            rc = phon_hal_audio_write_cue_pcm(chunk, frames, PHON_CUE_DEFAULT_SR_HZ, blocking);
            total_frames += frames;
        }
    }
    if (rc == PHON_OK && total_frames == 0u) { rc = PHON_ERR_STATE; }
    if (rc == PHON_OK) {
        g_audio.cues_played_count++;
        g_audio.last_cue_id = id;
    }
    phon_hal_audio_end_cue();
    return rc;
}

int phon_cues_play(phon_cue_id_t id, bool blocking)
{
    if ((int)id < (int)PHON_CUE_POWER_ON || (int)id > (int)PHON_CUE_DFU_OR_OTA) {
        return PHON_ERR_ARG;
    }
    uint32_t bit = 1u << ((uint32_t)id - 1u);
    if (!g_audio.cues_enabled || g_audio.cues_vol_pct == 0u ||
        (g_audio.cues_mask & bit) == 0u) {
        return PHON_OK;
    }
    /* Offload non-blocking cues to the dedicated RTOS worker thread on BR50 so
     * app_core never stalls AND DAC receives continuous underrun-free audio. */
    if (!blocking && phon_hal_audio_dispatch_async_cue((uint8_t)id)) {
        return PHON_OK;
    }
    return phon_cues_play_sync_now(id, blocking);
}

uint32_t phon_cues_get_played_count(void) { return g_audio.cues_played_count; }
phon_cue_id_t phon_cues_get_last_played(void) { return g_audio.last_cue_id; }
