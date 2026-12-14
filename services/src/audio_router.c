/*
 * Haylou S40 Clean-Slate Open Firmware — 24-Bit Audio Router & Cue Player
 *
 * Coordinates 24-bit stream scenes (A2DP, LE_CIS, AURACAST_BIS, USB_UAC, HFP),
 * syncs 64-band peq_engine SOS slots -> s40_hal_eq_push_slots(), and streams
 * zero-DC polyphonic audio cues in 256-frame chunks via s40_cue_synth_stream -> s40_hal_audio_write_cue_pcm.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/audio_router.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/smart_anc.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/types.h"

#include <string.h>

#define S40_PIPELINE_UUID_TONE      0x7674u
#define S40_PIPELINE_UUID_A2DP      0xD96Fu
#define S40_PIPELINE_UUID_LE_AUDIO  0x99AAu
#define S40_PIPELINE_UUID_ESCO      0xBA11u
#define S40_PIPELINE_UUID_PC_AUDIO  0xDC8Du

typedef struct {
    bool               initialized;
    s40_audio_stream_t active_stream;
    uint32_t           sample_rate_hz;
    uint8_t            bit_depth;
    uint16_t           pipeline_uuid;
    bool               cues_enabled;
    uint8_t            cues_vol_pct;
    uint32_t           cues_mask;
    uint32_t           cues_played_count;
    s40_cue_id_t       last_cue_id;
} s40_audio_router_state_t;

static s40_audio_router_state_t g_audio = {
    .initialized    = false,
    .active_stream  = S40_STREAM_IDLE,
    .sample_rate_hz = 48000u,
    .bit_depth      = 24u,
    .pipeline_uuid  = 0u,
    .cues_enabled   = true,
    .cues_vol_pct   = S40_CUE_DEFAULT_VOL_PCT,
    .cues_mask      = S40_CUE_ALL_ENABLED_MASK,
    .last_cue_id    = S40_CUE_NONE
};

uint16_t s40_audio_router_resolve_uuid(const char *scene_name)
{
    if (scene_name == NULL) {
        return 0u;
    }
    if (strcmp(scene_name, "tone") == 0 || strcmp(scene_name, "ring") == 0 ||
        strcmp(scene_name, "key_tone") == 0) {
        return S40_PIPELINE_UUID_TONE;
    }
    if (strcmp(scene_name, "a2dp") == 0 || strcmp(scene_name, "linein") == 0) {
        return S40_PIPELINE_UUID_A2DP;
    }
    if (strcmp(scene_name, "le_audio") == 0 || strcmp(scene_name, "auracast") == 0) {
        return S40_PIPELINE_UUID_LE_AUDIO;
    }
    if (strcmp(scene_name, "esco") == 0 || strcmp(scene_name, "le_audio_call") == 0 ||
        strcmp(scene_name, "mic_le_audio_call") == 0) {
        return S40_PIPELINE_UUID_ESCO;
    }
    if (strcmp(scene_name, "pc_spk") == 0 || strcmp(scene_name, "pc_mic") == 0) {
        return S40_PIPELINE_UUID_PC_AUDIO;
    }
    return 0u;
}

int s40_audio_router_sync_peq(uint32_t sample_rate_hz)
{
    const uint32_t output_rate = s40_hal_eq_output_rate();
    if (output_rate != 0u) { sample_rate_hz = output_rate; }
    if (sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        sample_rate_hz = 48000u;
    }
    int rc = s40_peq_commit(sample_rate_hz);
    if (rc != S40_OK) {
        return rc;
    }
    g_audio.sample_rate_hz = sample_rate_hz;
    float pre_l = 0.0f;
    float pre_r = 0.0f;
    (void)s40_peq_get_preamp(&pre_l, &pre_r);
    return s40_hal_eq_push_slots_lr(s40_peq_get_slots_l(),
                                    s40_peq_get_slots_r(),
                                    S40_PEQ_MAX_BANDS,
                                    sample_rate_hz,
                                    pre_l,
                                    pre_r,
                                    s40_peq_get_driver_slots(),
                                    s40_peq_get_driver_slots_r(),
                                    S40_DRIVER_COMP_BANDS);
}

int s40_audio_router_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled)
{
    s40_peq_set_fit_comp(boost_l_db, boost_r_db, enabled);
    if (!g_audio.initialized) {
        return S40_OK;
    }
    const uint32_t target_sr = (g_audio.active_stream != S40_STREAM_IDLE)
                                   ? g_audio.sample_rate_hz
                                   : s40_peq_get_sample_rate();
    int rc = s40_audio_router_sync_peq(target_sr);
    return (rc == S40_ERR_NOSUP) ? S40_OK : rc;
}

int s40_audio_router_init(void)
{
    int rc = s40_hal_audio_init_diff_dac();
    if (rc != 0) {
        return rc;
    }
    s40_peq_init();
    rc = s40_anc_mgr_init();
    if (rc != 0) {
        return rc;
    }
    (void)s40_smart_anc_init();

    g_audio.active_stream     = S40_STREAM_IDLE;
    g_audio.sample_rate_hz    = 48000u;
    g_audio.bit_depth         = 24u;
    g_audio.pipeline_uuid     = 0u;
    g_audio.cues_enabled      = true;
    g_audio.cues_vol_pct      = S40_CUE_DEFAULT_VOL_PCT;
    g_audio.cues_mask         = S40_CUE_ALL_ENABLED_MASK;
    g_audio.cues_played_count = 0u;
    g_audio.last_cue_id       = S40_CUE_NONE;

    rc = s40_audio_router_sync_peq(g_audio.sample_rate_hz);
    if (rc != S40_OK && rc != S40_ERR_NOSUP) {
        return rc;
    }
    g_audio.initialized = true;
    return S40_OK;
}

int s40_audio_router_open_stream(s40_audio_stream_t stream,
                                 uint32_t sample_rate_hz,
                                 uint8_t bit_depth)
{
    if (!g_audio.initialized) {
        int irc = s40_audio_router_init();
        if (irc != 0) {
            return irc;
        }
    }
    if ((int)stream < (int)S40_STREAM_A2DP || (int)stream > (int)S40_STREAM_TONE ||
        sample_rate_hz < 8000u || sample_rate_hz > 192000u ||
        (bit_depth != 16u && bit_depth != 24u && bit_depth != 32u)) {
        return S40_ERR_ARG;
    }

    uint16_t uuid = S40_PIPELINE_UUID_TONE;
    bool media_peq = false;
    if (stream == S40_STREAM_A2DP) {
        uuid = S40_PIPELINE_UUID_A2DP;
        media_peq = true;
    } else if (stream == S40_STREAM_LE_CIS || stream == S40_STREAM_AURACAST_BIS) {
        uuid = S40_PIPELINE_UUID_LE_AUDIO;
        media_peq = true;
    } else if (stream == S40_STREAM_USB_UAC) {
        uuid = S40_PIPELINE_UUID_PC_AUDIO;
        media_peq = true;
    } else if (stream == S40_STREAM_HFP_CALL) {
        uuid = S40_PIPELINE_UUID_ESCO;
    }

    if (media_peq) {
        int rc = s40_audio_router_sync_peq(sample_rate_hz);
        if (rc != S40_OK && rc != S40_ERR_NOSUP) {
            return rc;
        }
    }

    g_audio.active_stream  = stream;
    g_audio.sample_rate_hz = sample_rate_hz;
    g_audio.bit_depth      = media_peq ? 24u : bit_depth;
    g_audio.pipeline_uuid  = uuid;
    return S40_OK;
}

int s40_audio_router_close_stream(s40_audio_stream_t stream)
{
    if (g_audio.active_stream == stream || stream == S40_STREAM_IDLE) {
        g_audio.active_stream = S40_STREAM_IDLE;
        g_audio.pipeline_uuid = 0u;
    }
    return S40_OK;
}

s40_audio_stream_t s40_audio_router_get_active_stream(void) { return g_audio.active_stream; }
uint32_t s40_audio_router_get_sample_rate_hz(void) { return g_audio.sample_rate_hz; }
uint8_t s40_audio_router_get_bit_depth(void) { return g_audio.bit_depth; }

int s40_cues_set_config(bool enabled, uint8_t vol_pct, uint32_t mask)
{
    if (vol_pct > 100u) {
        return S40_ERR_ARG;
    }
    g_audio.cues_enabled = enabled;
    g_audio.cues_vol_pct = vol_pct;
    g_audio.cues_mask    = mask & S40_CUE_ALL_ENABLED_MASK;
    return S40_OK;
}

void s40_cues_get_config(bool *out_enabled, uint8_t *out_vol_pct, uint32_t *out_mask)
{
    if (out_enabled != NULL) { *out_enabled = g_audio.cues_enabled; }
    if (out_vol_pct != NULL) { *out_vol_pct = g_audio.cues_vol_pct; }
    if (out_mask != NULL)    { *out_mask    = g_audio.cues_mask; }
}

int s40_cues_play_sync_now(s40_cue_id_t id, bool blocking)
{
    if ((int)id < (int)S40_CUE_POWER_ON || (int)id > (int)S40_CUE_DFU_OR_OTA) {
        return S40_ERR_ARG;
    }
    uint32_t bit = 1u << ((uint32_t)id - 1u);
    if (!g_audio.cues_enabled || g_audio.cues_vol_pct == 0u ||
        (g_audio.cues_mask & bit) == 0u) {
        return S40_OK;
    }

    int rc = s40_hal_audio_begin_cue(blocking);
    if (rc != S40_OK) { return rc; }

    s40_cue_stream_t stream;
    rc = s40_cue_synth_stream_init(&stream, id, S40_CUE_DEFAULT_SR_HZ, g_audio.cues_vol_pct);
    bool done = false;
    size_t total_frames = 0u;
    int16_t chunk[S40_CUE_STREAM_CHUNK_FRAMES * 2u];
    while (rc == S40_OK && !done) {
        size_t frames = 0u;
        rc = s40_cue_synth_stream(&stream, chunk, S40_CUE_STREAM_CHUNK_FRAMES, &frames, &done);
        if (rc != S40_OK) { break; }
        if (frames > 0u) {
            rc = s40_hal_audio_write_cue_pcm(chunk, frames, S40_CUE_DEFAULT_SR_HZ, blocking);
            total_frames += frames;
        }
    }
    if (rc == S40_OK && total_frames == 0u) { rc = S40_ERR_STATE; }
    if (rc == S40_OK) {
        g_audio.cues_played_count++;
        g_audio.last_cue_id = id;
    }
    s40_hal_audio_end_cue();
    return rc;
}

int s40_cues_play(s40_cue_id_t id, bool blocking)
{
    if ((int)id < (int)S40_CUE_POWER_ON || (int)id > (int)S40_CUE_DFU_OR_OTA) {
        return S40_ERR_ARG;
    }
    uint32_t bit = 1u << ((uint32_t)id - 1u);
    if (!g_audio.cues_enabled || g_audio.cues_vol_pct == 0u ||
        (g_audio.cues_mask & bit) == 0u) {
        return S40_OK;
    }
    /* Offload non-blocking cues to the dedicated RTOS worker thread on BR50 so
     * app_core never stalls AND DAC receives continuous underrun-free audio. */
    if (!blocking && s40_hal_audio_dispatch_async_cue((uint8_t)id)) {
        return S40_OK;
    }
    return s40_cues_play_sync_now(id, blocking);
}

uint32_t s40_cues_get_played_count(void) { return g_audio.cues_played_count; }
s40_cue_id_t s40_cues_get_last_played(void) { return g_audio.last_cue_id; }
