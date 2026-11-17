/*
 * Haylou S40 Custom Firmware — 24-Bit Audiophile jlstream Pipeline Orchestrator
 *
 * Manages the clean zero-Spatial, zero-Game-Mode 24-bit (Q23 in 32-bit int)
 * DSP graph stored in assets/stream.bin across:
 *   - 0xD96F: A2DP Sink (SBC / AAC / LDAC 96 kHz 24-bit) + Line-In + UAC Sink
 *   - 0x99AA: LE Audio Unicast 2-CIS (LC3) + Auracast Broadcast 2-BIS (LC3)
 *   - 0xBA11: HFP / CCP Dual-Mic AI DNS Voice Call (ADC2 Talk + ADC1 FF ENC)
 *   - 0xDC8D: USB-C UAC Speaker (48/96 kHz 24-bit) & USB Microphone
 *   - 0x7674: System Tone / KeyTone / Ring Prompt Mixer
 *
 * Replaces stock S40's 16-bit truncating WDRC[12] (0xDEFE, port 0100) with
 * 32-bit NODE_UUID_LIMITER (0x4E5B, port 0101, -0.5 dB ceiling), preserving
 * full 24-bit dynamic range end-to-end into JL_AUDDAC.
 */

#include "s40/s40_audio_eq.h"

#include <errno.h>
#include <string.h>

/* --------------------------------------------------------------------------
 * Compile-Time Bloat-Elimination & 24-Bit Pipeline Invariants
 * -------------------------------------------------------------------------- */

#ifndef TCFG_AUDIO_SPATIAL_EFFECT_ENABLE
#define TCFG_AUDIO_SPATIAL_EFFECT_ENABLE    0
#endif
#ifndef TCFG_EFFECT_DEV0_NODE_ENABLE
#define TCFG_EFFECT_DEV0_NODE_ENABLE        0
#endif
#ifndef TCFG_DYNAMIC_EQ_NODE_ENABLE
#define TCFG_DYNAMIC_EQ_NODE_ENABLE         0
#endif
#ifndef TCFG_HI_RES_AUDIO_ENEBALE
#define TCFG_HI_RES_AUDIO_ENEBALE           1
#endif
#ifndef TCFG_AUDIO_BIT_WIDTH
#define TCFG_AUDIO_BIT_WIDTH                1 /* 24-bit (Q23 in 32-bit int) */
#endif

_Static_assert(TCFG_AUDIO_SPATIAL_EFFECT_ENABLE == 0,
               "Spatial Audio (0x83E1) is permanently stripped in s40-firmware");
_Static_assert(TCFG_EFFECT_DEV0_NODE_ENABLE == 0,
               "Proprietary EFFECT_DEV0 (0xA4E1) is permanently stripped");

/* Pipeline UUIDs matching assets/stream.bin */
#define S40_PIPELINE_UUID_TONE              0x7674U
#define S40_PIPELINE_UUID_A2DP              0xD96FU
#define S40_PIPELINE_UUID_LE_AUDIO          0x99AAU
#define S40_PIPELINE_UUID_ESCO              0xBA11U
#define S40_PIPELINE_UUID_PC_AUDIO          0xDC8DU

/* Internal subsystem init hooks */
extern int s40_hw_eq_engine_init(void);
extern int s40_anc_controller_init(void);

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
/* Media configuration constants consumed by JieLi br50 media.a */
const int config_media_24bit_enable         = 1;
const int config_audio_eq_xfade_enable      = 1;
const int config_audio_limiter_xfade_enable = 1;

extern void a2dp_player_low_latency_enable(uint8_t enable) __attribute__((weak));
#endif

/* --------------------------------------------------------------------------
 * Pipeline Runtime State
 * -------------------------------------------------------------------------- */

typedef struct {
    bool               initialized;
    s40_audio_stream_t active_stream;
    uint32_t           stream_sample_rate_hz;
    uint8_t            bit_depth;
    uint16_t           active_pipeline_uuid;
} s40_pipeline_state_t;

static s40_pipeline_state_t g_pipe = {
    .initialized           = false,
    .active_stream         = S40_STREAM_IDLE,
    .stream_sample_rate_hz = 48000U,
    .bit_depth             = 24U,
    .active_pipeline_uuid  = 0U
};

/* --------------------------------------------------------------------------
 * Scene Name -> stream.bin Pipeline UUID Resolver
 * -------------------------------------------------------------------------- */

uint16_t s40_audio_pipeline_resolve_uuid(const char *scene_name)
{
    if (scene_name == NULL) {
        return 0U;
    }
    if (strcmp(scene_name, "tone") == 0 ||
        strcmp(scene_name, "ring") == 0 ||
        strcmp(scene_name, "key_tone") == 0) {
        return S40_PIPELINE_UUID_TONE;
    }
    if (strcmp(scene_name, "a2dp") == 0 ||
        strcmp(scene_name, "linein") == 0) {
        return S40_PIPELINE_UUID_A2DP;
    }
    if (strcmp(scene_name, "le_audio") == 0 ||
        strcmp(scene_name, "auracast") == 0) {
        return S40_PIPELINE_UUID_LE_AUDIO;
    }
    if (strcmp(scene_name, "esco") == 0 ||
        strcmp(scene_name, "le_audio_call") == 0 ||
        strcmp(scene_name, "mic_le_audio_call") == 0) {
        return S40_PIPELINE_UUID_ESCO;
    }
    if (strcmp(scene_name, "pc_spk") == 0 ||
        strcmp(scene_name, "pc_mic") == 0) {
        return S40_PIPELINE_UUID_PC_AUDIO;
    }
    return 0U;
}

/* --------------------------------------------------------------------------
 * Public Initialization & Stream Lifecycle API
 * -------------------------------------------------------------------------- */

int s40_audio_init(void)
{
    int rc = s40_hw_eq_engine_init();
    if (rc != 0) {
        return rc;
    }
    rc = s40_anc_controller_init();
    if (rc != 0) {
        return rc;
    }

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    /* Permanently lock A2DP to full rock-solid RF buffer (no Game Mode truncation) */
    if (a2dp_player_low_latency_enable != NULL) {
        a2dp_player_low_latency_enable(0U);
    }
#endif

    g_pipe.active_stream         = S40_STREAM_IDLE;
    g_pipe.stream_sample_rate_hz = 48000U;
    g_pipe.bit_depth             = 24U;
    g_pipe.active_pipeline_uuid  = 0U;
    g_pipe.initialized           = true;
    return 0;
}

int s40_audio_pipeline_open(s40_audio_stream_t stream,
                            uint32_t sample_rate_hz,
                            uint8_t bit_depth)
{
    if (!g_pipe.initialized) {
        int rc = s40_audio_init();
        if (rc != 0) {
            return rc;
        }
    }
    if ((int)stream < (int)S40_STREAM_A2DP || (int)stream > (int)S40_STREAM_TONE) {
        return -EINVAL;
    }
    if (sample_rate_hz < 8000U || sample_rate_hz > 192000U) {
        return -EINVAL;
    }
    if (bit_depth != 16U && bit_depth != 24U && bit_depth != 32U) {
        return -EINVAL;
    }

    uint16_t uuid = 0U;
    bool uses_media_peq = false;

    switch (stream) {
    case S40_STREAM_A2DP:
        uuid = S40_PIPELINE_UUID_A2DP;
        uses_media_peq = true;
        break;
    case S40_STREAM_LE_CIS:
    case S40_STREAM_AURACAST_BIS:
        uuid = S40_PIPELINE_UUID_LE_AUDIO;
        uses_media_peq = true;
        break;
    case S40_STREAM_USB_UAC:
        uuid = S40_PIPELINE_UUID_PC_AUDIO;
        uses_media_peq = true;
        break;
    case S40_STREAM_HFP_CALL:
        uuid = S40_PIPELINE_UUID_ESCO;
        break;
    case S40_STREAM_TONE:
        uuid = S40_PIPELINE_UUID_TONE;
        break;
    case S40_STREAM_IDLE:
    default:
        return -EINVAL;
    }

    /*
     * Re-commit hardware PEQ at the newly negotiated sample rate so ultrasonic
     * bands (> 0.45 * fs) engage at 96 kHz LDAC and auto-bypass at 48 kHz LC3/UAC.
     */
    if (uses_media_peq) {
        int rc = s40_peq_commit(sample_rate_hz);
        if (rc != 0) {
            return rc;
        }
    }

    g_pipe.active_stream         = stream;
    g_pipe.stream_sample_rate_hz = sample_rate_hz;
    /* Media pipelines run internal 24-bit Q23 processing end-to-end */
    g_pipe.bit_depth             = uses_media_peq ? 24U : bit_depth;
    g_pipe.active_pipeline_uuid  = uuid;
    return 0;
}

int s40_audio_pipeline_close(s40_audio_stream_t stream)
{
    if (!g_pipe.initialized) {
        return 0;
    }
    if (g_pipe.active_stream == stream || stream == S40_STREAM_IDLE) {
        g_pipe.active_stream        = S40_STREAM_IDLE;
        g_pipe.active_pipeline_uuid = 0U;
    }
    return 0;
}

s40_audio_stream_t s40_audio_pipeline_get_active(void)
{
    return g_pipe.active_stream;
}

uint8_t s40_audio_pipeline_get_bit_depth(void)
{
    return g_pipe.bit_depth;
}
