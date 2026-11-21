/*
 * 16-Event Zero-DC Polyphonic Musical Audio Cue Synthesizer
 */

#include "s40/dsp/cue_synth.h"
#include "dsp_math.h"

#define S40_CUE_ERR_ARG (-22)

typedef struct {
    uint16_t start_ms;
    uint16_t dur_ms;
    float    freq_hz;
    float    pan_l;
    float    pan_r;
} s40_cue_voice_t;

typedef struct {
    const char     *name;
    uint16_t        total_ms;
    uint8_t         atk_ms;
    uint8_t         rel_ms;
    float           harm2;
    float           decay_tau_ms;
    s40_cue_voice_t voices[S40_CUE_MAX_VOICES];
} s40_cue_spec_t;

static const s40_cue_spec_t k_cues[S40_CUE_COUNT] = {
    /* 1: POWER_ON — ascending C5-E5-G5-D6 warm bell chord */
    { "POWER_ON", 260u, 10u, 30u, 0.14f, 180.0f,
      {{0u, 260u, 523.25f, 1.0f, 0.92f}, {35u, 225u, 659.25f, 0.92f, 1.0f},
       {70u, 190u, 783.99f, 1.0f, 0.95f}, {105u, 155u, 1174.66f, 0.95f, 1.0f}} },
    /* 2: POWER_OFF — descending D6-G5-E5-C5 */
    { "POWER_OFF", 260u, 10u, 32u, 0.12f, 170.0f,
      {{0u, 150u, 1174.66f, 1.0f, 1.0f}, {40u, 150u, 783.99f, 0.95f, 1.0f},
       {80u, 150u, 659.25f, 1.0f, 0.95f}, {120u, 140u, 523.25f, 1.0f, 1.0f}} },
    /* 3: BT_PAIRING — soft dual sonar A5-E5 */
    { "BT_PAIRING", 210u, 10u, 24u, 0.08f, 140.0f,
      {{0u, 110u, 880.00f, 1.0f, 1.0f}, {95u, 115u, 659.25f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 4: BT_CONNECTED — crisp F5->C6 fifth */
    { "BT_CONNECTED", 180u, 9u, 22u, 0.12f, 130.0f,
      {{0u, 95u, 698.46f, 1.0f, 1.0f}, {75u, 105u, 1046.50f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 5: BT_DISCONNECTED — soft C6->G5 */
    { "BT_DISCONNECTED", 190u, 10u, 24u, 0.10f, 135.0f,
      {{0u, 100u, 1046.50f, 1.0f, 1.0f}, {80u, 110u, 783.99f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 6: ANC_ON — velvet G4->D4 */
    { "ANC_ON", 190u, 12u, 26u, 0.15f, 150.0f,
      {{0u, 105u, 392.00f, 1.0f, 1.0f}, {80u, 110u, 293.66f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 7: ANC_TRANSPARENCY — airy E5->B5 shimmer */
    { "ANC_TRANSPARENCY", 195u, 12u, 26u, 0.12f, 160.0f,
      {{0u, 115u, 659.25f, 1.0f, 0.9f}, {65u, 130u, 987.77f, 0.9f, 1.0f},
       {70u, 125u, 990.50f, 0.45f, 0.35f}, {0,0,0,0,0}} },
    /* 8: ANC_ADAPTIVE — D5->A5 */
    { "ANC_ADAPTIVE", 185u, 10u, 24u, 0.12f, 145.0f,
      {{0u, 100u, 587.33f, 1.0f, 1.0f}, {75u, 110u, 880.00f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 9: ANC_OFF — neutral E4 marimba tap */
    { "ANC_OFF", 95u, 8u, 22u, 0.18f, 55.0f,
      {{0u, 95u, 329.63f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 10: MODE_LDAC — Hi-Res C6-E6-G6 sparkle */
    { "MODE_LDAC", 210u, 9u, 24u, 0.10f, 150.0f,
      {{0u, 210u, 1046.50f, 1.0f, 0.92f}, {35u, 175u, 1318.51f, 0.92f, 1.0f},
       {70u, 140u, 1567.98f, 1.0f, 1.0f}, {0,0,0,0,0}} },
    /* 11: MODE_LE_AUDIO — A5->E6 */
    { "MODE_LE_AUDIO", 175u, 9u, 22u, 0.10f, 130.0f,
      {{0u, 95u, 880.00f, 1.0f, 1.0f}, {70u, 105u, 1318.51f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 12: MODE_AURACAST — G5-C6-D6 beacon */
    { "MODE_AURACAST", 215u, 10u, 24u, 0.11f, 155.0f,
      {{0u, 215u, 783.99f, 1.0f, 0.94f}, {40u, 175u, 1046.50f, 0.94f, 1.0f},
       {80u, 135u, 1174.66f, 1.0f, 1.0f}, {0,0,0,0,0}} },
    /* 13: VOLUME_LIMIT — soft G6 tick */
    { "VOLUME_LIMIT", 65u, 8u, 20u, 0.08f, 45.0f,
      {{0u, 65u, 1567.98f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 14: GESTURE_TICK — < 40 ms crisp tactile click (30 ms: 8 ms atk + 6 ms + 16 ms rel) */
    { "GESTURE_TICK", 30u, 8u, 16u, 0.16f, 22.0f,
      {{0u, 30u, 1150.00f, 1.0f, 1.0f}, {0u, 30u, 1725.00f, 0.35f, 0.35f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 15: LOW_BATTERY — gentle E4-C4 double chime */
    { "LOW_BATTERY", 230u, 10u, 26u, 0.14f, 150.0f,
      {{0u, 115u, 329.63f, 1.0f, 1.0f}, {105u, 125u, 261.63f, 1.0f, 1.0f}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 16: DFU_OR_OTA — D5-F#5-A5 service triad */
    { "DFU_OR_OTA", 225u, 10u, 26u, 0.12f, 165.0f,
      {{0u, 225u, 587.33f, 1.0f, 1.0f}, {40u, 185u, 739.99f, 0.95f, 1.0f},
       {80u, 145u, 880.00f, 1.0f, 0.95f}, {0,0,0,0,0}} }
};

static float smooth_env_f32(size_t idx, size_t len, size_t atk_f, float inv_atk,
                            size_t rel_f, float inv_rel)
{
    if (len < 2u || idx == 0u || idx >= (len - 1u)) { return 0.0f; }
    float e = 1.0f;
    if (idx < atk_f && atk_f > 0u) {
        const float u = (float)idx * inv_atk;
        e *= u * u * u * (u * (6.0f * u - 15.0f) + 10.0f);
    }
    const size_t rem = (len - 1u) - idx;
    if (rem < rel_f && rel_f > 0u) {
        const float u = (float)rem * inv_rel;
        e *= u * u * u * (u * (6.0f * u - 15.0f) + 10.0f);
    }
    return e;
}

static void init_oscs(const s40_cue_spec_t *sp, uint32_t sr_hz, size_t total_f,
                      s40_cue_osc_state_t o[S40_CUE_MAX_VOICES])
{
    const size_t min_atk = ((size_t)8u * sr_hz + 999u) / 1000u;
    const size_t min_rel = ((size_t)15u * sr_hz + 999u) / 1000u;
    const float  inv_atk = (min_atk > 0u) ? (1.0f / (float)min_atk) : 0.0f;
    const float  inv_rel = (min_rel > 0u) ? (1.0f / (float)min_rel) : 0.0f;
    for (size_t v = 0u; v < S40_CUE_MAX_VOICES; v++) {
        memset(&o[v], 0, sizeof(o[v]));
        if (sp->voices[v].dur_ms == 0u || sp->voices[v].freq_hz <= 0.0f) continue;
        o[v].start_f = ((size_t)sp->voices[v].start_ms * sr_hz) / 1000u;
        o[v].end_f   = o[v].start_f + (((size_t)sp->voices[v].dur_ms * sr_hz) / 1000u);
        if (o[v].end_f > total_f) o[v].end_f = total_f;
        o[v].atk_f   = min_atk;
        o[v].rel_f   = min_rel;
        o[v].inv_atk = inv_atk;
        o[v].inv_rel = inv_rel;
        o[v].c_cur   = 1.0f;
        double ss = 0.0, cs = 1.0;
        s40_dsp_sin_cos((2.0 * S40_DSP_PI_D * (double)sp->voices[v].freq_hz) / (double)sr_hz, &ss, &cs);
        o[v].s_step     = (float)ss;
        o[v].c_step     = (float)cs;
        o[v].decay_cur  = 1.0f;
        o[v].decay_step = (float)s40_dsp_exp(-1000.0 / ((double)sp->decay_tau_ms * (double)sr_hz));
        o[v].pan_l      = sp->voices[v].pan_l;
        o[v].pan_r      = sp->voices[v].pan_r;
    }
}

static void step_frame(s40_cue_osc_state_t osc[S40_CUE_MAX_VOICES], float harm2,
                       size_t n, float m_env, float *out_l, float *out_r)
{
    float sl = 0.0f, sr = 0.0f;
    for (size_t v = 0u; v < S40_CUE_MAX_VOICES; v++) {
        if (n < osc[v].start_f || n >= osc[v].end_f) continue;
        const float ve = smooth_env_f32(n - osc[v].start_f, osc[v].end_f - osc[v].start_f,
                                        osc[v].atk_f, osc[v].inv_atk,
                                        osc[v].rel_f, osc[v].inv_rel) * osc[v].decay_cur;
        float s1 = osc[v].s_cur, c1 = osc[v].c_cur;
        if ((n & 63u) == 0u) {
            const float ren = 1.5f - (0.5f * ((s1 * s1) + (c1 * c1)));
            s1 *= ren; c1 *= ren;
        }
        const float sig = (s1 + (2.0f * s1 * c1 * harm2)) * ve;
        sl += sig * osc[v].pan_l; sr += sig * osc[v].pan_r;
        osc[v].s_cur = (osc[v].c_step * s1) + (osc[v].s_step * c1);
        osc[v].c_cur = (osc[v].c_step * c1) - (osc[v].s_step * s1);
        osc[v].decay_cur *= osc[v].decay_step;
    }
    *out_l = sl * m_env;
    *out_r = sr * m_env;
}

const char *s40_cue_synth_name(s40_cue_id_t id)
{
    return (id >= S40_CUE_POWER_ON && id <= S40_CUE_DFU_OR_OTA) ? k_cues[(size_t)id - 1u].name : "NONE";
}

uint16_t s40_cue_synth_duration_ms(s40_cue_id_t id)
{
    return (id >= S40_CUE_POWER_ON && id <= S40_CUE_DFU_OR_OTA) ? k_cues[(size_t)id - 1u].total_ms : 0u;
}

size_t s40_cue_synth_frame_count(s40_cue_id_t id, uint32_t sr_hz)
{
    if (id < S40_CUE_POWER_ON || id > S40_CUE_DFU_OR_OTA || sr_hz < 8000u || sr_hz > 192000u) return 0u;
    return ((size_t)k_cues[(size_t)id - 1u].total_ms * (size_t)sr_hz) / 1000u;
}

int s40_cue_synth_stream_init(s40_cue_stream_t *st, s40_cue_id_t id, uint32_t sr_hz, uint8_t vol_pct)
{
    if (st == NULL || id < S40_CUE_POWER_ON || id > S40_CUE_DFU_OR_OTA ||
        sr_hz < 8000u || sr_hz > 192000u) return S40_CUE_ERR_ARG;
    const s40_cue_spec_t *sp = &k_cues[(size_t)id - 1u];
    const size_t total_f = ((size_t)sp->total_ms * (size_t)sr_hz) / 1000u;
    if (total_f < 4u) return S40_CUE_ERR_ARG;
    memset(st, 0, sizeof(*st));
    st->cue_id = (uint8_t)id; st->total_frames = total_f; st->harm2 = sp->harm2;
    if (vol_pct == 0u) { st->muted = true; return 0; }
    if (vol_pct > 100u) vol_pct = 100u;
    /* -12.00 dBFS (8230) at vol_pct=60; <= -6.04 dBFS (16340 < 16383) at vol_pct=100 */
    const float target_peak = (vol_pct <= 60u)
        ? (8230.0f * ((float)vol_pct / 60.0f))
        : (8230.0f + (8110.0f * ((float)(vol_pct - 60u) / 40.0f)));
    st->m_atk = ((size_t)sp->atk_ms * sr_hz + 999u) / 1000u;
    st->m_rel = ((size_t)sp->rel_ms * sr_hz + 999u) / 1000u;
    st->m_inv_atk = (st->m_atk > 0u) ? (1.0f / (float)st->m_atk) : 0.0f;
    st->m_inv_rel = (st->m_rel > 0u) ? (1.0f / (float)st->m_rel) : 0.0f;
    float dc_kl = 0.0f, dc_kr = 0.0f, peak = 1.0e-12f;
    for (int pass = 0; pass < 2; pass++) {
        init_oscs(sp, sr_hz, total_f, st->osc);
        double sum_l = 0.0, sum_r = 0.0, sum_w = 0.0;
        for (size_t n = 0u; n < total_f; n++) {
            const float m_env = smooth_env_f32(n, total_f, st->m_atk, st->m_inv_atk,
                                               st->m_rel, st->m_inv_rel);
            float sl = 0.0f, sr = 0.0f;
            step_frame(st->osc, st->harm2, n, m_env, &sl, &sr);
            if (pass == 0) { sum_l += (double)sl; sum_r += (double)sr; sum_w += (double)m_env; }
            else {
                sl -= dc_kl * m_env; sr -= dc_kr * m_env;
                const float al = (sl < 0.0f) ? -sl : sl, ar = (sr < 0.0f) ? -sr : sr;
                if (al > peak) peak = al;
                if (ar > peak) peak = ar;
            }
        }
        if (pass == 0 && sum_w > 1.0e-9) { dc_kl = (float)(sum_l / sum_w); dc_kr = (float)(sum_r / sum_w); }
    }
    st->dc_kl = dc_kl; st->dc_kr = dc_kr;
    st->scale = target_peak / peak;
    init_oscs(sp, sr_hz, total_f, st->osc);
    return 0;
}

int s40_cue_synth_stream(s40_cue_stream_t *st, int16_t *out_stereo_lr,
                         size_t max_frames, size_t *out_frames, bool *out_done)
{
    if (out_frames != NULL) *out_frames = 0u;
    if (out_done != NULL) *out_done = false;
    if (st == NULL || st->cue_id < S40_CUE_POWER_ON || st->cue_id > S40_CUE_DFU_OR_OTA ||
        st->total_frames < 4u || (max_frames != 0u && out_stereo_lr == NULL)) {
        return S40_CUE_ERR_ARG;
    }
    const size_t rem = (st->frame_idx < st->total_frames) ? (st->total_frames - st->frame_idx) : 0u;
    const size_t emit = (max_frames < rem) ? max_frames : rem;
    if (st->muted) {
        if (emit > 0u) memset(out_stereo_lr, 0, emit * 2u * sizeof(int16_t));
        st->frame_idx += emit;
    } else {
        for (size_t i = 0u; i < emit; i++) {
            const size_t n = st->frame_idx++;
            const float m_env = smooth_env_f32(n, st->total_frames, st->m_atk, st->m_inv_atk,
                                               st->m_rel, st->m_inv_rel);
            float sl = 0.0f, sr = 0.0f;
            step_frame(st->osc, st->harm2, n, m_env, &sl, &sr);
            const float ql = (sl - (st->dc_kl * m_env)) * st->scale;
            const float qr = (sr - (st->dc_kr * m_env)) * st->scale;
            const bool edge = (n == 0u || n == st->total_frames - 1u);
            out_stereo_lr[2u * i]      = edge ? 0 : (int16_t)((ql >= 0.0f) ? (ql + 0.5f) : (ql - 0.5f));
            out_stereo_lr[2u * i + 1u] = edge ? 0 : (int16_t)((qr >= 0.0f) ? (qr + 0.5f) : (qr - 0.5f));
        }
    }
    if (out_frames != NULL) *out_frames = emit;
    if (out_done != NULL) *out_done = (st->frame_idx >= st->total_frames);
    return 0;
}

int s40_cue_synth_render(s40_cue_id_t id, uint32_t sr_hz, uint8_t vol_pct,
                         int16_t *out_stereo_lr, size_t max_frames, size_t *out_frames)
{
    if (out_frames != NULL) *out_frames = 0u;
    s40_cue_stream_t st;
    if (out_stereo_lr == NULL || s40_cue_synth_stream_init(&st, id, sr_hz, vol_pct) != 0 ||
        max_frames < st.total_frames) {
        return S40_CUE_ERR_ARG;
    }
    return s40_cue_synth_stream(&st, out_stereo_lr, st.total_frames, out_frames, NULL);
}
