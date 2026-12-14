/*
 * 16-Event Zero-DC Polyphonic Acoustic Cue Synthesizer (Flagship Warm Palette)
 *
 * Acoustic design principles:
 *   - Warm D-major / B-minor musical palette centered in 260..1175 Hz (avoids
 *     ear-canal 2-4 kHz harshness and piercing >1.4 kHz test-generator beeps).
 *   - Dynamic harmonic bloom: 2nd and 3rd overtones decay 3-6x faster than the
 *     fundamental (harm_tau_ms = 12..52 ms), producing organic rosewood marimba,
 *     felt Rhodes bell, velvet pad, and soft glass-celesta timbres instead of
 *     static sine+harmonic beeps.
 *   - Every event family has an unmistakable timbre + pitch contour + rhythm:
 *       Power On/Off      : 4-note warm D-major felt-bell arpeggio (up / down)
 *       BT Connect/Disc   : Warm fifth up / soft fourth down; Pairing sonar E5->B4
 *       ANC Modes         : Velvet seal G4->C4 (ON), Airy window E5->B5 (Trans),
 *                           Balanced D5->G5 (Adaptive), Single rosewood E4 (OFF)
 *       Transport Modes   : LDAC 3-note warm sparkle, LE Audio sleek 4th, Auracast beacon
 *       Tactile / Alerts  : Soft wooden knocks (Volume Limit, <40ms Gesture),
 *                           polite minor-third velvet Low Battery, warm OTA triad
 */

#include "phon/dsp/cue_synth.h"
#include "dsp_math.h"

#define PHON_CUE_ERR_ARG (-22)

typedef struct {
    uint16_t start_ms;
    uint16_t dur_ms;
    float    freq_hz;
    float    pan_l;
    float    pan_r;
} phon_cue_voice_t;

typedef struct {
    const char     *name;
    uint16_t        total_ms;
    uint8_t         atk_ms;
    uint8_t         rel_ms;
    float           harm2;
    float           harm3;
    float           decay_tau_ms;
    float           harm_tau_ms;
    phon_cue_voice_t voices[PHON_CUE_MAX_VOICES];
} phon_cue_spec_t;

static const phon_cue_spec_t k_cues[PHON_CUE_COUNT] = {
    /* 1: POWER_ON — lush AirPods/Sony-inspired ascending Dmaj9 chord bloom (D4-A4-E5-F#5) */
    { "POWER_ON", 520u, 14u, 95u, 0.24f, 0.06f, 270.0f, 54.0f,
      {{0u, 520u, 293.66f, 1.00f, 0.90f}, {70u, 450u, 440.00f, 0.92f, 1.00f},
       {140u, 380u, 659.25f, 1.00f, 0.92f}, {200u, 320u, 739.99f, 0.94f, 1.00f}} },
    /* 2: POWER_OFF — serene descending Dmaj7 exhale (F#5-D5-A4-D4) */
    { "POWER_OFF", 480u, 14u, 110u, 0.18f, 0.04f, 245.0f, 44.0f,
      {{0u, 340u, 739.99f, 1.00f, 0.92f}, {72u, 330u, 587.33f, 0.92f, 1.00f},
       {144u, 320u, 440.00f, 1.00f, 0.94f}, {210u, 270u, 293.66f, 0.94f, 1.00f}} },
    /* 3: BT_PAIRING — delicate crystalline harp sonar (E5->B4 with overlapping ring) */
    { "BT_PAIRING", 360u, 12u, 80u, 0.24f, 0.07f, 210.0f, 46.0f,
      {{0u, 260u, 659.25f, 0.94f, 1.00f}, {120u, 240u, 493.88f, 1.00f, 0.94f},
       {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 4: BT_CONNECTED — signature AirPods-like warm D-major chord bloom (A4 -> D5 + F#5) */
    { "BT_CONNECTED", 420u, 12u, 95u, 0.26f, 0.06f, 240.0f, 52.0f,
      {{0u, 260u, 440.00f, 1.00f, 0.94f}, {82u, 338u, 587.33f, 0.94f, 1.00f},
       {108u, 312u, 739.99f, 1.00f, 0.90f}, {0,0,0,0,0}} },
    /* 5: BT_DISCONNECTED — gentle descending unresolved sigh (E5 -> B4 -> G4) */
    { "BT_DISCONNECTED", 380u, 12u, 85u, 0.16f, 0.03f, 200.0f, 38.0f,
      {{0u, 210u, 659.25f, 1.00f, 0.94f}, {92u, 230u, 493.88f, 0.94f, 1.00f},
       {175u, 205u, 392.00f, 0.98f, 0.98f}, {0,0,0,0,0}} },
    /* 6: ANC_ON — deep enveloping AirPods Pro / XM5 seal chord (G4 -> D4 + C4 velvet swell) */
    { "ANC_ON", 380u, 18u, 90u, 0.14f, 0.00f, 250.0f, 40.0f,
      {{0u, 230u, 392.00f, 1.00f, 0.96f}, {84u, 296u, 293.66f, 0.96f, 1.00f},
       {96u, 284u, 261.63f, 0.65f, 0.65f}, {0,0,0,0,0}} },
    /* 7: ANC_TRANSPARENCY — airy open-window rising fifth chime (D5 -> A5 + gentle stereo shimmer) */
    { "ANC_TRANSPARENCY", 400u, 12u, 95u, 0.25f, 0.08f, 250.0f, 60.0f,
      {{0u, 260u, 587.33f, 1.00f, 0.90f}, {78u, 322u, 880.00f, 0.90f, 1.00f},
       {84u, 316u, 882.20f, 0.45f, 0.35f}, {0,0,0,0,0}} },
    /* 8: ANC_ADAPTIVE — balanced melodic rising triad (D5 -> G5 + B5) */
    { "ANC_ADAPTIVE", 390u, 12u, 85u, 0.22f, 0.06f, 235.0f, 48.0f,
      {{0u, 240u, 587.33f, 1.00f, 0.93f}, {78u, 312u, 783.99f, 0.93f, 1.00f},
       {115u, 275u, 987.77f, 0.72f, 0.78f}, {0,0,0,0,0}} },
    /* 9: ANC_OFF — single warm resonant rosewood marimba tone E4 (1-voice reference) */
    { "ANC_OFF", 180u, 9u, 55u, 0.20f, 0.12f, 110.0f, 24.0f,
      {{0u, 180u, 329.63f, 1.00f, 1.00f}, {0,0,0,0,0}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 10: MODE_LDAC — radiant Hi-Res harp arpeggio (F#5-A5-D6 <= 1175 Hz) */
    { "MODE_LDAC", 440u, 11u, 95u, 0.24f, 0.07f, 260.0f, 56.0f,
      {{0u, 440u, 739.99f, 1.00f, 0.90f}, {62u, 378u, 880.00f, 0.90f, 1.00f},
       {124u, 316u, 1174.66f, 0.96f, 1.00f}, {0,0,0,0,0}} },
    /* 11: MODE_LE_AUDIO — sleek modern luminous fifth (E5 -> B5) */
    { "MODE_LE_AUDIO", 360u, 11u, 80u, 0.24f, 0.05f, 225.0f, 46.0f,
      {{0u, 240u, 659.25f, 1.00f, 0.93f}, {80u, 280u, 987.77f, 0.93f, 1.00f},
       {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 12: MODE_AURACAST — open floating broadcast triad (D5-A5-B5) */
    { "MODE_AURACAST", 460u, 12u, 100u, 0.22f, 0.06f, 265.0f, 54.0f,
      {{0u, 460u, 587.33f, 1.00f, 0.92f}, {72u, 388u, 880.00f, 0.92f, 1.00f},
       {144u, 316u, 987.77f, 0.98f, 1.00f}, {0,0,0,0,0}} },
    /* 13: VOLUME_LIMIT — soft rounded marimba bubble A5 (1-voice reference) */
    { "VOLUME_LIMIT", 110u, 8u, 38u, 0.16f, 0.10f, 65.0f, 18.0f,
      {{0u, 110u, 880.00f, 1.00f, 1.00f}, {0,0,0,0,0}, {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 14: GESTURE_TICK — < 40 ms organic soft wood-drop click */
    { "GESTURE_TICK", 34u, 8u, 18u, 0.18f, 0.10f, 24.0f, 12.0f,
      {{0u, 34u, 540.00f, 1.00f, 1.00f}, {0u, 28u, 1080.00f, 0.26f, 0.26f},
       {0,0,0,0,0}, {0,0,0,0,0}} },
    /* 15: LOW_BATTERY — polite warm descending minor phrase (E4 -> C#4 -> B3) */
    { "LOW_BATTERY", 440u, 14u, 90u, 0.14f, 0.00f, 230.0f, 38.0f,
      {{0u, 220u, 329.63f, 1.00f, 0.96f}, {125u, 230u, 277.18f, 0.96f, 1.00f},
       {235u, 205u, 246.94f, 1.00f, 1.00f}, {0,0,0,0,0}} },
    /* 16: DFU_OR_OTA — warm resonant service triad (A4-C#5-E5) */
    { "DFU_OR_OTA", 440u, 12u, 95u, 0.20f, 0.05f, 250.0f, 48.0f,
      {{0u, 440u, 440.00f, 1.00f, 0.94f}, {70u, 370u, 554.37f, 0.94f, 1.00f},
       {140u, 300u, 659.25f, 1.00f, 0.94f}, {0,0,0,0,0}} }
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

static void init_oscs(const phon_cue_spec_t *sp, uint32_t sr_hz, size_t total_f,
                      phon_cue_osc_state_t o[PHON_CUE_MAX_VOICES])
{
    /* Honor each cue's tailored attack/release so chords bloom and ring out softly. */
    const size_t v_atk = ((size_t)((sp->atk_ms > 8u) ? sp->atk_ms : 8u) * sr_hz + 999u) / 1000u;
    const size_t v_rel = ((size_t)((sp->rel_ms > 16u) ? sp->rel_ms : 16u) * sr_hz + 999u) / 1000u;
    for (size_t v = 0u; v < PHON_CUE_MAX_VOICES; v++) {
        memset(&o[v], 0, sizeof(o[v]));
        if (sp->voices[v].dur_ms == 0u || sp->voices[v].freq_hz <= 0.0f) continue;
        o[v].start_f = ((size_t)sp->voices[v].start_ms * sr_hz) / 1000u;
        o[v].end_f   = o[v].start_f + (((size_t)sp->voices[v].dur_ms * sr_hz) / 1000u);
        if (o[v].end_f > total_f) o[v].end_f = total_f;
        const size_t vlen = (o[v].end_f > o[v].start_f) ? (o[v].end_f - o[v].start_f) : 1u;
        o[v].atk_f   = (v_atk < (vlen / 2u)) ? v_atk : (vlen / 2u);
        o[v].rel_f   = (v_rel < ((vlen * 3u) / 4u)) ? v_rel : ((vlen * 3u) / 4u);
        o[v].inv_atk = (o[v].atk_f > 0u) ? (1.0f / ((float)o[v].atk_f + 1.0e-12f)) : 0.0f;
        o[v].inv_rel = (o[v].rel_f > 0u) ? (1.0f / ((float)o[v].rel_f + 1.0e-12f)) : 0.0f;
        o[v].c_cur   = 1.0f;
        double ss = 0.0, cs = 1.0;
        phon_dsp_sin_cos((2.0 * PHON_DSP_PI_D * (double)sp->voices[v].freq_hz) / (double)sr_hz, &ss, &cs);
        o[v].s_step     = (float)ss;
        o[v].c_step     = (float)cs;
        o[v].decay_cur  = 1.0f;
        o[v].decay_step = (float)phon_dsp_exp(-1000.0 / ((double)sp->decay_tau_ms * (double)sr_hz));
        o[v].harm_cur   = 1.0f;
        o[v].harm_step  = (float)phon_dsp_exp(-1000.0 / ((double)sp->harm_tau_ms * (double)sr_hz));
        o[v].pan_l      = sp->voices[v].pan_l;
        o[v].pan_r      = sp->voices[v].pan_r;
    }
}

static void step_frame(phon_cue_osc_state_t osc[PHON_CUE_MAX_VOICES],
                       float harm2, float harm3,
                       size_t n, float m_env, float *out_l, float *out_r)
{
    float sl = 0.0f, sr = 0.0f;
    for (size_t v = 0u; v < PHON_CUE_MAX_VOICES; v++) {
        if (n < osc[v].start_f || n >= osc[v].end_f) continue;
        const float ve = smooth_env_f32(n - osc[v].start_f, osc[v].end_f - osc[v].start_f,
                                        osc[v].atk_f, osc[v].inv_atk,
                                        osc[v].rel_f, osc[v].inv_rel) * osc[v].decay_cur;
        float s1 = osc[v].s_cur, c1 = osc[v].c_cur;
        if ((n & 63u) == 0u) {
            const float ren = 1.5f - (0.5f * ((s1 * s1) + (c1 * c1)));
            s1 *= ren; c1 *= ren;
        }
        /* Dynamic acoustic overtone bloom: 2nd & 3rd partials via Chebyshev identities
         * decay faster than fundamental (harm_cur), melting into velvety pure tone. */
        const float s2 = 2.0f * s1 * c1;
        const float s3 = s1 * ((4.0f * c1 * c1) - 1.0f);
        const float sig = (s1 + (((s2 * harm2) + (s3 * harm3)) * osc[v].harm_cur)) * ve;
        sl += sig * osc[v].pan_l; sr += sig * osc[v].pan_r;
        osc[v].s_cur = (osc[v].c_step * s1) + (osc[v].s_step * c1);
        osc[v].c_cur = (osc[v].c_step * c1) - (osc[v].s_step * s1);
        osc[v].decay_cur *= osc[v].decay_step;
        osc[v].harm_cur  *= osc[v].harm_step;
    }
    *out_l = sl * m_env;
    *out_r = sr * m_env;
}

const char *phon_cue_synth_name(phon_cue_id_t id)
{
    return (id >= PHON_CUE_POWER_ON && id <= PHON_CUE_DFU_OR_OTA) ? k_cues[(size_t)id - 1u].name : "NONE";
}

uint16_t phon_cue_synth_duration_ms(phon_cue_id_t id)
{
    return (id >= PHON_CUE_POWER_ON && id <= PHON_CUE_DFU_OR_OTA) ? k_cues[(size_t)id - 1u].total_ms : 0u;
}

size_t phon_cue_synth_frame_count(phon_cue_id_t id, uint32_t sr_hz)
{
    if (id < PHON_CUE_POWER_ON || id > PHON_CUE_DFU_OR_OTA || sr_hz < 8000u || sr_hz > 192000u) return 0u;
    return ((size_t)k_cues[(size_t)id - 1u].total_ms * (size_t)sr_hz) / 1000u;
}

static uint32_t compute_max_simultaneous_voices(const phon_cue_spec_t *sp)
{
    uint32_t max_simul = 1u;
    for (size_t i = 0u; i < PHON_CUE_MAX_VOICES; i++) {
        if (sp->voices[i].dur_ms == 0u || sp->voices[i].freq_hz <= 0.0f) {
            continue;
        }
        const uint32_t t = sp->voices[i].start_ms;
        uint32_t simul = 0u;
        for (size_t j = 0u; j < PHON_CUE_MAX_VOICES; j++) {
            if (sp->voices[j].dur_ms == 0u || sp->voices[j].freq_hz <= 0.0f) {
                continue;
            }
            const uint32_t s = sp->voices[j].start_ms;
            const uint32_t e = s + sp->voices[j].dur_ms;
            if (t >= s && t < e) {
                simul++;
            }
        }
        if (simul > max_simul) {
            max_simul = simul;
        }
    }
    return max_simul;
}

int phon_cue_synth_stream_init(phon_cue_stream_t *st, phon_cue_id_t id, uint32_t sr_hz, uint8_t vol_pct)
{
    if (st == NULL || id < PHON_CUE_POWER_ON || id > PHON_CUE_DFU_OR_OTA ||
        sr_hz < 8000u || sr_hz > 192000u) return PHON_CUE_ERR_ARG;
    const phon_cue_spec_t *sp = &k_cues[(size_t)id - 1u];
    const size_t total_f = ((size_t)sp->total_ms * (size_t)sr_hz) / 1000u;
    if (total_f < 4u) return PHON_CUE_ERR_ARG;
    memset(st, 0, sizeof(*st));
    st->cue_id = (uint8_t)id; st->total_frames = total_f;
    st->harm2 = sp->harm2; st->harm3 = sp->harm3;
    if (vol_pct == 0u) { st->muted = true; return 0; }
    if (vol_pct > 100u) vol_pct = 100u;
    /*
     * Polyphony-aware headroom scaling:
     *   1-voice ceiling: -13.0 dBFS (7335) @ vol=60%, -7.0 dBFS (14636) @ vol=100%
     *   Multi-voice chords scale by 1 / sqrt(1 + 0.35 * (max_simul - 1)) so 3/4-voice
     *   chords match 1-voice perceived loudness and protect the raw 40 mm driver.
     */
    const float base_peak = (vol_pct <= 60u)
        ? (7335.0f * ((float)vol_pct / 60.0f))
        : (7335.0f + (7301.0f * ((float)(vol_pct - 60u) / 40.0f)));
    const uint32_t max_simul = compute_max_simultaneous_voices(sp);
    const float poly_denom = phon_dsp_sqrtf(1.0f + (0.35f * (float)(max_simul - 1u)));
    const float target_peak = base_peak / poly_denom;

    st->m_atk = ((size_t)sp->atk_ms * sr_hz + 999u) / 1000u;
    st->m_rel = ((size_t)sp->rel_ms * sr_hz + 999u) / 1000u;
    st->m_inv_atk = (st->m_atk > 0u) ? (1.0f / ((float)st->m_atk + 1.0e-12f)) : 0.0f;
    st->m_inv_rel = (st->m_rel > 0u) ? (1.0f / ((float)st->m_rel + 1.0e-12f)) : 0.0f;
    float dc_kl = 0.0f, dc_kr = 0.0f, peak = 1.0e-12f;
    for (int pass = 0; pass < 2; pass++) {
        init_oscs(sp, sr_hz, total_f, st->osc);
        float sum_l = 0.0f, sum_r = 0.0f, sum_w = 0.0f;
        for (size_t n = 0u; n < total_f; n++) {
            const float m_env = smooth_env_f32(n, total_f, st->m_atk, st->m_inv_atk,
                                               st->m_rel, st->m_inv_rel);
            float sl = 0.0f, sr = 0.0f;
            step_frame(st->osc, st->harm2, st->harm3, n, m_env, &sl, &sr);
            if (pass == 0) { sum_l += sl; sum_r += sr; sum_w += m_env; }
            else {
                sl -= dc_kl * m_env; sr -= dc_kr * m_env;
                const float al = (sl < 0.0f) ? -sl : sl, ar = (sr < 0.0f) ? -sr : sr;
                if (al > peak) peak = al;
                if (ar > peak) peak = ar;
            }
        }
        if (pass == 0 && sum_w > 1.0e-6f) {
            dc_kl = sum_l / (sum_w + 1.0e-12f);
            dc_kr = sum_r / (sum_w + 1.0e-12f);
        }
    }
    st->dc_kl = dc_kl; st->dc_kr = dc_kr;
    st->scale = target_peak / phon_dsp_fmaxf(peak, 1.0e-12f);
    init_oscs(sp, sr_hz, total_f, st->osc);
    return 0;
}

int phon_cue_synth_stream(phon_cue_stream_t *st, int16_t *out_stereo_lr,
                         size_t max_frames, size_t *out_frames, bool *out_done)
{
    if (out_frames != NULL) *out_frames = 0u;
    if (out_done != NULL) *out_done = false;
    if (st == NULL || st->cue_id < PHON_CUE_POWER_ON || st->cue_id > PHON_CUE_DFU_OR_OTA ||
        st->total_frames < 4u || (max_frames != 0u && out_stereo_lr == NULL)) {
        return PHON_CUE_ERR_ARG;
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
            step_frame(st->osc, st->harm2, st->harm3, n, m_env, &sl, &sr);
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

int phon_cue_synth_render(phon_cue_id_t id, uint32_t sr_hz, uint8_t vol_pct,
                         int16_t *out_stereo_lr, size_t max_frames, size_t *out_frames)
{
    if (out_frames != NULL) *out_frames = 0u;
    phon_cue_stream_t st;
    if (out_stereo_lr == NULL || phon_cue_synth_stream_init(&st, id, sr_hz, vol_pct) != 0 ||
        max_frames < st.total_frames) {
        return PHON_CUE_ERR_ARG;
    }
    return phon_cue_synth_stream(&st, out_stereo_lr, st.total_frames, out_frames, NULL);
}
