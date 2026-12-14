/*
 * R2 Open Modular C11 Brickwall Lookahead Limiter & Audio PLC
 */

#include "phon/dsp/limiter_plc.h"
#include "phon/dsp/biquad_sos.h"
#include "dsp_math.h"

#if defined(__GNUC__) || defined(__clang__)
#define PHON_R2_NOINLINE __attribute__((noinline))
#else
#define PHON_R2_NOINLINE
#endif

static inline int16_t f32_to_i16(float x)
{
    const float s = phon_dsp_clampf(x * 32768.0f, -32768.0f, 32767.0f);
    return (int16_t)((s >= 0.0f) ? (s + 0.5f) : (s - 0.5f));
}

static inline int32_t f32_to_qval(float x, uint8_t qval)
{
    const uint8_t q = (qval >= 15u && qval <= 23u) ? qval : 23u;
    const float scale = (float)(1u << q);
    const float max_pos = scale - 1.0f;
    const float min_neg = -scale;
    const float s = phon_dsp_clampf(x * scale, min_neg, max_pos);
    return (int32_t)((s >= 0.0f) ? (s + 0.5f) : (s - 0.5f));
}

/* =========================================================================
 * 1. Brickwall Lookahead Limiter
 * ========================================================================= */

static bool lim_validate_cfg(const phon_limiter_cfg_t *cfg)
{
    if (cfg == NULL ||
        !phon_dsp_isfinite_f32(cfg->ceiling_db) ||
        !phon_dsp_isfinite_f32(cfg->release_ms) ||
        !phon_dsp_isfinite_f32(cfg->input_gain_db) ||
        !phon_dsp_isfinite_f32(cfg->output_gain_db)) {
        return false;
    }
    return cfg->ceiling_db >= -60.0f && cfg->ceiling_db <= 0.0f &&
           cfg->release_ms >= 1.0f && cfg->release_ms <= 1500.0f &&
           cfg->input_gain_db >= -50.0f && cfg->input_gain_db <= 20.0f &&
           cfg->output_gain_db >= -50.0f && cfg->output_gain_db <= 20.0f &&
           cfg->lookahead_samples <= PHON_LIM_MAX_LOOKAHEAD;
}

static void lim_update_coeffs(phon_limiter_t *st)
{
    st->ceiling_lin  = phon_dsp_db2mag(st->cfg.ceiling_db);
    st->in_gain_lin  = (st->cfg.input_gain_db == 0.0f)  ? 1.0f : phon_dsp_db2mag(st->cfg.input_gain_db);
    st->out_gain_lin = (st->cfg.output_gain_db == 0.0f) ? 1.0f : phon_dsp_db2mag(st->cfg.output_gain_db);
    const double rel_s = (double)st->cfg.release_ms * 0.001;
    st->rel_alpha = 1.0f - (float)phon_dsp_exp(-1.0 / (rel_s * (double)st->sample_rate_hz));
    if (st->cfg.lookahead_samples > 0u) {
        /* Smooth ramp reaching ~99% of target gain within lookahead window */
        st->atk_alpha = 1.0f - (float)phon_dsp_exp(-4.6 / (double)st->cfg.lookahead_samples);
    } else {
        st->atk_alpha = 1.0f;
    }
}

void phon_limiter_default_cfg(phon_limiter_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->enabled           = true;
    cfg->soft_clip         = true;
    cfg->ceiling_db        = -0.3f;
    cfg->release_ms        = 50.0f;
    cfg->input_gain_db     = 0.0f;
    cfg->output_gain_db    = 0.0f;
    cfg->lookahead_samples = 16u;
}

int phon_limiter_init(phon_limiter_t *st,
                     uint32_t sample_rate_hz,
                     const phon_limiter_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_R2_ERR_ARG;
    }
    phon_limiter_cfg_t def;
    if (cfg == NULL) {
        phon_limiter_default_cfg(&def);
        cfg = &def;
    } else if (!lim_validate_cfg(cfg)) {
        return PHON_R2_ERR_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->sample_rate_hz = sample_rate_hz;
    st->cfg            = *cfg;
    st->gain_cur       = 1.0f;
    lim_update_coeffs(st);
    return 0;
}

int phon_limiter_set_cfg(phon_limiter_t *st, const phon_limiter_cfg_t *cfg)
{
    if (st == NULL || st->sample_rate_hz == 0u || !lim_validate_cfg(cfg)) {
        return PHON_R2_ERR_ARG;
    }
    const bool la_changed = (cfg->lookahead_samples != st->cfg.lookahead_samples);
    st->cfg = *cfg;
    lim_update_coeffs(st);
    if (la_changed) {
        phon_limiter_reset(st);
    }
    return 0;
}

void phon_limiter_reset(phon_limiter_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st->delay_l,   0, sizeof(st->delay_l));
    memset(st->delay_r,   0, sizeof(st->delay_r));
    memset(st->peak_ring, 0, sizeof(st->peak_ring));
    st->gain_cur = 1.0f;
    st->win_peak = 0.0f;
    st->wr_pos   = 0u;
}

float phon_limiter_get_gain_reduction_db(const phon_limiter_t *st)
{
    if (st == NULL || st->gain_cur >= 0.99999f) {
        return 0.0f;
    }
    const float g = (st->gain_cur > 1.0e-6f) ? st->gain_cur : 1.0e-6f;
    return 20.0f * phon_dsp_log10f(g);
}

static float rescan_peak_window(const float ring[PHON_LIM_MAX_LOOKAHEAD],
                                uint8_t wr_pos,
                                uint8_t la)
{
    float pk = 0.0f;
    for (uint8_t k = 0u; k < la; k++) {
        const uint8_t idx = (uint8_t)((wr_pos + PHON_LIM_MAX_LOOKAHEAD - k) &
                                      (PHON_LIM_MAX_LOOKAHEAD - 1u));
        if (ring[idx] > pk) {
            pk = ring[idx];
        }
    }
    return pk;
}

int phon_limiter_process_f32(phon_limiter_t *st,
                            float *pcm_l,
                            float *pcm_r,
                            uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (pcm_l == NULL && pcm_r == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (!st->cfg.enabled) {
        return 0;
    }

    const float   ceil_lin  = st->ceiling_lin;
    const float   in_gain   = st->in_gain_lin;
    const float   out_gain  = st->out_gain_lin;
    const float   knee_lo   = st->cfg.soft_clip ? (ceil_lin * 0.94f) : ceil_lin;
    const float   knee_span = ceil_lin - knee_lo;
    const float   atk_alpha = st->atk_alpha;
    const float   rel_alpha = st->rel_alpha;
    const uint8_t la        = st->cfg.lookahead_samples;
    float         g         = st->gain_cur;
    float         win_pk    = st->win_peak;
    uint8_t       wp        = st->wr_pos;

    for (uint32_t n = 0u; n < frames; n++) {
        const float xl = (pcm_l != NULL) ? (phon_dsp_flush_subnormal_f32(pcm_l[n]) * in_gain) : 0.0f;
        const float xr = (pcm_r != NULL) ? (phon_dsp_flush_subnormal_f32(pcm_r[n]) * in_gain) : 0.0f;
        const float in_pk = phon_dsp_fmaxf(phon_dsp_fabsf(xl), phon_dsp_fabsf(xr));

        float dl = xl;
        float dr = xr;
        float cur_pk;
        if (la > 0u) {
            const uint8_t rp = (uint8_t)((wp + PHON_LIM_MAX_LOOKAHEAD - la) &
                                         (PHON_LIM_MAX_LOOKAHEAD - 1u));
            const float out_pk = st->peak_ring[rp];
            dl = st->delay_l[rp];
            dr = st->delay_r[rp];

            st->delay_l[wp]   = xl;
            st->delay_r[wp]   = xr;
            st->peak_ring[wp] = in_pk;

            if (in_pk >= win_pk) {
                win_pk = in_pk;
            } else if (out_pk >= win_pk) {
                win_pk = rescan_peak_window(st->peak_ring, wp, la);
            }
            cur_pk = phon_dsp_fmaxf(win_pk, out_pk);
            wp = (uint8_t)((wp + 1u) & (PHON_LIM_MAX_LOOKAHEAD - 1u));
        } else {
            win_pk = in_pk;
            cur_pk = in_pk;
        }

        /* Linked stereo gain computer: exact 1.0f below knee_lo, smooth C1 rational
         * soft-knee in [knee_lo .. +inf) when soft_clip is enabled, preserving L/R ratio. */
        float g_tgt = 1.0f;
        if (cur_pk > knee_lo) {
            if (knee_span > 1.0e-6f) {
                const float over = cur_pk - knee_lo;
                const float y_soft = knee_lo + ((knee_span * over) / (knee_span + over));
                g_tgt = y_soft / cur_pk;
            } else {
                g_tgt = ceil_lin / cur_pk;
            }
        }
        if (g_tgt < g) {
            g += atk_alpha * (g_tgt - g);
        } else {
            g += rel_alpha * (g_tgt - g);
        }

        /* Exact brickwall safety guard on the exiting delayed sample */
        const float d_pk  = phon_dsp_fmaxf(phon_dsp_fabsf(dl), phon_dsp_fabsf(dr));
        const float g_cap = ceil_lin / phon_dsp_fmaxf(d_pk, ceil_lin);
        if (g > g_cap) {
            g = g_cap;
        }

        const float g_out = g * out_gain;
        const float out_lim = ceil_lin * out_gain;
        if (pcm_l != NULL) { pcm_l[n] = phon_dsp_clampf(dl * g_out, -out_lim, out_lim); }
        if (pcm_r != NULL) { pcm_r[n] = phon_dsp_clampf(dr * g_out, -out_lim, out_lim); }
    }

    st->gain_cur = g;
    st->win_peak = win_pk;
    st->wr_pos   = wp;
    return 0;
}

int phon_limiter_process_i16_io(phon_limiter_t *st,
                               const int16_t *in_interleaved,
                               int16_t *out_interleaved,
                               uint32_t frames,
                               uint8_t channels)
{
    if (st == NULL || in_interleaved == NULL || out_interleaved == NULL ||
        channels < 1u || channels > 2u) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (!st->cfg.enabled) {
        if (in_interleaved != out_interleaved) {
            memcpy(out_interleaved, in_interleaved,
                   (size_t)frames * (size_t)channels * sizeof(int16_t));
        }
        return 0;
    }

    /* Small chunked conversion keeps stack frame < 280 B */
    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (channels == 1u) {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[off + i] * (1.0f / 32768.0f);
            }
            const int rc = phon_limiter_process_f32(st, bl, NULL, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[off + i] = f32_to_i16(bl[i]);
            }
        } else {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[(2u * (off + i))]      * (1.0f / 32768.0f);
                br[i] = (float)in_interleaved[(2u * (off + i)) + 1u] * (1.0f / 32768.0f);
            }
            const int rc = phon_limiter_process_f32(st, bl, br, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[(2u * (off + i))]      = f32_to_i16(bl[i]);
                out_interleaved[(2u * (off + i)) + 1u] = f32_to_i16(br[i]);
            }
        }
        off += n;
    }
    return 0;
}

int phon_limiter_process_i16(phon_limiter_t *st,
                            int16_t *pcm_interleaved,
                            uint32_t frames,
                            uint8_t channels)
{
    return phon_limiter_process_i16_io(st, pcm_interleaved, pcm_interleaved, frames, channels);
}

int phon_limiter_process_q23(phon_limiter_t *st,
                            const int32_t *in_interleaved,
                            int32_t *out_interleaved,
                            uint32_t frames,
                            uint8_t channels,
                            uint8_t qval)
{
    if (st == NULL || in_interleaved == NULL || out_interleaved == NULL ||
        channels < 1u || channels > 2u) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (!st->cfg.enabled) {
        if (in_interleaved != out_interleaved) {
            memcpy(out_interleaved, in_interleaved,
                   (size_t)frames * (size_t)channels * sizeof(int32_t));
        }
        return 0;
    }

    const uint8_t q = (qval >= 15u && qval <= 23u) ? qval : 23u;
    const float inv_scale = 1.0f / (float)(1u << q);

    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (channels == 1u) {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[off + i] * inv_scale;
            }
            const int rc = phon_limiter_process_f32(st, bl, NULL, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[off + i] = f32_to_qval(bl[i], q);
            }
        } else {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[(2u * (off + i))]      * inv_scale;
                br[i] = (float)in_interleaved[(2u * (off + i)) + 1u] * inv_scale;
            }
            const int rc = phon_limiter_process_f32(st, bl, br, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[(2u * (off + i))]      = f32_to_qval(bl[i], q);
                out_interleaved[(2u * (off + i)) + 1u] = f32_to_qval(br[i], q);
            }
        }
        off += n;
    }
    return 0;
}

int phon_limiter_process_mixed(phon_limiter_t *st,
                              const void *in_interleaved,
                              void *out_interleaved,
                              uint32_t frames,
                              uint8_t channels,
                              bool in_is_32bit,
                              bool out_is_32bit,
                              uint8_t qval)
{
    if (st == NULL || in_interleaved == NULL || out_interleaved == NULL ||
        channels < 1u || channels > 2u) {
        return PHON_R2_ERR_ARG;
    }
    if (!in_is_32bit && !out_is_32bit) {
        return phon_limiter_process_i16_io(st, (const int16_t *)in_interleaved,
                                          (int16_t *)out_interleaved, frames, channels);
    }
    if (in_is_32bit && out_is_32bit) {
        return phon_limiter_process_q23(st, (const int32_t *)in_interleaved,
                                       (int32_t *)out_interleaved, frames, channels, qval);
    }
    if (frames == 0u) {
        return 0;
    }

    const uint8_t q = (qval >= 15u && qval <= 23u) ? qval : 23u;
    const float inv_in = in_is_32bit ? (1.0f / (float)(1u << q)) : (1.0f / 32768.0f);
    const int32_t *in32 = (const int32_t *)in_interleaved;
    const int16_t *in16 = (const int16_t *)in_interleaved;
    int32_t *out32 = (int32_t *)out_interleaved;
    int16_t *out16 = (int16_t *)out_interleaved;

    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (channels == 1u) {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (in_is_32bit ? (float)in32[off + i] : (float)in16[off + i]) * inv_in;
            }
            if (st->cfg.enabled) {
                const int rc = phon_limiter_process_f32(st, bl, NULL, n);
                if (rc != 0) { return rc; }
            }
            for (uint32_t i = 0u; i < n; i++) {
                if (out_is_32bit) { out32[off + i] = f32_to_qval(bl[i], q); }
                else              { out16[off + i] = f32_to_i16(bl[i]); }
            }
        } else {
            for (uint32_t i = 0u; i < n; i++) {
                const uint32_t idx = 2u * (off + i);
                bl[i] = (in_is_32bit ? (float)in32[idx]      : (float)in16[idx])      * inv_in;
                br[i] = (in_is_32bit ? (float)in32[idx + 1u] : (float)in16[idx + 1u]) * inv_in;
            }
            if (st->cfg.enabled) {
                const int rc = phon_limiter_process_f32(st, bl, br, n);
                if (rc != 0) { return rc; }
            }
            for (uint32_t i = 0u; i < n; i++) {
                const uint32_t idx = 2u * (off + i);
                if (out_is_32bit) {
                    out32[idx]      = f32_to_qval(bl[i], q);
                    out32[idx + 1u] = f32_to_qval(br[i], q);
                } else {
                    out16[idx]      = f32_to_i16(bl[i]);
                    out16[idx + 1u] = f32_to_i16(br[i]);
                }
            }
        }
        off += n;
    }
    return 0;
}

/* =========================================================================
 * 2. Audio Packet Loss Concealment (Pitch-Synchronous Fade + OLA Recovery)
 * ========================================================================= */

static bool plc_validate_cfg(const phon_plc_cfg_t *cfg)
{
    if (cfg == NULL ||
        (cfg->channels != 1u && cfg->channels != 2u) ||
        !phon_dsp_isfinite_f32(cfg->decay_ms) ||
        cfg->decay_ms < 10.0f || cfg->decay_ms > 250.0f ||
        cfg->max_conceal_ms < 20u || cfg->max_conceal_ms > 500u) {
        return false;
    }
    return true;
}

void phon_plc_default_cfg(phon_plc_cfg_t *cfg, uint8_t channels)
{
    if (cfg == NULL) {
        return;
    }
    cfg->channels       = (channels == 1u) ? 1u : 2u;
    cfg->decay_ms       = 45.0f;
    cfg->max_conceal_ms = 120u;
}

int phon_plc_init(phon_plc_t *st,
                 uint32_t sample_rate_hz,
                 const phon_plc_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 96000u) {
        return PHON_R2_ERR_ARG;
    }
    phon_plc_cfg_t def;
    if (cfg == NULL) {
        phon_plc_default_cfg(&def, 2u);
        cfg = &def;
    } else if (!plc_validate_cfg(cfg)) {
        return PHON_R2_ERR_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->sample_rate_hz      = sample_rate_hz;
    st->cfg                 = *cfg;
    const double decay_s    = (double)cfg->decay_ms * 0.001;
    st->decay_per_sample    = (float)phon_dsp_exp(-1.0 / (decay_s * (double)sample_rate_hz));
    st->max_conceal_samples = (uint32_t)(((uint64_t)sample_rate_hz * cfg->max_conceal_ms) / 1000u);
    /* ~1 ms recovery crossfade, clamped to [16, PHON_PLC_XFADE_MAX] */
    uint32_t xf = sample_rate_hz / 1000u;
    if (xf < 16u)               { xf = 16u; }
    if (xf > PHON_PLC_XFADE_MAX) { xf = PHON_PLC_XFADE_MAX; }
    st->xfade_len = (uint8_t)xf;
    st->xfade_pos = (uint8_t)xf;
    st->atten     = 1.0f;
    return 0;
}

void phon_plc_reset(phon_plc_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st->hist,   0, sizeof(st->hist));
    memset(st->tail_l, 0, sizeof(st->tail_l));
    memset(st->tail_r, 0, sizeof(st->tail_r));
    st->lost_samples = 0u;
    st->hist_filled  = 0u;
    st->pitch_period = 0u;
    st->read_offset  = 0u;
    st->xfade_pos    = st->xfade_len;
    st->in_loss      = false;
    st->atten        = 1.0f;
}

static void push_history(float hist[PHON_PLC_HIST_LEN],
                         const float *src,
                         uint32_t frames)
{
    if (frames >= PHON_PLC_HIST_LEN) {
        memcpy(hist, &src[frames - PHON_PLC_HIST_LEN], sizeof(float) * PHON_PLC_HIST_LEN);
        return;
    }
    const uint32_t keep = PHON_PLC_HIST_LEN - frames;
    memmove(&hist[0], &hist[frames], sizeof(float) * keep);
    memcpy(&hist[keep], src, sizeof(float) * frames);
}

static PHON_R2_NOINLINE uint16_t estimate_pitch_period(const phon_plc_t *st)
{
    /* Search fundamental period in [fs/400 .. min(fs/80, avail - win)] via normalized correlation */
    const uint32_t avail = (st->hist_filled <= PHON_PLC_HIST_LEN) ? (uint32_t)st->hist_filled : PHON_PLC_HIST_LEN;
    uint32_t lag_min = st->sample_rate_hz / 400u;
    uint32_t lag_max = st->sample_rate_hz / 80u;
    uint32_t win     = lag_max;
    if (win > 128u) { win = 128u; }
    if (win < 32u)  { win = 32u; }
    if (avail <= 32u) { return 0u; }
    if (win > (avail / 2u)) { win = avail / 2u; }
    if (lag_max > (avail - win)) { lag_max = avail - win; }
    if (lag_min < 16u) { lag_min = 16u; }
    if (lag_min > (lag_max / 2u)) { lag_min = lag_max / 2u; }
    if (lag_min < 8u) { lag_min = 8u; }
    if (lag_max <= lag_min) {
        return (uint16_t)lag_min;
    }

    const uint32_t step = (st->sample_rate_hz >= 32000u) ? 2u : 1u;
    uint8_t ref_ch = 0u;
    float ref_e = 0.0f;
    const float *ref = &st->hist[0][PHON_PLC_HIST_LEN - win];
    for (uint32_t i = 0u; i < win; i += step) {
        ref_e += ref[i] * ref[i];
    }
    if (st->cfg.channels == 2u) {
        const float *ref_r = &st->hist[1][PHON_PLC_HIST_LEN - win];
        float ref_er = 0.0f;
        for (uint32_t i = 0u; i < win; i += step) {
            ref_er += ref_r[i] * ref_r[i];
        }
        if (ref_er > ref_e) {
            ref_ch = 1u;
            ref = ref_r;
            ref_e = ref_er;
        }
    }
    if (ref_e < 1.0e-8f) {
        return (uint16_t)((lag_min + lag_max) / 2u);
    }

    float    best_score = -1.0f;
    uint32_t best_lag   = (lag_min + lag_max) / 2u;

    for (uint32_t lag = lag_min; lag <= lag_max; lag += step) {
        const float *cand = &st->hist[ref_ch][PHON_PLC_HIST_LEN - win - lag];
        float dot = 0.0f;
        float ce  = 0.0f;
        for (uint32_t i = 0u; i < win; i += step) {
            const float a = ref[i];
            const float b = cand[i];
            dot += a * b;
            ce  += b * b;
        }
        if (ce > 1.0e-8f && dot > 0.0f) {
            const float score = (dot * dot) / ((ref_e * ce) + 1.0e-20f);
            if (score > best_score) {
                best_score = score;
                best_lag   = lag;
            }
        }
    }
    return (uint16_t)best_lag;
}

static void generate_plc_samples(const phon_plc_t *st,
                                 uint16_t *io_read_off,
                                 float *io_atten,
                                 uint32_t *io_lost_samples,
                                 float *out_l,
                                 float *out_r,
                                 uint32_t count)
{
    const uint16_t p      = st->pitch_period;
    const uint16_t p_base = (uint16_t)(PHON_PLC_HIST_LEN - p);
    const float    decay  = st->decay_per_sample;
    const uint32_t max_ls = st->max_conceal_samples;

    uint16_t ro = *io_read_off;
    float    at = *io_atten;
    uint32_t ls = *io_lost_samples;

    for (uint32_t n = 0u; n < count; n++) {
        if (ls >= max_ls || at < 1.0e-4f || p == 0u) {
            at = 0.0f;
            if (out_l != NULL) { out_l[n] = 0.0f; }
            if (out_r != NULL) { out_r[n] = 0.0f; }
        } else {
            const uint16_t idx = (uint16_t)(p_base + ro);
            if (out_l != NULL) { out_l[n] = st->hist[0][idx] * at; }
            if (out_r != NULL) { out_r[n] = st->hist[1][idx] * at; }
            ro++;
            if (ro >= p) {
                ro = 0u;
            }
            at *= decay;
        }
        ls++;
    }

    *io_read_off     = ro;
    *io_atten        = at;
    *io_lost_samples = ls;
}

int phon_plc_good_frame_f32(phon_plc_t *st,
                           float *pcm_l,
                           float *pcm_r,
                           uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u || pcm_l == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (st->cfg.channels == 2u && pcm_r == NULL) {
        return PHON_R2_ERR_ARG;
    }

    /* Click-free raised-cosine OLA crossfade when recovering from packet loss */
    if (st->in_loss) {
        st->in_loss      = false;
        st->lost_samples = 0u;
        st->atten        = 1.0f;
        st->xfade_pos    = 0u;
    }
    if (st->xfade_pos < st->xfade_len) {
        const uint32_t rem = (uint32_t)(st->xfade_len - st->xfade_pos);
        const uint32_t xf  = (frames < rem) ? frames : rem;
        const float inv_xf = PHON_DSP_PI_F / (float)(st->xfade_len + 1u);
        for (uint32_t n = 0u; n < xf; n++) {
            const uint32_t k = (uint32_t)st->xfade_pos + n;
            float c = 1.0f;
            phon_dsp_sin_cosf((float)(k + 1u) * inv_xf, NULL, &c);
            const float w_good = 0.5f - (0.5f * c);
            const float w_plc  = 1.0f - w_good;
            pcm_l[n] = (w_plc * st->tail_l[k]) + (w_good * pcm_l[n]);
            if (st->cfg.channels == 2u) {
                pcm_r[n] = (w_plc * st->tail_r[k]) + (w_good * pcm_r[n]);
            }
        }
        st->xfade_pos = (uint8_t)(st->xfade_pos + xf);
    }

    push_history(st->hist[0], pcm_l, frames);
    if (st->cfg.channels == 2u) {
        push_history(st->hist[1], pcm_r, frames);
    }
    const uint32_t next_fill = (uint32_t)st->hist_filled + frames;
    st->hist_filled = (next_fill > PHON_PLC_HIST_LEN) ? (uint16_t)PHON_PLC_HIST_LEN
                                                     : (uint16_t)next_fill;
    return 0;
}

int phon_plc_conceal_frame_f32(phon_plc_t *st,
                              float *out_l,
                              float *out_r,
                              uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u || out_l == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (st->cfg.channels == 2u && out_r == NULL) {
        return PHON_R2_ERR_ARG;
    }

    if (!st->in_loss) {
        st->in_loss      = true;
        st->lost_samples = 0u;
        st->atten        = 1.0f;
        st->read_offset  = 0u;
        st->pitch_period = (st->hist_filled >= 32u) ? estimate_pitch_period(st) : 0u;
    }

    float *r_dst = (st->cfg.channels == 2u) ? out_r : NULL;
    generate_plc_samples(st, &st->read_offset, &st->atten, &st->lost_samples,
                         out_l, r_dst, frames);

    /* Pre-render smooth OLA tail for click-free join when next good frame arrives */
    uint16_t tail_ro = st->read_offset;
    float    tail_at = st->atten;
    uint32_t tail_ls = st->lost_samples;
    generate_plc_samples(st, &tail_ro, &tail_at, &tail_ls,
                         st->tail_l, (st->cfg.channels == 2u) ? st->tail_r : NULL,
                         st->xfade_len);
    return 0;
}

static void push_history_i16(phon_plc_t *st, const int16_t *in_interleaved, uint32_t frames)
{
    const uint8_t chs = st->cfg.channels;
    const uint32_t take = (frames > PHON_PLC_HIST_LEN) ? PHON_PLC_HIST_LEN : frames;
    const uint32_t start = frames - take;
    const uint32_t keep = PHON_PLC_HIST_LEN - take;
    const float scale = 1.0f / 32768.0f;
    for (uint8_t ch = 0u; ch < chs; ch++) {
        if (keep > 0u) {
            memmove(&st->hist[ch][0], &st->hist[ch][take], sizeof(float) * keep);
        }
        for (uint32_t i = 0u; i < take; i++) {
            st->hist[ch][keep + i] = (float)in_interleaved[((start + i) * chs) + ch] * scale;
        }
    }
    const uint32_t next_fill = (uint32_t)st->hist_filled + frames;
    st->hist_filled = (next_fill > PHON_PLC_HIST_LEN) ? (uint16_t)PHON_PLC_HIST_LEN
                                                     : (uint16_t)next_fill;
}

static void push_history_q23(phon_plc_t *st, const int32_t *in_interleaved, uint32_t frames, float inv_scale)
{
    const uint8_t chs = st->cfg.channels;
    const uint32_t take = (frames > PHON_PLC_HIST_LEN) ? PHON_PLC_HIST_LEN : frames;
    const uint32_t start = frames - take;
    const uint32_t keep = PHON_PLC_HIST_LEN - take;
    for (uint8_t ch = 0u; ch < chs; ch++) {
        if (keep > 0u) {
            memmove(&st->hist[ch][0], &st->hist[ch][take], sizeof(float) * keep);
        }
        for (uint32_t i = 0u; i < take; i++) {
            st->hist[ch][keep + i] = (float)in_interleaved[((start + i) * chs) + ch] * inv_scale;
        }
    }
    const uint32_t next_fill = (uint32_t)st->hist_filled + frames;
    st->hist_filled = (next_fill > PHON_PLC_HIST_LEN) ? (uint16_t)PHON_PLC_HIST_LEN
                                                     : (uint16_t)next_fill;
}

int phon_plc_good_frame_i16_io(phon_plc_t *st,
                              const int16_t *in_interleaved,
                              int16_t *out_interleaved,
                              uint32_t frames)
{
    if (st == NULL || in_interleaved == NULL || out_interleaved == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (st->sample_rate_hz == 0u) {
        return PHON_R2_ERR_ARG;
    }
    const bool passthrough = (!st->in_loss && st->xfade_pos >= st->xfade_len);
    if (passthrough && in_interleaved != out_interleaved) {
        memcpy(out_interleaved, in_interleaved,
               (size_t)frames * (size_t)st->cfg.channels * sizeof(int16_t));
    }
    if (passthrough) {
        push_history_i16(st, in_interleaved, frames);
        return 0;
    }
    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (st->cfg.channels == 1u) {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[off + i] * (1.0f / 32768.0f);
            }
            const int rc = phon_plc_good_frame_f32(st, bl, NULL, n);
            if (rc != 0) { return rc; }
            if (!passthrough) {
                for (uint32_t i = 0u; i < n; i++) {
                    out_interleaved[off + i] = f32_to_i16(bl[i]);
                }
            }
        } else {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[(2u * (off + i))]      * (1.0f / 32768.0f);
                br[i] = (float)in_interleaved[(2u * (off + i)) + 1u] * (1.0f / 32768.0f);
            }
            const int rc = phon_plc_good_frame_f32(st, bl, br, n);
            if (rc != 0) { return rc; }
            if (!passthrough) {
                for (uint32_t i = 0u; i < n; i++) {
                    out_interleaved[(2u * (off + i))]      = f32_to_i16(bl[i]);
                    out_interleaved[(2u * (off + i)) + 1u] = f32_to_i16(br[i]);
                }
            }
        }
        off += n;
    }
    return 0;
}

int phon_plc_good_frame_i16(phon_plc_t *st,
                           int16_t *pcm_interleaved,
                           uint32_t frames)
{
    return phon_plc_good_frame_i16_io(st, pcm_interleaved, pcm_interleaved, frames);
}

int phon_plc_conceal_frame_i16(phon_plc_t *st,
                              int16_t *out_interleaved,
                              uint32_t frames)
{
    if (st == NULL || out_interleaved == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (st->cfg.channels == 1u) {
            const int rc = phon_plc_conceal_frame_f32(st, bl, NULL, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[off + i] = f32_to_i16(bl[i]);
            }
        } else {
            const int rc = phon_plc_conceal_frame_f32(st, bl, br, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[(2u * (off + i))]      = f32_to_i16(bl[i]);
                out_interleaved[(2u * (off + i)) + 1u] = f32_to_i16(br[i]);
            }
        }
        off += n;
    }
    return 0;
}

int phon_plc_good_frame_q23(phon_plc_t *st,
                           const int32_t *in_interleaved,
                           int32_t *out_interleaved,
                           uint32_t frames,
                           uint8_t qval)
{
    if (st == NULL || in_interleaved == NULL || out_interleaved == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (st->sample_rate_hz == 0u) {
        return PHON_R2_ERR_ARG;
    }
    const uint8_t q = (qval >= 15u && qval <= 23u) ? qval : 23u;
    const float inv_scale = 1.0f / (float)(1u << q);
    const bool passthrough = (!st->in_loss && st->xfade_pos >= st->xfade_len);
    if (passthrough && in_interleaved != out_interleaved) {
        memcpy(out_interleaved, in_interleaved,
               (size_t)frames * (size_t)st->cfg.channels * sizeof(int32_t));
    }
    if (passthrough) {
        push_history_q23(st, in_interleaved, frames, inv_scale);
        return 0;
    }

    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (st->cfg.channels == 1u) {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[off + i] * inv_scale;
            }
            const int rc = phon_plc_good_frame_f32(st, bl, NULL, n);
            if (rc != 0) { return rc; }
            if (!passthrough) {
                for (uint32_t i = 0u; i < n; i++) {
                    out_interleaved[off + i] = f32_to_qval(bl[i], q);
                }
            }
        } else {
            for (uint32_t i = 0u; i < n; i++) {
                bl[i] = (float)in_interleaved[(2u * (off + i))]      * inv_scale;
                br[i] = (float)in_interleaved[(2u * (off + i)) + 1u] * inv_scale;
            }
            const int rc = phon_plc_good_frame_f32(st, bl, br, n);
            if (rc != 0) { return rc; }
            if (!passthrough) {
                for (uint32_t i = 0u; i < n; i++) {
                    out_interleaved[(2u * (off + i))]      = f32_to_qval(bl[i], q);
                    out_interleaved[(2u * (off + i)) + 1u] = f32_to_qval(br[i], q);
                }
            }
        }
        off += n;
    }
    return 0;
}

int phon_plc_conceal_frame_q23(phon_plc_t *st,
                              int32_t *out_interleaved,
                              uint32_t frames,
                              uint8_t qval)
{
    if (st == NULL || out_interleaved == NULL) {
        return PHON_R2_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    const uint8_t q = (qval >= 15u && qval <= 23u) ? qval : 23u;

    enum { CHUNK = 16u };
    float bl[CHUNK];
    float br[CHUNK];
    uint32_t off = 0u;
    while (off < frames) {
        const uint32_t n = ((frames - off) < CHUNK) ? (frames - off) : CHUNK;
        if (st->cfg.channels == 1u) {
            const int rc = phon_plc_conceal_frame_f32(st, bl, NULL, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[off + i] = f32_to_qval(bl[i], q);
            }
        } else {
            const int rc = phon_plc_conceal_frame_f32(st, bl, br, n);
            if (rc != 0) { return rc; }
            for (uint32_t i = 0u; i < n; i++) {
                out_interleaved[(2u * (off + i))]      = f32_to_qval(bl[i], q);
                out_interleaved[(2u * (off + i)) + 1u] = f32_to_qval(br[i], q);
            }
        }
        off += n;
    }
    return 0;
}

bool phon_plc_is_in_loss(const phon_plc_t *st)
{
    return (st != NULL) && st->in_loss;
}

uint16_t phon_plc_get_pitch_period(const phon_plc_t *st)
{
    return (st != NULL) ? st->pitch_period : 0u;
}
