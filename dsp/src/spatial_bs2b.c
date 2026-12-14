/*
 * BS2B Crossfeed + Mid/Side Stereo Widener with Clipping Protection
 */

#include "phon/dsp/spatial_bs2b.h"
#include "dsp_math.h"
#include "phon/dsp/biquad_sos.h"

#define PHON_SPATIAL_LIM_THRESH 0.945f

static bool validate_cfg(const phon_spatial_cfg_t *cfg)
{
    if (cfg == NULL ||
        (unsigned)cfg->preset > (unsigned)PHON_BS2B_CUSTOM ||
        !phon_dsp_isfinite_f32(cfg->ms_width) ||
        cfg->ms_width < 0.0f || cfg->ms_width > 2.0f) {
        return false;
    }
    if (cfg->preset == PHON_BS2B_CUSTOM) {
        if (!phon_dsp_isfinite_f32(cfg->custom_fcut_hz) ||
            !phon_dsp_isfinite_f32(cfg->custom_feed_db) ||
            cfg->custom_fcut_hz < 300.0f || cfg->custom_fcut_hz > 2000.0f ||
            cfg->custom_feed_db < 1.0f || cfg->custom_feed_db > 15.0f) {
            return false;
        }
    }
    return true;
}

static void update_coeffs(phon_spatial_bs2b_t *st)
{
    float fcut = 0.0f;
    float feed = 0.0f;

    switch (st->cfg.preset) {
    case PHON_BS2B_DEFAULT_700: fcut = 700.0f; feed = 4.5f; break;
    case PHON_BS2B_CMOY:    fcut = 700.0f; feed = 6.0f; break;
    case PHON_BS2B_JMEIER:  fcut = 650.0f; feed = 9.5f; break;
    case PHON_BS2B_CUSTOM:
        fcut = st->cfg.custom_fcut_hz;
        feed = st->cfg.custom_feed_db;
        break;
    case PHON_BS2B_OFF:
    default:
        st->active_fcut_hz = 0.0f;
        st->active_feed_db = 0.0f;
        st->bs2b_b0        = 0.0f;
        st->bs2b_a1        = 0.0f;
        st->bs2b_k         = 0.0f;
        return;
    }

    const float nyq_lim = 0.40f * (float)st->sample_rate_hz;
    if (fcut > nyq_lim) {
        fcut = nyq_lim;
    }

    st->active_fcut_hz = fcut;
    st->active_feed_db = feed;

    /* Complementary 1st-order bilinear LPF on (R - L) */
    double s = 0.0, c = 1.0;
    phon_dsp_sin_cos((PHON_DSP_PI_D * (double)fcut) / (double)st->sample_rate_hz, &s, &c);
    const double w0      = (c > 1.0e-9) ? (s / (c + 1.0e-18)) : 1.0;
    const double inv_den = 1.0 / (1.0 + w0);
    st->bs2b_b0 = (float)(w0 * inv_den);
    st->bs2b_a1 = (float)((1.0 - w0) * inv_den);

    const double r = phon_dsp_pow10(-(double)feed / 20.0);
    st->bs2b_k = (float)(r / (1.0 + r));
}

void phon_spatial_default_cfg(phon_spatial_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->enabled        = true;
    cfg->preset         = PHON_BS2B_DEFAULT_700;
    cfg->custom_fcut_hz = 700.0f;
    cfg->custom_feed_db = 4.5f;
    cfg->ms_width       = 1.0f;
    cfg->clip_protect   = true;
}

int phon_spatial_init(phon_spatial_bs2b_t *st,
                     uint32_t sample_rate_hz,
                     const phon_spatial_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_SPATIAL_ERR_ARG;
    }
    phon_spatial_cfg_t def;
    if (cfg == NULL) {
        phon_spatial_default_cfg(&def);
        cfg = &def;
    } else if (!validate_cfg(cfg)) {
        return PHON_SPATIAL_ERR_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->sample_rate_hz = sample_rate_hz;
    st->cfg            = *cfg;
    st->lim_gain       = 1.0f;
    /* ~150 ms butter-smooth limiter release (prevents inter-cycle pumping) */
    st->lim_rel_alpha  = 1.0f - (float)phon_dsp_exp(-1.0 / (0.150 * (double)sample_rate_hz));
    update_coeffs(st);
    return 0;
}

int phon_spatial_set_cfg(phon_spatial_bs2b_t *st, const phon_spatial_cfg_t *cfg)
{
    if (st == NULL || st->sample_rate_hz == 0u || !validate_cfg(cfg)) {
        return PHON_SPATIAL_ERR_ARG;
    }
    st->cfg = *cfg;
    update_coeffs(st);
    return 0;
}

int phon_spatial_set_preset(phon_spatial_bs2b_t *st, phon_bs2b_preset_t preset)
{
    if (st == NULL || st->sample_rate_hz == 0u ||
        (unsigned)preset > (unsigned)PHON_BS2B_CUSTOM) {
        return PHON_SPATIAL_ERR_ARG;
    }
    phon_spatial_cfg_t next = st->cfg;
    next.preset = preset;
    return phon_spatial_set_cfg(st, &next);
}

int phon_spatial_set_width(phon_spatial_bs2b_t *st, float width)
{
    if (st == NULL || st->sample_rate_hz == 0u ||
        !phon_dsp_isfinite_f32(width) || width < 0.0f || width > 2.0f) {
        return PHON_SPATIAL_ERR_ARG;
    }
    st->cfg.ms_width = width;
    return 0;
}

void phon_spatial_reset(phon_spatial_bs2b_t *st)
{
    if (st == NULL) {
        return;
    }
    st->diff_x1  = 0.0f;
    st->diff_y1  = 0.0f;
    st->lim_gain = 1.0f;
}

int phon_spatial_process_f32(phon_spatial_bs2b_t *st,
                            float *pcm_l,
                            float *pcm_r,
                            uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_SPATIAL_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (pcm_l == NULL || pcm_r == NULL) {
        return PHON_SPATIAL_ERR_ARG;
    }
    if (!st->cfg.enabled) {
        return 0;
    }

    const bool  do_bs2b   = (st->cfg.preset != PHON_BS2B_OFF && st->bs2b_k > 0.0f);
    const bool  do_width  = (phon_dsp_fabsf(st->cfg.ms_width - 1.0f) > 1.0e-6f);
    const bool  do_lim    = st->cfg.clip_protect;

    if (!do_bs2b && !do_width) {
        return 0;
    }

    const float b0        = st->bs2b_b0;
    const float a1        = st->bs2b_a1;
    const float k         = st->bs2b_k;
    const float width     = st->cfg.ms_width;
    const float w_norm    = (width > 1.0f) ? phon_dsp_rcpf_pos(0.5f + (0.5f * width)) : 1.0f;
    const float mid_g     = 0.5f * w_norm;
    const float side_g    = 0.5f * width * w_norm;
    const float rel_alpha = st->lim_rel_alpha;
    const float atk_alpha = phon_dsp_fminf(0.30f, 1800.0f * rel_alpha); /* smooth click-free attack */
    float x1              = st->diff_x1;
    float y1              = st->diff_y1;
    float lim_g           = st->lim_gain;

    for (uint32_t n = 0u; n < frames; n++) {
        float l = pcm_l[n];
        float r = pcm_r[n];

        if (do_bs2b) {
            const float diff = r - l;
            const float lp   = (b0 * (diff + x1)) + (a1 * y1);
            x1 = diff;
            y1 = lp;
            const float cf = k * lp;
            l += cf;
            r -= cf;
        }

        if (do_width) {
            const float mid  = mid_g * (l + r);
            const float side = side_g * (l - r);
            l = mid + side;
            r = mid - side;
        }

        if (do_lim) {
            const float pk = phon_dsp_fmaxf(phon_dsp_fabsf(l), phon_dsp_fabsf(r));
            /* 100% fdiv-free stereo-linked smooth limiter (1 ms attack, 30 ms release) */
            const float safe_pk = phon_dsp_fmaxf(pk, PHON_SPATIAL_LIM_THRESH);
            const float g_des   = phon_dsp_fminf(
                1.0f,
                (PHON_SPATIAL_LIM_THRESH * phon_dsp_rcpf_pos(safe_pk)) + 4.0e-6f);
            if (g_des < lim_g) {
                lim_g += atk_alpha * (g_des - lim_g);
            } else {
                lim_g += rel_alpha * (g_des - lim_g);
            }
            l *= lim_g;
            r *= lim_g;
        }

        pcm_l[n] = l;
        pcm_r[n] = r;
    }

    st->diff_x1  = phon_dsp_flush_subnormal_f32(x1);
    st->diff_y1  = phon_dsp_flush_subnormal_f32(y1);
    st->lim_gain = phon_dsp_flush_subnormal_f32(lim_g);
    return 0;
}
