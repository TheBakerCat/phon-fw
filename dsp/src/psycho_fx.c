/*
 * Psychoacoustic Coloration Modules: Warm Tube & Psycho-Bass
 */

#include "phon/dsp/psycho_fx.h"
#include "phon/dsp/biquad_sos.h"
#include "dsp_math.h"

/* Zero-division C1-smooth wide-knee cubic soft clipper on [-2.0, 2.0]: f(u) = u - (1/12)*u^3 */
PHON_DSP_ALWAYS_INLINE float soft_clip_cubic_f32(float u)
{
    if (u >= 2.0f)  { return  1.3333334f; }
    if (u <= -2.0f) { return -1.3333334f; }
    return u - (0.083333336f * u * u * u);
}

/* =========================================================================
 * 1. Warm Tube (Soft Asymmetric Even-Harmonic Saturation)
 * ========================================================================= */

static bool tube_validate_cfg(const phon_tube_cfg_t *cfg)
{
    if (cfg == NULL ||
        !phon_dsp_isfinite_f32(cfg->drive) ||
        !phon_dsp_isfinite_f32(cfg->warmth) ||
        !phon_dsp_isfinite_f32(cfg->blend)) {
        return false;
    }
    return cfg->drive >= 0.0f && cfg->drive <= 1.0f &&
           cfg->warmth >= 0.0f && cfg->warmth <= 1.0f &&
           cfg->blend >= 0.0f && cfg->blend <= 1.0f;
}

static void tube_update_coeffs(phon_tube_warmth_t *st)
{
    st->k_drive = 1.0f + (0.45f * st->cfg.drive);
    st->c2_asym = 0.36f * st->cfg.warmth * (0.25f + (0.75f * st->cfg.drive));
    const float tk   = soft_clip_cubic_f32(st->k_drive);
    const float trim = 1.0f / (1.0f + (0.35f * st->cfg.drive));
    st->inv_norm     = ((tk > 1.0e-5f) ? (1.0f / (tk + 1.0e-12f)) : 1.0f) * trim;

    /* 10 Hz DC blocker */
    const double dc_r = phon_dsp_exp((-2.0 * PHON_DSP_PI_D * 10.0) /
                                    (double)st->sample_rate_hz);
    st->dc_r = phon_dsp_clampf((float)dc_r, 0.90f, 0.9999f);

    /* Gentle 14 kHz 1-pole warmth / anti-harshness filter */
    const double lp_fc = phon_dsp_fminf(14000.0f, 0.40f * (float)st->sample_rate_hz);
    const double lp_a  = 1.0 - phon_dsp_exp((-2.0 * PHON_DSP_PI_D * lp_fc) /
                                           (double)st->sample_rate_hz);
    st->lp_alpha = phon_dsp_clampf((float)lp_a, 0.05f, 1.0f);
}

void phon_tube_default_cfg(phon_tube_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->enabled = true;
    cfg->drive   = 0.45f;
    cfg->warmth  = 0.60f;
    cfg->blend   = 0.50f;
}

int phon_tube_init(phon_tube_warmth_t *st,
                  uint32_t sample_rate_hz,
                  const phon_tube_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    phon_tube_cfg_t def;
    if (cfg == NULL) {
        phon_tube_default_cfg(&def);
        cfg = &def;
    } else if (!tube_validate_cfg(cfg)) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    memset(st, 0, sizeof(*st));
    st->sample_rate_hz = sample_rate_hz;
    st->cfg            = *cfg;
    tube_update_coeffs(st);
    return 0;
}

int phon_tube_set_cfg(phon_tube_warmth_t *st, const phon_tube_cfg_t *cfg)
{
    if (st == NULL || st->sample_rate_hz == 0u || !tube_validate_cfg(cfg)) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    st->cfg = *cfg;
    tube_update_coeffs(st);
    return 0;
}

void phon_tube_reset(phon_tube_warmth_t *st)
{
    if (st == NULL) {
        return;
    }
    st->dc_x1_l = 0.0f; st->dc_y1_l = 0.0f;
    st->dc_x1_r = 0.0f; st->dc_y1_r = 0.0f;
    st->lp_y1_l = 0.0f; st->lp_y1_r = 0.0f;
}

PHON_DSP_ALWAYS_INLINE float tube_step_sample(float dry, float k, float c2, float inv_norm,
                                             float dc_r, float lp_a, float blend,
                                             float *dc_x1, float *dc_y1, float *lp_y1)
{
    /* Zero-division asymmetric polynomial waveshaper: soft_clip(k*(x + c2*x^2)) */
    const float u    = k * (dry + (c2 * dry * dry));
    const float sat  = soft_clip_cubic_f32(u) * inv_norm;
    const float dc_y = (sat - *dc_x1) + (dc_r * (*dc_y1));
    *dc_x1 = sat;
    *dc_y1 = dc_y;

    const float lp_y = *lp_y1 + (lp_a * (dc_y - *lp_y1));
    *lp_y1 = lp_y;

    return dry + (blend * (lp_y - dry));
}

int phon_tube_process_f32(phon_tube_warmth_t *st,
                         float *pcm_l,
                         float *pcm_r,
                         uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (pcm_l == NULL && pcm_r == NULL) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    if (!st->cfg.enabled || st->cfg.blend <= 0.0f || st->cfg.drive <= 0.0f) {
        return 0;
    }

    const float k        = st->k_drive;
    const float c2       = st->c2_asym;
    const float inv_norm = st->inv_norm;
    const float dc_r     = st->dc_r;
    const float lp_a     = st->lp_alpha;
    const float blend    = st->cfg.blend;

    if (pcm_l != NULL) {
        float dx1 = st->dc_x1_l, dy1 = st->dc_y1_l, ly1 = st->lp_y1_l;
        for (uint32_t n = 0u; n < frames; n++) {
            pcm_l[n] = tube_step_sample(pcm_l[n], k, c2, inv_norm, dc_r, lp_a, blend,
                                        &dx1, &dy1, &ly1);
        }
        st->dc_x1_l = phon_dsp_flush_subnormal_f32(dx1);
        st->dc_y1_l = phon_dsp_flush_subnormal_f32(dy1);
        st->lp_y1_l = phon_dsp_flush_subnormal_f32(ly1);
    }
    if (pcm_r != NULL) {
        float dx1 = st->dc_x1_r, dy1 = st->dc_y1_r, ly1 = st->lp_y1_r;
        for (uint32_t n = 0u; n < frames; n++) {
            pcm_r[n] = tube_step_sample(pcm_r[n], k, c2, inv_norm, dc_r, lp_a, blend,
                                        &dx1, &dy1, &ly1);
        }
        st->dc_x1_r = phon_dsp_flush_subnormal_f32(dx1);
        st->dc_y1_r = phon_dsp_flush_subnormal_f32(dy1);
        st->lp_y1_r = phon_dsp_flush_subnormal_f32(ly1);
    }
    return 0;
}

/* =========================================================================
 * 2. Psycho-Bass (Sub-Bass Harmonic Synthesizer)
 * ========================================================================= */

static bool bass_validate_cfg(const phon_psycho_bass_cfg_t *cfg)
{
    if (cfg == NULL ||
        !phon_dsp_isfinite_f32(cfg->cutoff_hz) ||
        !phon_dsp_isfinite_f32(cfg->blend) ||
        !phon_dsp_isfinite_f32(cfg->drive)) {
        return false;
    }
    return cfg->cutoff_hz >= 45.0f && cfg->cutoff_hz <= 140.0f &&
           cfg->blend >= 0.0f && cfg->blend <= 1.0f &&
           cfg->drive >= 0.5f && cfg->drive <= 2.0f;
}

static void bass_update_coeffs(phon_psycho_bass_t *st)
{
    const float q_bw = 0.70710678f;
    const float fc   = st->cfg.cutoff_hz;
    const float hi   = phon_dsp_fminf(fc * 2.6f, 250.0f);

    const phon_peq_band_t b_sub_hp  = { 1u, PHON_BIQUAD_HPF, 25.0f, q_bw, 0.0f };
    const phon_peq_band_t b_sub_lp  = { 1u, PHON_BIQUAD_LPF, fc,    q_bw, 0.0f };
    const phon_peq_band_t b_harm_hp = { 1u, PHON_BIQUAD_HPF, fc,    q_bw, 0.0f };
    const phon_peq_band_t b_harm_lp = { 1u, PHON_BIQUAD_LPF, hi,    q_bw, 0.0f };

    (void)phon_biquad_design_sos(&b_sub_hp,  st->sample_rate_hz, st->sos_sub_hp);
    (void)phon_biquad_design_sos(&b_sub_lp,  st->sample_rate_hz, st->sos_sub_lp);
    (void)phon_biquad_design_sos(&b_harm_hp, st->sample_rate_hz, st->sos_harm_hp);
    (void)phon_biquad_design_sos(&b_harm_lp, st->sample_rate_hz, st->sos_harm_lp);

    /* Smooth sub-bass envelope follower (~8 ms attack, ~60 ms release) */
    st->env_atk_alpha = 1.0f - (float)phon_dsp_exp(-1.0 / (0.008 * (double)st->sample_rate_hz));
    st->env_rel_alpha = 1.0f - (float)phon_dsp_exp(-1.0 / (0.060 * (double)st->sample_rate_hz));
}

void phon_psycho_bass_default_cfg(phon_psycho_bass_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->enabled   = true;
    cfg->cutoff_hz = 85.0f;
    cfg->blend     = 0.35f;
    cfg->drive     = 1.0f;
}

int phon_psycho_bass_init(phon_psycho_bass_t *st,
                         uint32_t sample_rate_hz,
                         const phon_psycho_bass_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    phon_psycho_bass_cfg_t def;
    if (cfg == NULL) {
        phon_psycho_bass_default_cfg(&def);
        cfg = &def;
    } else if (!bass_validate_cfg(cfg)) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    memset(st, 0, sizeof(*st));
    st->sample_rate_hz = sample_rate_hz;
    st->cfg            = *cfg;
    bass_update_coeffs(st);
    return 0;
}

int phon_psycho_bass_set_cfg(phon_psycho_bass_t *st,
                            const phon_psycho_bass_cfg_t *cfg)
{
    if (st == NULL || st->sample_rate_hz == 0u || !bass_validate_cfg(cfg)) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    st->cfg = *cfg;
    bass_update_coeffs(st);
    return 0;
}

void phon_psycho_bass_reset(phon_psycho_bass_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st->st_sub_hp_l,  0, sizeof(st->st_sub_hp_l));
    memset(st->st_sub_hp_r,  0, sizeof(st->st_sub_hp_r));
    memset(st->st_sub_lp_l,  0, sizeof(st->st_sub_lp_l));
    memset(st->st_sub_lp_r,  0, sizeof(st->st_sub_lp_r));
    memset(st->st_sub_lp2_l, 0, sizeof(st->st_sub_lp2_l));
    memset(st->st_sub_lp2_r, 0, sizeof(st->st_sub_lp2_r));
    memset(st->st_harm_hp_l, 0, sizeof(st->st_harm_hp_l));
    memset(st->st_harm_hp_r, 0, sizeof(st->st_harm_hp_r));
    memset(st->st_harm_lp_l, 0, sizeof(st->st_harm_lp_l));
    memset(st->st_harm_lp_r, 0, sizeof(st->st_harm_lp_r));
    st->env_l = 0.0f;
    st->env_r = 0.0f;
}

int phon_psycho_bass_process_f32(phon_psycho_bass_t *st,
                                float *pcm_l,
                                float *pcm_r,
                                uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (pcm_l == NULL && pcm_r == NULL) {
        return PHON_PSYCHO_FX_ERR_ARG;
    }
    if (!st->cfg.enabled || st->cfg.blend <= 0.0f) {
        return 0;
    }

    const float blend      = st->cfg.blend;
    const float drive      = st->cfg.drive;
    const float drive_norm = phon_dsp_clampf((drive - 0.5f) * 0.6666667f, 0.0f, 1.0f);
    const float w_h2       = 0.78f;
    const float w_h3       = 0.22f * drive_norm;
    const float sub_rel_k  = -0.22f * blend;
    const float harm_gain  = 0.58f * blend * (0.55f + (0.45f * drive));
    const float trim       = phon_dsp_rcpf_pos(1.0f + (0.30f * blend * drive));
    const float atk_a      = st->env_atk_alpha;
    const float rel_a      = st->env_rel_alpha;
    const float *c_shp     = st->sos_sub_hp;
    const float *c_slp     = st->sos_sub_lp;
    const float *c_hhp     = st->sos_harm_hp;
    const float *c_hlp     = st->sos_harm_lp;

    /* 24 dB/oct Linkwitz-Riley sub isolation + C-infinity polynomial 2nd/3rd harmonics */
    float s_shp[2]  = { st->st_sub_hp_l[0],  st->st_sub_hp_l[1]  };
    float s_slp1[2] = { st->st_sub_lp_l[0],  st->st_sub_lp_l[1]  };
    float s_slp2[2] = { st->st_sub_lp2_l[0], st->st_sub_lp2_l[1] };
    float s_hhp[2]  = { st->st_harm_hp_l[0], st->st_harm_hp_l[1] };
    float s_hlp[2]  = { st->st_harm_lp_l[0], st->st_harm_lp_l[1] };
    float env       = st->env_l;

    if (pcm_l != NULL && pcm_r != NULL) {
        for (uint32_t n = 0u; n < frames; n++) {
            const float l    = pcm_l[n];
            const float r    = pcm_r[n];
            const float mono = 0.5f * (l + r);
            float sub = phon_dsp_sos_eval_df2t(c_shp,  s_shp,  mono);
            sub       = phon_dsp_sos_eval_df2t(c_slp,  s_slp1, sub);
            sub       = phon_dsp_sos_eval_df2t(c_slp,  s_slp2, sub);

            const float abs_sub = phon_dsp_fabsf(sub);
            env += ((abs_sub > env) ? atk_a : rel_a) * (abs_sub - env);
            const float gate = env * phon_dsp_rcpf_pos(env + 0.002f);
            const float u    = phon_dsp_clampf(sub * phon_dsp_rcpf_pos(env + 0.012f), -1.4f, 1.4f);
            const float eg   = env * gate;
            const float u2   = u * u;
            const float h2   = u2 * eg;
            const float h3   = (u - (0.22f * u2 * u)) * eg;
            float harm       = phon_dsp_sos_eval_df2t(c_hhp, s_hhp, (w_h2 * h2) + (w_h3 * h3));
            harm             = phon_dsp_sos_eval_df2t(c_hlp, s_hlp, harm);

            const float delta = (sub_rel_k * sub) + (harm_gain * harm);
            pcm_l[n] = (l + delta) * trim;
            pcm_r[n] = (r + delta) * trim;
        }
    } else {
        float *pcm = (pcm_l != NULL) ? pcm_l : pcm_r;
        for (uint32_t n = 0u; n < frames; n++) {
            const float dry = pcm[n];
            float sub = phon_dsp_sos_eval_df2t(c_shp,  s_shp,  dry);
            sub       = phon_dsp_sos_eval_df2t(c_slp,  s_slp1, sub);
            sub       = phon_dsp_sos_eval_df2t(c_slp,  s_slp2, sub);

            const float abs_sub = phon_dsp_fabsf(sub);
            env += ((abs_sub > env) ? atk_a : rel_a) * (abs_sub - env);
            const float gate = env * phon_dsp_rcpf_pos(env + 0.002f);
            const float u    = phon_dsp_clampf(sub * phon_dsp_rcpf_pos(env + 0.012f), -1.4f, 1.4f);
            const float eg   = env * gate;
            const float u2   = u * u;
            const float h2   = u2 * eg;
            const float h3   = (u - (0.22f * u2 * u)) * eg;
            float harm       = phon_dsp_sos_eval_df2t(c_hhp, s_hhp, (w_h2 * h2) + (w_h3 * h3));
            harm             = phon_dsp_sos_eval_df2t(c_hlp, s_hlp, harm);

            pcm[n] = (dry + (sub_rel_k * sub) + (harm_gain * harm)) * trim;
        }
    }

    st->st_sub_hp_l[0]  = phon_dsp_flush_subnormal_f32(s_shp[0]);
    st->st_sub_hp_l[1]  = phon_dsp_flush_subnormal_f32(s_shp[1]);
    st->st_sub_lp_l[0]  = phon_dsp_flush_subnormal_f32(s_slp1[0]);
    st->st_sub_lp_l[1]  = phon_dsp_flush_subnormal_f32(s_slp1[1]);
    st->st_sub_lp2_l[0] = phon_dsp_flush_subnormal_f32(s_slp2[0]);
    st->st_sub_lp2_l[1] = phon_dsp_flush_subnormal_f32(s_slp2[1]);
    st->st_harm_hp_l[0] = phon_dsp_flush_subnormal_f32(s_hhp[0]);
    st->st_harm_hp_l[1] = phon_dsp_flush_subnormal_f32(s_hhp[1]);
    st->st_harm_lp_l[0] = phon_dsp_flush_subnormal_f32(s_hlp[0]);
    st->st_harm_lp_l[1] = phon_dsp_flush_subnormal_f32(s_hlp[1]);
    st->env_l           = phon_dsp_flush_subnormal_f32(env);
    return 0;
}
