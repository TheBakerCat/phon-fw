/*
 * Auto-Loudness Compensation (Fletcher-Munson / ISO 226:2003 Approximation)
 */

#include "phon/dsp/loudness.h"
#include "dsp_math.h"

/* ISO 226:2003 relative sensitivity loss vs 80 phon at 80 Hz and 10 kHz */
static const float k_iso_phon[6]   = { 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f };
static const float k_iso_bass[6]   = { 13.2f, 10.1f,  7.4f,  4.8f,  2.3f,  0.0f };
static const float k_iso_treble[6] = {  4.7f,  3.9f,  3.0f,  2.0f,  1.0f,  0.0f };

static float interp_iso_table(float phon, const float table[6])
{
    if (phon <= k_iso_phon[0]) {
        return table[0];
    }
    if (phon >= k_iso_phon[5]) {
        return table[5];
    }
    for (uint32_t i = 0u; i < 5u; i++) {
        if (phon <= k_iso_phon[i + 1u]) {
            const float t = (phon - k_iso_phon[i]) / (k_iso_phon[i + 1u] - k_iso_phon[i]);
            return table[i] + (t * (table[i + 1u] - table[i]));
        }
    }
    return 0.0f;
}

static bool validate_cfg(const phon_loudness_cfg_t *cfg)
{
    if (cfg == NULL ||
        !phon_dsp_isfinite_f32(cfg->strength) ||
        !phon_dsp_isfinite_f32(cfg->ref_spl_db) ||
        !phon_dsp_isfinite_f32(cfg->min_spl_db) ||
        !phon_dsp_isfinite_f32(cfg->max_spl_db) ||
        !phon_dsp_isfinite_f32(cfg->max_bass_boost_db) ||
        !phon_dsp_isfinite_f32(cfg->max_treble_boost_db)) {
        return false;
    }
    if (cfg->strength < 0.0f || cfg->strength > 1.0f ||
        cfg->min_spl_db < 20.0f || cfg->max_spl_db > 120.0f ||
        cfg->min_spl_db > cfg->max_spl_db ||
        cfg->ref_spl_db < 50.0f || cfg->ref_spl_db > 110.0f ||
        cfg->max_bass_boost_db < 0.0f || cfg->max_bass_boost_db > 18.0f ||
        cfg->max_treble_boost_db < 0.0f || cfg->max_treble_boost_db > 12.0f) {
        return false;
    }
    return true;
}

static void recompute_loudness(phon_loudness_t *st)
{
    const float spl = st->cfg.min_spl_db +
                      (st->volume_norm * (st->cfg.max_spl_db - st->cfg.min_spl_db));
    st->current.est_spl_db = spl;

    float bass_db   = 0.0f;
    float treble_db = 0.0f;
    if (st->cfg.enabled && st->cfg.strength > 0.0f && spl < st->cfg.ref_spl_db) {
        const float drop = st->cfg.ref_spl_db - spl;
        const float phon = phon_dsp_clampf(80.0f - drop, 30.0f, 80.0f);
        bass_db   = interp_iso_table(phon, k_iso_bass) * st->cfg.strength;
        treble_db = interp_iso_table(phon, k_iso_treble) * st->cfg.strength;
        bass_db   = phon_dsp_clampf(bass_db, 0.0f, st->cfg.max_bass_boost_db);
        treble_db = phon_dsp_clampf(treble_db, 0.0f, st->cfg.max_treble_boost_db);
    }

    const float max_boost          = phon_dsp_fmaxf(bass_db, treble_db);
    st->current.bass_boost_db      = bass_db;
    st->current.treble_boost_db    = treble_db;
    st->current.headroom_preamp_db = (max_boost > 0.2f) ? -(max_boost + 1.5f) : -max_boost;

    st->current.bass_band.enabled   = (bass_db > 0.05f) ? 1u : 0u;
    st->current.bass_band.type      = (uint8_t)PHON_BIQUAD_LOW_SHELF;
    st->current.bass_band.freq_hz   = PHON_LOUDNESS_BASS_HZ;
    st->current.bass_band.q         = PHON_LOUDNESS_SHELF_Q;
    st->current.bass_band.gain_db   = bass_db;

    st->current.treble_band.enabled = (treble_db > 0.05f) ? 1u : 0u;
    st->current.treble_band.type    = (uint8_t)PHON_BIQUAD_HIGH_SHELF;
    st->current.treble_band.freq_hz = PHON_LOUDNESS_TREBLE_HZ;
    st->current.treble_band.q       = PHON_LOUDNESS_SHELF_Q;
    st->current.treble_band.gain_db = treble_db;

    (void)phon_biquad_design_sos(&st->current.bass_band, st->sample_rate_hz, st->sos_bass);
    (void)phon_biquad_design_sos(&st->current.treble_band, st->sample_rate_hz, st->sos_treble);

    st->gain_target = (st->cfg.enabled && st->cfg.auto_headroom)
                      ? phon_dsp_db2mag(st->current.headroom_preamp_db)
                      : 1.0f;
}

void phon_loudness_default_cfg(phon_loudness_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->enabled             = true;
    cfg->auto_headroom       = true;
    cfg->strength            = 1.0f;
    cfg->ref_spl_db          = 80.0f;
    cfg->min_spl_db          = 45.0f;
    cfg->max_spl_db          = 85.0f;
    cfg->max_bass_boost_db   = 12.0f;
    cfg->max_treble_boost_db = 5.0f;
}

int phon_loudness_init(phon_loudness_t *st,
                      uint32_t sample_rate_hz,
                      const phon_loudness_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    phon_loudness_cfg_t def;
    if (cfg == NULL) {
        phon_loudness_default_cfg(&def);
        cfg = &def;
    } else if (!validate_cfg(cfg)) {
        return PHON_LOUDNESS_ERR_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->sample_rate_hz = sample_rate_hz;
    st->cfg            = *cfg;
    st->volume_norm    = 1.0f;
    /* ~5 ms one-pole gain smoother */
    st->smooth_alpha   = 1.0f - (float)phon_dsp_exp(-1.0 / (0.005 * (double)sample_rate_hz));
    recompute_loudness(st);
    st->gain_cur = st->gain_target;
    return 0;
}

int phon_loudness_set_cfg(phon_loudness_t *st, const phon_loudness_cfg_t *cfg)
{
    if (st == NULL || st->sample_rate_hz == 0u || !validate_cfg(cfg)) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    st->cfg = *cfg;
    recompute_loudness(st);
    return 0;
}

int phon_loudness_set_volume_norm(phon_loudness_t *st, float volume_norm)
{
    if (st == NULL || st->sample_rate_hz == 0u || !phon_dsp_isfinite_f32(volume_norm)) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    st->volume_norm = phon_dsp_clampf(volume_norm, 0.0f, 1.0f);
    recompute_loudness(st);
    return 0;
}

int phon_loudness_set_volume_step(phon_loudness_t *st,
                                 uint16_t step,
                                 uint16_t max_step)
{
    if (st == NULL || max_step == 0u) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    const uint16_t clamped = (step > max_step) ? max_step : step;
    return phon_loudness_set_volume_norm(st, (float)clamped / (float)max_step);
}

int phon_loudness_get_state(const phon_loudness_t *st, phon_loudness_result_t *out)
{
    if (st == NULL || out == NULL) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    *out = st->current;
    return 0;
}

int phon_loudness_export_sos(const phon_loudness_t *st,
                            float out_sos[2][5],
                            float *out_preamp_db)
{
    if (st == NULL || out_sos == NULL) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    memcpy(out_sos[0], st->sos_bass, sizeof(st->sos_bass));
    memcpy(out_sos[1], st->sos_treble, sizeof(st->sos_treble));
    if (out_preamp_db != NULL) {
        *out_preamp_db = st->current.headroom_preamp_db;
    }
    return 0;
}

bool phon_loudness_is_active(const phon_loudness_t *st)
{
    if (st == NULL || !st->cfg.enabled) {
        return false;
    }
    return (st->current.bass_band.enabled != 0u) ||
           (st->current.treble_band.enabled != 0u);
}

void phon_loudness_reset(phon_loudness_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st->st_bass_l, 0, sizeof(st->st_bass_l));
    memset(st->st_bass_r, 0, sizeof(st->st_bass_r));
    memset(st->st_treble_l, 0, sizeof(st->st_treble_l));
    memset(st->st_treble_r, 0, sizeof(st->st_treble_r));
    st->gain_cur = st->gain_target;
}

PHON_DSP_ALWAYS_INLINE float df2t_step_fast(float c0, float c1, float c2, float c3, float c4,
                                           float *s0, float *s1, float x)
{
    const float u = c0 * x;
    const float y = u + *s0;
    *s0 = (c4 * u) + (c3 * y) + *s1;
    *s1 = (c2 * u) + (c1 * y);
    return y;
}

int phon_loudness_process_f32(phon_loudness_t *st,
                             float *pcm_l,
                             float *pcm_r,
                             uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (pcm_l == NULL && pcm_r == NULL) {
        return PHON_LOUDNESS_ERR_ARG;
    }
    if (!st->cfg.enabled) {
        return 0;
    }

    const bool do_bass   = (phon_dsp_fabsf(st->current.bass_boost_db) >= 0.05f);
    const bool do_treble = (phon_dsp_fabsf(st->current.treble_boost_db) >= 0.05f);
    const float tgt      = st->gain_target;
    float g              = st->gain_cur;
    const bool ramping   = (phon_dsp_fabsf(g - tgt) > 1.0e-5f);

    /* Zero-CPU bypass at high listening levels (>= ref_spl_db) once gain is unity */
    if (!do_bass && !do_treble && !ramping && phon_dsp_fabsf(tgt - 1.0f) <= 1.0e-5f) {
        st->gain_cur = tgt;
        return 0;
    }

    const float alpha = st->smooth_alpha;
    /* Hoist biquad coefficients and states into local registers */
    const float cb0 = st->sos_bass[0],   cb1 = st->sos_bass[1],   cb2 = st->sos_bass[2],
                cb3 = st->sos_bass[3],   cb4 = st->sos_bass[4];
    const float ct0 = st->sos_treble[0], ct1 = st->sos_treble[1], ct2 = st->sos_treble[2],
                ct3 = st->sos_treble[3], ct4 = st->sos_treble[4];

    float bl0 = st->st_bass_l[0],   bl1 = st->st_bass_l[1];
    float br0 = st->st_bass_r[0],   br1 = st->st_bass_r[1];
    float tl0 = st->st_treble_l[0], tl1 = st->st_treble_l[1];
    float tr0 = st->st_treble_r[0], tr1 = st->st_treble_r[1];

    for (uint32_t n = 0u; n < frames; n++) {
        if (ramping) {
            g += alpha * (tgt - g);
        } else {
            g = tgt;
        }
        if (pcm_l != NULL) {
            float s = pcm_l[n] * g;
            if (do_bass)   { s = df2t_step_fast(cb0, cb1, cb2, cb3, cb4, &bl0, &bl1, s); }
            if (do_treble) { s = df2t_step_fast(ct0, ct1, ct2, ct3, ct4, &tl0, &tl1, s); }
            pcm_l[n] = s;
        }
        if (pcm_r != NULL) {
            float s = pcm_r[n] * g;
            if (do_bass)   { s = df2t_step_fast(cb0, cb1, cb2, cb3, cb4, &br0, &br1, s); }
            if (do_treble) { s = df2t_step_fast(ct0, ct1, ct2, ct3, ct4, &tr0, &tr1, s); }
            pcm_r[n] = s;
        }
    }

    st->st_bass_l[0]   = phon_dsp_flush_subnormal_f32(bl0);
    st->st_bass_l[1]   = phon_dsp_flush_subnormal_f32(bl1);
    st->st_bass_r[0]   = phon_dsp_flush_subnormal_f32(br0);
    st->st_bass_r[1]   = phon_dsp_flush_subnormal_f32(br1);
    st->st_treble_l[0] = phon_dsp_flush_subnormal_f32(tl0);
    st->st_treble_l[1] = phon_dsp_flush_subnormal_f32(tl1);
    st->st_treble_r[0] = phon_dsp_flush_subnormal_f32(tr0);
    st->st_treble_r[1] = phon_dsp_flush_subnormal_f32(tr1);
    st->gain_cur       = (phon_dsp_fabsf(g - tgt) <= 1.0e-5f) ? tgt : g;
    return 0;
}
