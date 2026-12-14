/*
 * Smart ANC v2 Configuration, Initialization & Output Gain Arbitrator
 */

#include "smart_anc_priv.h"
#include "phon/dsp/biquad_sos.h"
#include "dsp_math.h"
#include <string.h>

static uint8_t clamp_u8(int v, int lo, int hi)
{
    return (uint8_t)((v < lo) ? lo : ((v > hi) ? hi : v));
}

static uint16_t clamp_u16(int v, int lo, int hi)
{
    return (uint16_t)((v < lo) ? lo : ((v > hi) ? hi : v));
}

void phon_smart_anc_dsp_cfg_defaults(phon_smart_anc_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->quiet_room_mode      = PHON_QR_AUTO;
    cfg->manual_ff_q14        = 16384u;
    cfg->manual_fb_q14        = 16384u;
    cfg->quiet_min_fb_pct     = 55u;
    cfg->wind_mode            = PHON_WIND_AUTO;
    cfg->wind_sens            = 50u;
    cfg->hood_mode            = PHON_HOOD_AUTO;
    cfg->hood_sens            = 50u;
    cfg->anti_shock_en        = 0u;
    cfg->anti_shock_sens      = 50u;
    cfg->hum_en               = 0u;
    cfg->hum_interval_ms      = 150u;
    cfg->hum_max_boost_db_x10 = 40u;
    cfg->hum_q_x10            = 60u;
    cfg->trans_profile        = PHON_TRANS_NATURAL;
    cfg->trans_gain_q14       = 16384u;
    cfg->speak_to_chat_en     = 0u;
    cfg->speak_sens           = 50u;
    cfg->speak_hold_s         = 5u;
    cfg->speak_duck_pct       = 50u;
}

void phon_smart_anc_dsp_set_cfg(phon_smart_anc_dsp_t *st, const phon_smart_anc_cfg_t *cfg)
{
    if (st == NULL || cfg == NULL) {
        return;
    }
    st->cfg                      = *cfg;
    st->cfg.quiet_min_fb_pct     = clamp_u8(cfg->quiet_min_fb_pct, 10, 100);
    st->cfg.manual_ff_q14        = clamp_u16(cfg->manual_ff_q14, 0, 16384);
    st->cfg.manual_fb_q14        = clamp_u16(cfg->manual_fb_q14, 0, 16384);
    st->cfg.wind_sens            = clamp_u8(cfg->wind_sens, 0, 100);
    st->cfg.hood_sens            = clamp_u8(cfg->hood_sens, 0, 100);
    st->cfg.anti_shock_sens      = clamp_u8(cfg->anti_shock_sens, 0, 100);
    st->cfg.hum_interval_ms      = clamp_u16(cfg->hum_interval_ms, 40, 2000);
    st->cfg.hum_max_boost_db_x10 = clamp_u8(cfg->hum_max_boost_db_x10, 10, 60);
    st->cfg.hum_q_x10            = clamp_u8(cfg->hum_q_x10, 20, 100);
    st->cfg.trans_gain_q14       = clamp_u16(cfg->trans_gain_q14, 0, 24576);
    st->cfg.speak_sens           = clamp_u8(cfg->speak_sens, 0, 100);
    st->cfg.speak_hold_s         = clamp_u8(cfg->speak_hold_s, 2, 20);
    st->cfg.speak_duck_pct       = clamp_u8(cfg->speak_duck_pct, 0, 90);
}

void phon_smart_anc_dsp_init(phon_smart_anc_dsp_t *st, const phon_smart_anc_cfg_t *cfg)
{
    if (st == NULL) {
        return;
    }
    memset(st, 0, sizeof(*st));
    phon_smart_anc_cfg_t def;
    phon_smart_anc_dsp_cfg_defaults(&def);
    phon_smart_anc_dsp_set_cfg(st, (cfg != NULL) ? cfg : &def);
    st->qr_fb_scale       = 1.0f;
    st->trans_fb_ff_ratio = 1.50f;
    st->speak_hold_score  = 0.0f;

    static const phon_peq_band_t specs[8] = {
        {1u, PHON_BIQUAD_LPF,  200.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_LPF,  250.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_HPF,  250.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_LPF, 3000.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_HPF,  300.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_LPF, 4000.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_HPF,  150.0f, 0.70710678f, 0.0f},
        {1u, PHON_BIQUAD_LPF, 1600.0f, 0.70710678f, 0.0f}
    };
    for (uint32_t i = 0u; i < 8u; i++) {
        (void)phon_biquad_design_sos(&specs[i], PHON_SMART_ANC_FS_HZ, st->sos[i]);
    }
    st->last_out.hum_q = (float)st->cfg.hum_q_x10 * 0.1f;
}

void phon_smart_anc_dsp_set_adaptive_mode(phon_smart_anc_dsp_t *st, bool adaptive_mode)
{
    if (st == NULL) { return; }
    st->adaptive_mode = adaptive_mode;
}

void phon_smart_anc_dsp_set_media_level(phon_smart_anc_dsp_t *st, uint16_t level_q15)
{
    if (st == NULL) { return; }
    st->media_level = phon_dsp_clampf((float)level_q15 / 32768.0f, 0.0f, 1.0f);
}

void phon_smart_anc_compute_out(const phon_smart_anc_dsp_t *st, bool anc_is_on,
                               bool trans_is_on, phon_smart_anc_out_t *out)
{
    const float lf_db = 20.0f * phon_dsp_log10f(st->lf_ff_rms + 1.0e-6f);
    const float hf_db = 20.0f * phon_dsp_log10f(st->hf_ff_rms + 1.0e-6f);
    out->ambient_lf_db   = (int8_t)phon_dsp_clampf(lf_db, -90.0f, 0.0f);
    out->ambient_hf_db   = (int8_t)phon_dsp_clampf(hf_db, -90.0f, 0.0f);
    out->wind_level_pct  = clamp_u8((int)(st->wind_env * 100.0f + 0.5f), 0, 100);
    out->hood_level_pct  = clamp_u8((int)(st->hood_env * 100.0f + 0.5f), 0, 100);
    out->wind_mitigating = st->wind_active;
    out->hood_mitigating = st->hood_active;
    out->speak_active    = st->speak_active;
    out->hood_cut_db     = 0.0f;

    if (trans_is_on) {
        uint16_t tg = 16384u;
        if (st->cfg.trans_profile == PHON_TRANS_VOICE_BOOST)      tg = 19661u;
        else if (st->cfg.trans_profile == PHON_TRANS_CUSTOM_GAIN) tg = st->cfg.trans_gain_q14;
        const float trans_scale = (st->wind_active ? (1.0f - (0.65f * st->wind_env)) : 1.0f) *
                                  (st->hood_active ? (1.0f - (0.55f * st->hood_env)) : 1.0f);
        const uint16_t eff_tg   = clamp_u16((int)(((float)tg * trans_scale) + 0.5f), 0, 24576);
        out->eff_lff_q14        = eff_tg;
        out->eff_rff_q14        = eff_tg;
        out->eff_lfb_q14        = 0u;
        out->eff_rfb_q14        = 0u;
        out->quiet_room_active  = false;
        return;
    }
    if (!anc_is_on) {
        out->eff_lff_q14 = out->eff_rff_q14 = 0u;
        out->eff_lfb_q14 = out->eff_rfb_q14 = 0u;
        out->quiet_room_active = false;
        return;
    }

    float base_ff = 16384.0f, base_fb = 16384.0f;
    bool qr_active = false;
    if (st->cfg.quiet_room_mode == PHON_QR_MANUAL_GEEK) {
        base_ff = (float)st->cfg.manual_ff_q14;
        base_fb = (float)st->cfg.manual_fb_q14;
    } else if (st->adaptive_mode) {
        base_fb   = 16384.0f * st->qr_fb_scale;
        base_ff   = 16384.0f * (0.80f + (0.20f * st->qr_fb_scale));
        qr_active = (st->qr_fb_scale < 0.90f);
    } else if (st->cfg.quiet_room_mode == PHON_QR_BALANCED) {
        base_ff = 12288.0f;
        base_fb = 12288.0f;
    } else if (st->cfg.quiet_room_mode == PHON_QR_QUIET_ROOM) {
        base_ff   = 9830.0f;
        base_fb   = 16384.0f * ((float)st->cfg.quiet_min_fb_pct * 0.01f);
        qr_active = true;
    }

    const float ff_scale = (st->wind_active ? (1.0f - (0.85f * st->wind_env)) : 1.0f) *
                           (st->hood_active ? (1.0f - (0.70f * st->hood_env)) : 1.0f);
    const float fb_scale = st->wind_active ? (1.0f - (0.35f * st->wind_env)) : 1.0f;
    const uint16_t eff_ff  = clamp_u16((int)((base_ff * ff_scale) + 0.5f), 0, 16384);
    const uint16_t eff_fb  = clamp_u16((int)((base_fb * fb_scale) + 0.5f), 0, 16384);
    out->eff_lff_q14       = eff_ff;
    out->eff_rff_q14       = eff_ff;
    out->eff_lfb_q14       = eff_fb;
    out->eff_rfb_q14       = eff_fb;
    out->quiet_room_active = qr_active;
}
