/*
 * Phon S40 Firmware — Smart ANC v2 Coordinator Service
 *
 * Streams 4-ch 46,875 Hz ANC DMA into smart_anc_dsp + fit_calib, updates
 * per-channel FF/FB gains, Anti-Shock DRC, Hum/Hood/VoiceBoost overlays,
 * and Speak-to-Chat temporary Transparency + media ducking (RAM-only state).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/smart_anc.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/touch_mgr.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_SMART_DMA_CHUNK      64u
#define PHON_SMART_MAX_CHUNKS     32u
#define PHON_SMART_OVL_MIN_MS     110u
#define PHON_SMART_EVT_MIN_MS     250u
#define PHON_SMART_DMA_DUTY_ON_MS  40u
#define PHON_SMART_DMA_DUTY_OFF_MS 360u
#define PHON_SMART_DMA_HOT_HOLD_MS 3000u

typedef struct {
    bool                initialized, has_ovl, dma_on, drc_dirty, has_gains, speak_holding, shake_armed, has_tick_ms;
    bool                dma_hot_armed, dma_duty_on, has_amb_ref;
    volatile bool       cfg_dirty, mode_changed;
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_dsp_t dsp;
    phon_smart_anc_out_t last_out;
    phon_anc_overlay_t   last_ovl;
    uint32_t            dma_frames, last_ovl_ms, last_evt_ms, shake_until_ms, last_tick_ms;
    uint32_t            dma_hot_until_ms, dma_duty_ts_ms;
    uint16_t            last_lff, last_rff, last_lfb, last_rfb, last_evt_ff, last_evt_fb;
    uint8_t             last_evt_flags, last_evt_fit;
    int8_t              last_amb_lf_db;
    phon_anc_mode_t      speak_prior_mode;
    phon_anc_depth_t     speak_prior_depth;
    bool                speak_prior_wind;
} phon_smart_anc_svc_t;

static phon_smart_anc_svc_t g_smart;
static void ensure_init(void) { if (!g_smart.initialized) { (void)phon_smart_anc_init(); } }

static void arm_dma_hot(uint32_t now_ms)
{
    const uint32_t until = now_ms + PHON_SMART_DMA_HOT_HOLD_MS;
    if (!g_smart.dma_hot_armed || (int32_t)(until - g_smart.dma_hot_until_ms) > 0) {
        g_smart.dma_hot_until_ms = until;
        g_smart.dma_hot_armed    = true;
    }
}

static void apply_drc_hw(void)
{
    uint16_t thr = (uint16_t)(960u - ((uint32_t)g_smart.cfg.anti_shock_sens * 3u));
    uint8_t ratio = (uint8_t)(4u + (g_smart.cfg.anti_shock_sens / 16u));
    (void)phon_hal_anc_set_anti_shock_drc(g_smart.cfg.anti_shock_en != 0u, thr, ratio);
    g_smart.drc_dirty = false;
}

static uint16_t scale_depth_q14(uint16_t v, phon_anc_mode_t mode)
{
    if (mode == PHON_ANC_ON && phon_anc_get_depth() != PHON_ANC_DEPTH_DEEP &&
        g_smart.cfg.quiet_room_mode != PHON_QR_MANUAL_GEEK) {
        const uint16_t cap = phon_anc_get_fade_gain_q14();
        return (uint16_t)(((uint32_t)v * cap + 8192u) >> 14u);
    }
    return v;
}

static void build_overlay(phon_anc_mode_t mode, phon_anc_overlay_t *ov)
{
    memset(ov, 0, sizeof(*ov));
    if (mode == PHON_ANC_OFF) { return; }
    if (mode == PHON_ANC_TRANSPARENCY) {
        if (g_smart.cfg.trans_profile == PHON_TRANS_VOICE_BOOST) {
            for (int ch = 0; ch < 2; ch++) {
                ov->trans_extra[ch][0] = (phon_anc_biquad_spec_t){ PHON_ANC_BQ_LOW_SHELF, true, 160.0f, -6.0f, 0.707f };
                ov->trans_extra[ch][1] = (phon_anc_biquad_spec_t){ PHON_ANC_BQ_PEAKING, true, 1800.0f, 4.5f, 1.1f };
                ov->trans_extra[ch][2] = (phon_anc_biquad_spec_t){ PHON_ANC_BQ_HIGH_SHELF, true, 9000.0f, -4.0f, 0.707f };
            }
        }
        return;
    }
    /* Keep calibrated 10/10 factory FF biquads untouched; place Hum strictly on free fb_extra[0]. */
    if (g_smart.last_out.hum_active && g_smart.last_out.hum_freq_hz >= 40u) {
        float freq = (float)g_smart.last_out.hum_freq_hz;
        float boost = g_smart.last_out.hum_boost_db;
        float scale = (freq <= 280.0f) ? 1.0f : (480.0f - freq) / 200.0f;
        if (scale < 0.25f) { scale = 0.25f; }
        phon_anc_biquad_spec_t bq = { PHON_ANC_BQ_PEAKING, true, freq, boost * scale, g_smart.last_out.hum_q };
        ov->fb_extra[0][0] = bq; ov->fb_extra[1][0] = bq;
    }
}

static void push_hw_controls(phon_anc_mode_t mode, uint32_t now_ms, bool force)
{
    if (mode == PHON_ANC_OFF) { g_smart.has_gains = false; g_smart.has_ovl = false; return; }
    if (g_smart.drc_dirty) { apply_drc_hw(); }
    if (phon_fit_calib_is_running()) { (void)phon_hal_anc_set_channel_gains_q14(0u, 0u, 0u, 0u); g_smart.has_gains = false; return; }

    uint16_t lff = scale_depth_q14(g_smart.last_out.eff_lff_q14, mode);
    uint16_t rff = scale_depth_q14(g_smart.last_out.eff_rff_q14, mode);
    uint16_t lfb = scale_depth_q14(g_smart.last_out.eff_lfb_q14, mode);
    uint16_t rfb = scale_depth_q14(g_smart.last_out.eff_rfb_q14, mode);
    if (force || !g_smart.has_gains || lff != g_smart.last_lff ||
        rff != g_smart.last_rff || lfb != g_smart.last_lfb || rfb != g_smart.last_rfb) {
        (void)phon_hal_anc_set_channel_gains_q14(lff, lfb, rff, rfb);
        g_smart.last_lff = lff; g_smart.last_rff = rff;
        g_smart.last_lfb = lfb; g_smart.last_rfb = rfb;
        g_smart.has_gains = true;
    }

    phon_anc_overlay_t ov;
    build_overlay(mode, &ov);
    if (force || !g_smart.has_ovl ||
        (memcmp(&ov, &g_smart.last_ovl, sizeof(ov)) != 0 &&
         (now_ms - g_smart.last_ovl_ms) >= PHON_SMART_OVL_MIN_MS)) {
        (void)phon_hal_anc_set_overlay(&ov);
        g_smart.last_ovl = ov; g_smart.has_ovl = true; g_smart.last_ovl_ms = now_ms;
    }
}
static void end_speak_hold(bool restore_mode)
{
    if (!g_smart.speak_holding) { return; }
    g_smart.speak_holding = false;
    phon_hal_audio_set_media_duck_pct(0u);
    if (restore_mode) {
        (void)phon_anc_set_mode_raw(g_smart.speak_prior_mode, g_smart.speak_prior_depth, g_smart.speak_prior_wind);
    }
}

int phon_smart_anc_init(void)
{
    memset(&g_smart, 0, sizeof(g_smart));
    phon_smart_anc_dsp_cfg_defaults(&g_smart.cfg);
    phon_smart_anc_dsp_init(&g_smart.dsp, &g_smart.cfg);
    phon_fit_calib_init();
    apply_drc_hw();
    g_smart.initialized = true;
    return PHON_OK;
}

int phon_smart_anc_set_cfg(const phon_smart_anc_cfg_t *cfg)
{
    ensure_init();
    if (cfg == NULL || cfg->quiet_room_mode > PHON_QR_AUTO ||
        cfg->manual_ff_q14 > 16384u || cfg->manual_fb_q14 > 16384u ||
        cfg->quiet_min_fb_pct < 10u || cfg->quiet_min_fb_pct > 100u ||
        cfg->wind_mode > PHON_WIND_MANUAL_CUT || cfg->wind_sens > 100u ||
        cfg->hood_mode > PHON_HOOD_ON || cfg->hood_sens > 100u || cfg->anti_shock_sens > 100u ||
        cfg->hum_interval_ms < 40u || cfg->hum_interval_ms > 2000u ||
        cfg->hum_max_boost_db_x10 < 10u || cfg->hum_max_boost_db_x10 > 60u ||
        cfg->hum_q_x10 < 20u || cfg->hum_q_x10 > 100u ||
        cfg->trans_profile > PHON_TRANS_CUSTOM_GAIN || cfg->trans_gain_q14 > 24576u ||
        cfg->speak_sens > 100u || cfg->speak_hold_s < 2u || cfg->speak_hold_s > 20u ||
        cfg->speak_duck_pct > 90u) { return PHON_ERR_ARG; }
    g_smart.cfg = *cfg;
    g_smart.cfg.anti_shock_en = (cfg->anti_shock_en != 0u) ? 1u : 0u;
    g_smart.cfg.hum_en = (cfg->hum_en != 0u) ? 1u : 0u;
    g_smart.cfg.speak_to_chat_en = (cfg->speak_to_chat_en != 0u) ? 1u : 0u;
    phon_anc_sync_wind_flag(g_smart.cfg.wind_mode != PHON_WIND_OFF);
    apply_drc_hw();
    g_smart.cfg_dirty = true;
    return PHON_OK;
}

void phon_smart_anc_get_cfg(phon_smart_anc_cfg_t *out_cfg) { ensure_init(); if (out_cfg != NULL) { *out_cfg = g_smart.cfg; } }

void phon_smart_anc_on_anc_mode_changed(uint8_t anc_mode, bool wind_noise_cancel)
{
    ensure_init();
    if (anc_mode != (uint8_t)PHON_ANC_OFF) {
        if (wind_noise_cancel && g_smart.cfg.wind_mode == PHON_WIND_OFF) { g_smart.cfg.wind_mode = PHON_WIND_AUTO; }
        else if (!wind_noise_cancel && g_smart.cfg.wind_mode != PHON_WIND_OFF) { g_smart.cfg.wind_mode = PHON_WIND_OFF; }
    }
    const bool anc_on = (anc_mode == (uint8_t)PHON_ANC_ON || anc_mode == (uint8_t)PHON_ANC_ADAPTIVE);
    const bool trans_on = (anc_mode == (uint8_t)PHON_ANC_TRANSPARENCY);
    phon_smart_anc_dsp_set_cfg(&g_smart.dsp, &g_smart.cfg);
    phon_smart_anc_dsp_set_adaptive_mode(&g_smart.dsp, anc_mode == (uint8_t)PHON_ANC_ADAPTIVE);
    phon_smart_anc_dsp_process_4ch(&g_smart.dsp, NULL, NULL, NULL, NULL, 0u, anc_on, trans_on, &g_smart.last_out);
    g_smart.mode_changed = true; g_smart.cfg_dirty = true; g_smart.drc_dirty = true;
}

void phon_smart_anc_notify_head_shake(uint32_t now_ms, uint16_t holdoff_ms)
{
    ensure_init();
    uint32_t until = now_ms + ((holdoff_ms == 0u) ? 650u : (uint32_t)holdoff_ms);
    if (!g_smart.shake_armed || (int32_t)(until - g_smart.shake_until_ms) > 0) {
        g_smart.shake_until_ms = until;
        g_smart.shake_armed    = true;
    }
}

bool phon_smart_anc_is_head_shake_gated(uint32_t now_ms)
{
    return g_smart.shake_armed && ((int32_t)(g_smart.shake_until_ms - now_ms) > 0);
}

bool phon_smart_anc_tick(uint32_t now_ms)
{
    ensure_init();
    bool force_hw = false;
    if (g_smart.mode_changed) {
        g_smart.mode_changed = false;
        end_speak_hold(false);
        arm_dma_hot(now_ms);
        g_smart.dma_duty_on = true; g_smart.dma_duty_ts_ms = now_ms;
    }
    if (g_smart.cfg_dirty) {
        g_smart.cfg_dirty = false;
        phon_smart_anc_dsp_set_cfg(&g_smart.dsp, &g_smart.cfg);
        if (g_smart.cfg.speak_to_chat_en == 0u) { end_speak_hold(true); }
        g_smart.has_gains = false; g_smart.has_ovl = false; force_hw = true;
        arm_dma_hot(now_ms);
        g_smart.dma_duty_on = true; g_smart.dma_duty_ts_ms = now_ms;
    }
    phon_anc_mode_t mode = phon_anc_get_mode();
    bool in_call = phon_bt_audio_is_in_call();
    if (in_call && g_smart.speak_holding) { end_speak_hold(true); mode = phon_anc_get_mode(); }

    bool fit_run = phon_fit_calib_is_running();
    bool want_dma = false;
    if (mode != PHON_ANC_OFF && !in_call) {
        const bool hot = g_smart.dma_hot_armed && ((int32_t)(now_ms - g_smart.dma_hot_until_ms) < 0);
        const bool need_cont = fit_run ||
            (g_smart.cfg.speak_to_chat_en != 0u) ||
            (g_smart.cfg.hum_en != 0u) ||
            g_smart.last_out.wind_mitigating ||
            g_smart.last_out.hood_mitigating ||
            (g_smart.dsp.wind_env > 0.08f) ||
            (g_smart.dsp.hood_env > 0.08f) ||
            hot;
        const bool need_duty = (mode == PHON_ANC_ADAPTIVE) ||
            (g_smart.cfg.wind_mode == PHON_WIND_AUTO) ||
            (g_smart.cfg.hood_mode == PHON_HOOD_AUTO);
        if (need_cont) {
            want_dma = true;
            g_smart.dma_duty_on = true;
            g_smart.dma_duty_ts_ms = now_ms;
        } else if (need_duty) {
            if (g_smart.dma_duty_on) {
                if ((now_ms - g_smart.dma_duty_ts_ms) >= PHON_SMART_DMA_DUTY_ON_MS) {
                    g_smart.dma_duty_on = false;
                    g_smart.dma_duty_ts_ms = now_ms;
                }
            } else if ((now_ms - g_smart.dma_duty_ts_ms) >= PHON_SMART_DMA_DUTY_OFF_MS) {
                g_smart.dma_duty_on = true;
                g_smart.dma_duty_ts_ms = now_ms;
            }
            want_dma = g_smart.dma_duty_on;
        }
    } else {
        g_smart.dma_hot_armed = false;
        g_smart.has_amb_ref   = false;
    }
    if (want_dma) { g_smart.dma_on = (phon_hal_anc_dma_enable(true) == PHON_OK); }
    else if (g_smart.dma_on) { (void)phon_hal_anc_dma_enable(false); g_smart.dma_on = false; }

    bool anc_on = (mode == PHON_ANC_ON || mode == PHON_ANC_ADAPTIVE), trans_on = (mode == PHON_ANC_TRANSPARENCY);
    phon_smart_anc_dsp_set_adaptive_mode(&g_smart.dsp, mode == PHON_ANC_ADAPTIVE);
    phon_smart_anc_dsp_set_media_level(&g_smart.dsp, phon_hal_audio_get_playback_level_q15());
    size_t chunks = 0u;
    if (g_smart.dma_on) {
        static int16_t lff[PHON_SMART_DMA_CHUNK], lfb[PHON_SMART_DMA_CHUNK];
        static int16_t rff[PHON_SMART_DMA_CHUNK], rfb[PHON_SMART_DMA_CHUNK];
        while (chunks < PHON_SMART_MAX_CHUNKS) {
            size_t got = phon_hal_anc_dma_read_4ch(lff, lfb, rff, rfb, PHON_SMART_DMA_CHUNK);
            if (got == 0u) { break; }
            g_smart.dma_frames += (uint32_t)got;
            if (fit_run) { phon_fit_calib_feed_dma_4ch(lff, lfb, rff, rfb, got); }
            else { phon_smart_anc_dsp_process_4ch(&g_smart.dsp, lff, lfb, rff, rfb, got, anc_on, trans_on, &g_smart.last_out); }
            chunks++;
        }
        if (chunks > 0u && !fit_run) {
            const int8_t lf_db = g_smart.last_out.ambient_lf_db;
            if (!g_smart.has_amb_ref) {
                g_smart.last_amb_lf_db = lf_db;
                g_smart.has_amb_ref    = true;
            } else {
                int diff = (int)lf_db - (int)g_smart.last_amb_lf_db;
                if (diff < 0) { diff = -diff; }
                if (diff > 4) {
                    g_smart.last_amb_lf_db = lf_db;
                    arm_dma_hot(now_ms);
                }
            }
            if (g_smart.last_out.wind_mitigating || g_smart.last_out.hood_mitigating ||
                g_smart.dsp.wind_env > 0.08f || g_smart.dsp.hood_env > 0.08f) {
                arm_dma_hot(now_ms);
            }
        }
    }
    bool palm = phon_touch_mgr_is_palm_active();
    if (chunks == 0u && !fit_run) {
        if (g_smart.speak_holding && !palm && g_smart.has_tick_ms) {
            float dt_s = (float)(uint32_t)(now_ms - g_smart.last_tick_ms) * 0.001f;
            if (dt_s > 0.25f) { dt_s = 0.25f; }
            phon_smart_anc_dsp_advance_idle(&g_smart.dsp, dt_s, trans_on, &g_smart.last_out);
        } else {
            phon_smart_anc_dsp_process_4ch(&g_smart.dsp, NULL, NULL, NULL, NULL, 0u, anc_on, trans_on, &g_smart.last_out);
        }
    }
    g_smart.last_tick_ms = now_ms;
    g_smart.has_tick_ms  = true;
    phon_fit_calib_tick(now_ms);

    bool speak_switched = false;
    if (!g_smart.speak_holding && g_smart.cfg.speak_to_chat_en != 0u &&
        g_smart.last_out.speak_active && anc_on && !in_call && !palm &&
        !phon_smart_anc_is_head_shake_gated(now_ms)) {
        g_smart.speak_prior_mode = mode; g_smart.speak_prior_depth = phon_anc_get_depth();
        g_smart.speak_prior_wind = phon_anc_get_wind_noise_cancel(); g_smart.speak_holding = true;
        (void)phon_anc_set_mode_raw(PHON_ANC_TRANSPARENCY, g_smart.speak_prior_depth, g_smart.speak_prior_wind);
        phon_hal_audio_set_media_duck_pct(g_smart.cfg.speak_duck_pct);
        mode = PHON_ANC_TRANSPARENCY;
        speak_switched = true;
    } else if (g_smart.speak_holding && !palm &&
               (!g_smart.last_out.speak_active || g_smart.cfg.speak_to_chat_en == 0u)) {
        end_speak_hold(true); mode = phon_anc_get_mode();
        speak_switched = true;
    }
    if (speak_switched) {
        g_smart.has_gains = false;
        g_smart.has_ovl   = false;
        const bool new_anc   = (mode == PHON_ANC_ON || mode == PHON_ANC_ADAPTIVE);
        const bool new_trans = (mode == PHON_ANC_TRANSPARENCY);
        phon_smart_anc_dsp_set_adaptive_mode(&g_smart.dsp, mode == PHON_ANC_ADAPTIVE);
        phon_smart_anc_dsp_process_4ch(&g_smart.dsp, NULL, NULL, NULL, NULL, 0u,
                                      new_anc, new_trans, &g_smart.last_out);
    } else {
        push_hw_controls(mode, now_ms, force_hw);
    }

    phon_smart_anc_telem_t t; phon_fit_calib_status_t fit;
    phon_smart_anc_get_telem(&t); phon_fit_calib_get_status(&fit);
    uint16_t d_ff = (t.eff_ff_q14 > g_smart.last_evt_ff) ? (uint16_t)(t.eff_ff_q14 - g_smart.last_evt_ff) : (uint16_t)(g_smart.last_evt_ff - t.eff_ff_q14);
    uint16_t d_fb = (t.eff_fb_q14 > g_smart.last_evt_fb) ? (uint16_t)(t.eff_fb_q14 - g_smart.last_evt_fb) : (uint16_t)(g_smart.last_evt_fb - t.eff_fb_q14);
    bool flag_chg = (t.state_flags != g_smart.last_evt_flags || fit.fit_state != g_smart.last_evt_fit) && ((now_ms - g_smart.last_evt_ms) >= PHON_SMART_EVT_MIN_MS);
    bool gain_chg = (d_ff >= 1024u || d_fb >= 1024u) && ((now_ms - g_smart.last_evt_ms) >= 1000u);
    if (!flag_chg && !gain_chg) { return false; }
    g_smart.last_evt_flags = t.state_flags; g_smart.last_evt_fit = fit.fit_state;
    g_smart.last_evt_ff = t.eff_ff_q14; g_smart.last_evt_fb = t.eff_fb_q14; g_smart.last_evt_ms = now_ms;
    return true;
}

void phon_smart_anc_get_telem(phon_smart_anc_telem_t *out)
{
    ensure_init();
    if (out == NULL) { return; }
    phon_fit_calib_status_t fit;
    phon_fit_calib_get_status(&fit);
    phon_anc_mode_t mode = phon_anc_get_mode();

    const uint16_t lff = scale_depth_q14(g_smart.last_out.eff_lff_q14, mode);
    const uint16_t rff = scale_depth_q14(g_smart.last_out.eff_rff_q14, mode);
    const uint16_t lfb = scale_depth_q14(g_smart.last_out.eff_lfb_q14, mode);
    const uint16_t rfb = scale_depth_q14(g_smart.last_out.eff_rfb_q14, mode);
    out->eff_ff_q14 = (uint16_t)(((uint32_t)lff + rff) / 2u);
    out->eff_fb_q14 = (uint16_t)(((uint32_t)lfb + rfb) / 2u);
    out->ambient_lf_db = g_smart.last_out.ambient_lf_db; out->ambient_hf_db = g_smart.last_out.ambient_hf_db;
    out->wind_level_pct = g_smart.last_out.wind_level_pct; out->hood_level_pct = g_smart.last_out.hood_level_pct;
    out->hum_freq_hz = g_smart.last_out.hum_freq_hz; out->hum_prominence_db_x10 = g_smart.last_out.hum_prominence_db_x10;
    out->state_flags = (uint8_t)(
        (g_smart.last_out.quiet_room_active ? PHON_SMART_FLAG_QUIET_ACTIVE : 0u) |
        (g_smart.last_out.wind_mitigating ? PHON_SMART_FLAG_WIND_ACTIVE : 0u) |
        (g_smart.last_out.hood_mitigating ? PHON_SMART_FLAG_HOOD_ACTIVE : 0u) |
        (g_smart.last_out.hum_active ? PHON_SMART_FLAG_HUM_ACTIVE : 0u) |
        ((g_smart.speak_holding || g_smart.last_out.speak_active) ? PHON_SMART_FLAG_SPEAK_ACTIVE : 0u) |
        ((fit.comp_enabled && (fit.comp_l_db_x10 > 0u || fit.comp_r_db_x10 > 0u)) ? PHON_SMART_FLAG_FIT_COMP : 0u) |
        (fit.ref_valid ? PHON_SMART_FLAG_FIT_REF_VALID : 0u) |
        ((mode != PHON_ANC_OFF && g_smart.cfg.anti_shock_en != 0u) ? PHON_SMART_FLAG_SHOCK_ACTIVE : 0u));
    out->seal_l_pct = fit.seal_l_pct; out->seal_r_pct = fit.seal_r_pct;
    out->leak_l_db_x10 = fit.leak_l_db_x10; out->leak_r_db_x10 = fit.leak_r_db_x10;
    out->fit_comp_l_db_x10 = fit.comp_l_db_x10; out->fit_comp_r_db_x10 = fit.comp_r_db_x10;
    out->dma_frames = g_smart.dma_frames;
}
