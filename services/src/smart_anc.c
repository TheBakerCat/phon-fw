/*
 * Haylou S40 Clean-Slate Open Firmware — Smart ANC v2 Coordinator Service
 *
 * Streams 4-ch 46,875 Hz ANC DMA into smart_anc_dsp + fit_calib, updates
 * per-channel FF/FB gains, Anti-Shock DRC, Hum/Hood/VoiceBoost overlays,
 * and Speak-to-Chat temporary Transparency + media ducking (RAM-only state).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/smart_anc.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

#define S40_SMART_DMA_CHUNK   64u
#define S40_SMART_MAX_CHUNKS  32u
#define S40_SMART_OVL_MIN_MS  100u
#define S40_SMART_EVT_MIN_MS  250u

typedef struct {
    bool                initialized, has_ovl, dma_on, drc_dirty, has_gains, speak_holding;
    volatile bool       cfg_dirty, mode_changed;
    s40_smart_anc_cfg_t cfg;
    s40_smart_anc_dsp_t dsp;
    s40_smart_anc_out_t last_out;
    s40_anc_overlay_t   last_ovl;
    uint32_t            dma_frames, last_ovl_ms, last_evt_ms;
    uint16_t            last_lff, last_rff, last_lfb, last_rfb, last_evt_ff, last_evt_fb;
    uint8_t             last_evt_flags, last_evt_fit;
    s40_anc_mode_t      speak_prior_mode;
    s40_anc_depth_t     speak_prior_depth;
    bool                speak_prior_wind;
} s40_smart_anc_svc_t;

static s40_smart_anc_svc_t g_smart;
static void ensure_init(void) { if (!g_smart.initialized) { (void)s40_smart_anc_init(); } }

static void apply_drc_hw(void)
{
    uint16_t thr = (uint16_t)(960u - ((uint32_t)g_smart.cfg.anti_shock_sens * 5u));
    uint8_t ratio = (uint8_t)(4u + (g_smart.cfg.anti_shock_sens / 16u));
    (void)s40_hal_anc_set_anti_shock_drc(g_smart.cfg.anti_shock_en != 0u, thr, ratio);
    g_smart.drc_dirty = false;
}

static void build_overlay(s40_anc_mode_t mode, s40_anc_overlay_t *ov)
{
    memset(ov, 0, sizeof(*ov));
    if (mode == S40_ANC_OFF) { return; }
    if (mode == S40_ANC_TRANSPARENCY) {
        if (g_smart.cfg.trans_profile == S40_TRANS_VOICE_BOOST) {
            for (int ch = 0; ch < 2; ch++) {
                ov->trans_extra[ch][0] = (s40_anc_biquad_spec_t){ S40_ANC_BQ_LOW_SHELF, true, 160.0f, -6.0f, 0.707f };
                ov->trans_extra[ch][1] = (s40_anc_biquad_spec_t){ S40_ANC_BQ_PEAKING, true, 1800.0f, 4.5f, 1.1f };
                ov->trans_extra[ch][2] = (s40_anc_biquad_spec_t){ S40_ANC_BQ_HIGH_SHELF, true, 9000.0f, -4.0f, 0.707f };
            }
        }
        return;
    }
    if (g_smart.last_out.hood_mitigating && g_smart.last_out.hood_cut_db < -0.25f) {
        s40_anc_biquad_spec_t bq = { S40_ANC_BQ_HIGH_SHELF, true, 1200.0f, g_smart.last_out.hood_cut_db, 0.707f };
        ov->ff_slot0[0] = bq; ov->ff_slot0[1] = bq;
    }
    if (g_smart.last_out.hum_active && g_smart.last_out.hum_freq_hz >= 40u) {
        float freq = (float)g_smart.last_out.hum_freq_hz;
        float boost = g_smart.last_out.hum_boost_db;
        float scale = (freq <= 280.0f) ? 1.0f : (480.0f - freq) / 200.0f;
        if (scale < 0.25f) { scale = 0.25f; }
        s40_anc_biquad_spec_t bq = { S40_ANC_BQ_PEAKING, true, freq, boost * scale, g_smart.last_out.hum_q };
        ov->fb_extra[0][0] = bq; ov->fb_extra[1][0] = bq;
        if (g_smart.last_out.hum_freq_hz >= 260u && !ov->ff_slot0[0].enabled) {
            s40_anc_biquad_spec_t ff = { S40_ANC_BQ_PEAKING, true, freq, -boost, g_smart.last_out.hum_q };
            ov->ff_slot0[0] = ff; ov->ff_slot0[1] = ff;
        }
    }
}

static void push_hw_controls(s40_anc_mode_t mode, uint32_t now_ms, bool force)
{
    if (mode == S40_ANC_OFF) { g_smart.has_gains = false; g_smart.has_ovl = false; return; }
    if (g_smart.drc_dirty) { apply_drc_hw(); }
    if (s40_fit_calib_is_running()) { (void)s40_hal_anc_set_channel_gains_q14(0u, 0u, 0u, 0u); g_smart.has_gains = false; return; }

    uint16_t lff = g_smart.last_out.eff_lff_q14, rff = g_smart.last_out.eff_rff_q14;
    uint16_t lfb = g_smart.last_out.eff_lfb_q14, rfb = g_smart.last_out.eff_rfb_q14;
    if (mode == S40_ANC_ON && s40_anc_get_depth() != S40_ANC_DEPTH_DEEP &&
        g_smart.cfg.quiet_room_mode != S40_QR_MANUAL_GEEK) {
        uint16_t cap = s40_anc_get_fade_gain_q14();
        if (lff > cap) lff = cap; if (rff > cap) rff = cap;
        if (lfb > cap) lfb = cap; if (rfb > cap) rfb = cap;
    }
    if (force || !g_smart.has_gains || lff != g_smart.last_lff ||
        rff != g_smart.last_rff || lfb != g_smart.last_lfb || rfb != g_smart.last_rfb) {
        (void)s40_hal_anc_set_channel_gains_q14(lff, lfb, rff, rfb);
        g_smart.last_lff = lff; g_smart.last_rff = rff;
        g_smart.last_lfb = lfb; g_smart.last_rfb = rfb;
        g_smart.has_gains = true;
    }

    s40_anc_overlay_t ov;
    build_overlay(mode, &ov);
    if (force || !g_smart.has_ovl ||
        (memcmp(&ov, &g_smart.last_ovl, sizeof(ov)) != 0 &&
         (now_ms - g_smart.last_ovl_ms) >= S40_SMART_OVL_MIN_MS)) {
        (void)s40_hal_anc_set_overlay(&ov);
        g_smart.last_ovl = ov; g_smart.has_ovl = true; g_smart.last_ovl_ms = now_ms;
    }
}
static void end_speak_hold(bool restore_mode)
{
    if (!g_smart.speak_holding) { return; }
    g_smart.speak_holding = false;
    s40_hal_audio_set_media_duck_pct(0u);
    if (restore_mode) {
        (void)s40_anc_set_mode_raw(g_smart.speak_prior_mode, g_smart.speak_prior_depth, g_smart.speak_prior_wind);
    }
}

int s40_smart_anc_init(void)
{
    memset(&g_smart, 0, sizeof(g_smart));
    s40_smart_anc_dsp_cfg_defaults(&g_smart.cfg);
    s40_smart_anc_dsp_init(&g_smart.dsp, &g_smart.cfg);
    s40_fit_calib_init();
    g_smart.drc_dirty = true;
    g_smart.initialized = true;
    return S40_OK;
}

int s40_smart_anc_set_cfg(const s40_smart_anc_cfg_t *cfg)
{
    ensure_init();
    if (cfg == NULL || cfg->quiet_room_mode > S40_QR_AUTO ||
        cfg->manual_ff_q14 > 16384u || cfg->manual_fb_q14 > 16384u ||
        cfg->quiet_min_fb_pct < 10u || cfg->quiet_min_fb_pct > 100u ||
        cfg->wind_mode > S40_WIND_MANUAL_CUT || cfg->wind_sens > 100u ||
        cfg->hood_mode > S40_HOOD_ON || cfg->hood_sens > 100u || cfg->anti_shock_sens > 100u ||
        cfg->hum_interval_ms < 40u || cfg->hum_interval_ms > 2000u ||
        cfg->hum_max_boost_db_x10 < 10u || cfg->hum_max_boost_db_x10 > 60u ||
        cfg->hum_q_x10 < 20u || cfg->hum_q_x10 > 100u ||
        cfg->trans_profile > S40_TRANS_CUSTOM_GAIN || cfg->trans_gain_q14 > 24576u ||
        cfg->speak_sens > 100u || cfg->speak_hold_s < 2u || cfg->speak_hold_s > 20u ||
        cfg->speak_duck_pct > 90u) { return S40_ERR_ARG; }
    g_smart.cfg = *cfg;
    g_smart.cfg.anti_shock_en = (cfg->anti_shock_en != 0u) ? 1u : 0u;
    g_smart.cfg.hum_en = (cfg->hum_en != 0u) ? 1u : 0u;
    g_smart.cfg.speak_to_chat_en = (cfg->speak_to_chat_en != 0u) ? 1u : 0u;
    g_smart.drc_dirty = true;
    g_smart.cfg_dirty = true;
    return S40_OK;
}

void s40_smart_anc_get_cfg(s40_smart_anc_cfg_t *out_cfg) { ensure_init(); if (out_cfg != NULL) { *out_cfg = g_smart.cfg; } }

void s40_smart_anc_on_anc_mode_changed(uint8_t anc_mode, bool wind_noise_cancel)
{
    ensure_init();
    if (anc_mode == (uint8_t)S40_ANC_ADAPTIVE) { g_smart.cfg.quiet_room_mode = S40_QR_AUTO; }
    if (anc_mode != (uint8_t)S40_ANC_OFF) {
        if (wind_noise_cancel && g_smart.cfg.wind_mode == S40_WIND_OFF) { g_smart.cfg.wind_mode = S40_WIND_AUTO; }
        else if (!wind_noise_cancel && g_smart.cfg.wind_mode != S40_WIND_OFF) { g_smart.cfg.wind_mode = S40_WIND_OFF; }
    }
    g_smart.mode_changed = true; g_smart.cfg_dirty = true; g_smart.drc_dirty = true;
}

bool s40_smart_anc_tick(uint32_t now_ms)
{
    ensure_init();
    bool force_hw = false;
    if (g_smart.mode_changed) { g_smart.mode_changed = false; end_speak_hold(false); }
    if (g_smart.cfg_dirty) {
        g_smart.cfg_dirty = false;
        s40_smart_anc_dsp_set_cfg(&g_smart.dsp, &g_smart.cfg);
        if (g_smart.cfg.speak_to_chat_en == 0u) { end_speak_hold(true); }
        g_smart.has_gains = false; g_smart.has_ovl = false; force_hw = true;
    }
    s40_anc_mode_t mode = s40_anc_get_mode();
    bool in_call = s40_bt_audio_is_in_call();
    if (in_call && g_smart.speak_holding) { end_speak_hold(true); mode = s40_anc_get_mode(); }

    bool want_dma = (mode != S40_ANC_OFF) && !in_call;
    if (want_dma) { g_smart.dma_on = (s40_hal_anc_dma_enable(true) == S40_OK); }
    else if (g_smart.dma_on) { (void)s40_hal_anc_dma_enable(false); g_smart.dma_on = false; }

    bool anc_on = (mode == S40_ANC_ON || mode == S40_ANC_ADAPTIVE), trans_on = (mode == S40_ANC_TRANSPARENCY);
    s40_smart_anc_dsp_set_media_level(&g_smart.dsp, s40_hal_audio_get_playback_level_q15());
    bool fit_run = s40_fit_calib_is_running();
    size_t chunks = 0u;
    if (g_smart.dma_on) {
        int16_t lff[S40_SMART_DMA_CHUNK], lfb[S40_SMART_DMA_CHUNK], rff[S40_SMART_DMA_CHUNK], rfb[S40_SMART_DMA_CHUNK];
        while (chunks < S40_SMART_MAX_CHUNKS) {
            size_t got = s40_hal_anc_dma_read_4ch(lff, lfb, rff, rfb, S40_SMART_DMA_CHUNK);
            if (got == 0u) { break; }
            g_smart.dma_frames += (uint32_t)got;
            if (fit_run) { s40_fit_calib_feed_dma_4ch(lff, lfb, rff, rfb, got); }
            else { s40_smart_anc_dsp_process_4ch(&g_smart.dsp, lff, lfb, rff, rfb, got, anc_on, trans_on, &g_smart.last_out); }
            chunks++;
        }
    }
    if (chunks == 0u && !fit_run) { s40_smart_anc_dsp_process_4ch(&g_smart.dsp, NULL, NULL, NULL, NULL, 0u, anc_on, trans_on, &g_smart.last_out); }
    s40_fit_calib_tick(now_ms);

    if (!g_smart.speak_holding && g_smart.cfg.speak_to_chat_en != 0u &&
        g_smart.last_out.speak_active && anc_on && !in_call) {
        g_smart.speak_prior_mode = mode; g_smart.speak_prior_depth = s40_anc_get_depth();
        g_smart.speak_prior_wind = s40_anc_get_wind_noise_cancel(); g_smart.speak_holding = true;
        (void)s40_anc_set_mode_raw(S40_ANC_TRANSPARENCY, g_smart.speak_prior_depth, g_smart.speak_prior_wind);
        s40_hal_audio_set_media_duck_pct(g_smart.cfg.speak_duck_pct);
        mode = S40_ANC_TRANSPARENCY;
    } else if (g_smart.speak_holding && (!g_smart.last_out.speak_active || g_smart.cfg.speak_to_chat_en == 0u)) {
        end_speak_hold(true); mode = s40_anc_get_mode();
    }
    push_hw_controls(mode, now_ms, force_hw);

    s40_smart_anc_telem_t t; s40_fit_calib_status_t fit;
    s40_smart_anc_get_telem(&t); s40_fit_calib_get_status(&fit);
    uint16_t d_ff = (t.eff_ff_q14 > g_smart.last_evt_ff) ? (uint16_t)(t.eff_ff_q14 - g_smart.last_evt_ff) : (uint16_t)(g_smart.last_evt_ff - t.eff_ff_q14);
    uint16_t d_fb = (t.eff_fb_q14 > g_smart.last_evt_fb) ? (uint16_t)(t.eff_fb_q14 - g_smart.last_evt_fb) : (uint16_t)(g_smart.last_evt_fb - t.eff_fb_q14);
    bool flag_chg = (t.state_flags != g_smart.last_evt_flags || fit.fit_state != g_smart.last_evt_fit) && ((now_ms - g_smart.last_evt_ms) >= S40_SMART_EVT_MIN_MS);
    bool gain_chg = (d_ff >= 1024u || d_fb >= 1024u) && ((now_ms - g_smart.last_evt_ms) >= 1000u);
    if (!flag_chg && !gain_chg) { return false; }
    g_smart.last_evt_flags = t.state_flags; g_smart.last_evt_fit = fit.fit_state;
    g_smart.last_evt_ff = t.eff_ff_q14; g_smart.last_evt_fb = t.eff_fb_q14; g_smart.last_evt_ms = now_ms;
    return true;
}

void s40_smart_anc_get_telem(s40_smart_anc_telem_t *out)
{
    ensure_init();
    if (out == NULL) { return; }
    s40_fit_calib_status_t fit;
    s40_fit_calib_get_status(&fit);
    s40_anc_mode_t mode = s40_anc_get_mode();

    out->eff_ff_q14 = (uint16_t)(((uint32_t)g_smart.last_out.eff_lff_q14 + g_smart.last_out.eff_rff_q14) / 2u);
    out->eff_fb_q14 = (uint16_t)(((uint32_t)g_smart.last_out.eff_lfb_q14 + g_smart.last_out.eff_rfb_q14) / 2u);
    out->ambient_lf_db = g_smart.last_out.ambient_lf_db; out->ambient_hf_db = g_smart.last_out.ambient_hf_db;
    out->wind_level_pct = g_smart.last_out.wind_level_pct; out->hood_level_pct = g_smart.last_out.hood_level_pct;
    out->hum_freq_hz = g_smart.last_out.hum_freq_hz; out->hum_prominence_db_x10 = g_smart.last_out.hum_prominence_db_x10;
    out->state_flags = (uint8_t)(
        (g_smart.last_out.quiet_room_active ? S40_SMART_FLAG_QUIET_ACTIVE : 0u) |
        (g_smart.last_out.wind_mitigating ? S40_SMART_FLAG_WIND_ACTIVE : 0u) |
        (g_smart.last_out.hood_mitigating ? S40_SMART_FLAG_HOOD_ACTIVE : 0u) |
        (g_smart.last_out.hum_active ? S40_SMART_FLAG_HUM_ACTIVE : 0u) |
        ((g_smart.speak_holding || g_smart.last_out.speak_active) ? S40_SMART_FLAG_SPEAK_ACTIVE : 0u) |
        ((fit.comp_enabled && (fit.comp_l_db_x10 > 0u || fit.comp_r_db_x10 > 0u)) ? S40_SMART_FLAG_FIT_COMP : 0u) |
        (fit.ref_valid ? S40_SMART_FLAG_FIT_REF_VALID : 0u) |
        ((mode != S40_ANC_OFF && g_smart.cfg.anti_shock_en != 0u) ? S40_SMART_FLAG_SHOCK_ACTIVE : 0u));
    out->seal_l_pct = fit.seal_l_pct; out->seal_r_pct = fit.seal_r_pct;
    out->leak_l_db_x10 = fit.leak_l_db_x10; out->leak_r_db_x10 = fit.leak_r_db_x10;
    out->fit_comp_l_db_x10 = fit.comp_l_db_x10; out->fit_comp_r_db_x10 = fit.comp_r_db_x10;
    out->dma_frames = g_smart.dma_frames;
}
