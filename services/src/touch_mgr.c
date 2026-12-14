/*
 * Haylou S40 Clean-Slate Open Firmware — Right-Cup Capacitive Touch Manager (E2)
 *
 * Confirmed S40_A hardware: PB00 = P11_LPCTM0 ch 0 (1221 kHz idle -> 808 kHz
 * palm, delta = 413 kHz). Capacitive touch lowers oscillator frequency.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/touch_mgr.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/gpio.h"
#include "s40/hal/types.h"

#include <string.h>

#define S40_TOUCH_MIN_VALID_KHZ     100u
#define S40_TOUCH_MAX_VALID_KHZ     20000u
#define S40_TOUCH_SEED_MIN_KHZ      300u
#define S40_TOUCH_SEED_MAX_SPREAD_PCT 15u
#define S40_TOUCH_SEED_SAMPLES      4u
#define S40_TOUCH_MIN_PRESS_KHZ     45u
#define S40_TOUCH_MIN_PALM_FAST_KHZ 150u
#define S40_TOUCH_PALM_FAST_MS      120u
#define S40_TOUCH_TAP_MIN_MS        20u
#define S40_TOUCH_TAP_MAX_MS        380u
#define S40_TOUCH_LONG_HOLD_MS      800u
#define S40_TOUCH_STUCK_RECAL_MS    12000u
#define S40_TOUCH_DEBOUNCE_COUNT    2u

typedef struct {
    bool               initialized;
    s40_touch_cfg_t    cfg;
    s40_touch_evt_cb_t cb;
    uint32_t           seed_sum;
    uint16_t           seed_min;
    uint16_t           seed_max;
    uint8_t            seed_cnt;
    bool               seeded;
    uint32_t           baseline_q8;
    uint16_t           last_khz;
    int16_t            last_delta;
    uint16_t           press_thr;
    uint8_t            press_streak;
    uint8_t            release_streak;
    bool               touched;
    bool               long_fired;
    bool               palm_active;
    bool               moisture_recal;
    uint16_t           recal_count;
    uint32_t           touch_down_ms;
    s40_anc_mode_t     prior_mode;
    s40_anc_depth_t    prior_depth;
    bool               prior_wind;
} s40_touch_ctx_t;

static s40_touch_ctx_t g_touch;

static void touch_defaults(s40_touch_cfg_t *c)
{
    c->enabled         = true;
    c->palm_trans_en   = true;
    c->tap_en          = true;
    c->palm_duck_media = true;
    c->palm_duck_pct   = S40_TOUCH_DEFAULT_PALM_DUCK_PCT;
    c->palm_hold_ms    = S40_TOUCH_DEFAULT_PALM_HOLD_MS;
}

static void ensure_init(void)
{
    if (!g_touch.initialized) {
        s40_touch_mgr_init(NULL);
    }
}

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void emit_evt(s40_touch_evt_t evt)
{
    if (evt != S40_TOUCH_EVT_NONE && g_touch.cb != NULL) {
        g_touch.cb(evt);
    }
}

static void start_palm(void)
{
    if (g_touch.palm_active) {
        return;
    }
    g_touch.prior_mode  = s40_anc_get_mode();
    g_touch.prior_depth = s40_anc_get_depth();
    g_touch.prior_wind  = s40_anc_get_wind_noise_cancel();
    g_touch.palm_active = true;

    if (g_touch.cfg.palm_duck_media && g_touch.cfg.palm_duck_pct > 0u) {
        s40_hal_audio_set_media_duck_pct(g_touch.cfg.palm_duck_pct);
    }
    if (g_touch.prior_mode != S40_ANC_TRANSPARENCY) {
        (void)s40_anc_set_mode_raw(S40_ANC_TRANSPARENCY, g_touch.prior_depth, g_touch.prior_wind);
    }
}

static void end_palm(bool restore_mode)
{
    if (!g_touch.palm_active) {
        return;
    }
    g_touch.palm_active = false;
    s40_hal_audio_set_media_duck_pct(0u);
    if (restore_mode && g_touch.prior_mode != S40_ANC_TRANSPARENCY) {
        (void)s40_anc_set_mode_raw(g_touch.prior_mode, g_touch.prior_depth, g_touch.prior_wind);
    }
}

void s40_touch_mgr_init(s40_touch_evt_cb_t cb)
{
    memset(&g_touch, 0, sizeof(g_touch));
    touch_defaults(&g_touch.cfg);
    g_touch.cb          = cb;
    g_touch.initialized = true;
}

int s40_touch_mgr_set_cfg(const s40_touch_cfg_t *cfg)
{
    ensure_init();
    if (cfg == NULL || cfg->palm_duck_pct > 100u ||
        cfg->palm_hold_ms < 100u || cfg->palm_hold_ms > 2000u) {
        return S40_ERR_ARG;
    }
    g_touch.cfg = *cfg;
    if (!g_touch.cfg.enabled || !g_touch.cfg.palm_trans_en) {
        end_palm(true);
    }
    if (!g_touch.cfg.enabled) {
        g_touch.touched        = false;
        g_touch.press_streak   = 0u;
        g_touch.release_streak = 0u;
    }
    return S40_OK;
}

void s40_touch_mgr_get_cfg(s40_touch_cfg_t *out_cfg)
{
    ensure_init();
    if (out_cfg != NULL) {
        *out_cfg = g_touch.cfg;
    }
}

uint8_t s40_touch_mgr_get_flags_byte(void)
{
    ensure_init();
    return (uint8_t)((g_touch.cfg.enabled ? S40_TOUCH_FLAG_ENABLED : 0u) |
                     (g_touch.cfg.palm_trans_en ? S40_TOUCH_FLAG_PALM_TRANS : 0u) |
                     (g_touch.cfg.tap_en ? S40_TOUCH_FLAG_TAP : 0u) |
                     (g_touch.cfg.palm_duck_media ? S40_TOUCH_FLAG_PALM_DUCK_MEDIA : 0u));
}

void s40_touch_mgr_set_flags_byte(uint8_t flags, uint16_t palm_hold_ms, uint8_t palm_duck_pct)
{
    ensure_init();
    s40_touch_cfg_t c = {
        .enabled         = (flags & S40_TOUCH_FLAG_ENABLED) != 0u,
        .palm_trans_en   = (flags & S40_TOUCH_FLAG_PALM_TRANS) != 0u,
        .tap_en          = (flags & S40_TOUCH_FLAG_TAP) != 0u,
        .palm_duck_media = (flags & S40_TOUCH_FLAG_PALM_DUCK_MEDIA) != 0u,
        .palm_duck_pct   = (palm_duck_pct > 100u) ? 100u : palm_duck_pct,
        .palm_hold_ms    = clamp_u16(palm_hold_ms, 100u, 2000u)
    };
    (void)s40_touch_mgr_set_cfg(&c);
}

s40_touch_evt_t s40_touch_mgr_feed_khz(uint16_t sample_khz, uint32_t now_ms)
{
    ensure_init();
    if (!g_touch.cfg.enabled) {
        return S40_TOUCH_EVT_NONE;
    }
    if (sample_khz < S40_TOUCH_MIN_VALID_KHZ || sample_khz > S40_TOUCH_MAX_VALID_KHZ) {
        return S40_TOUCH_EVT_NONE;
    }
    g_touch.last_khz = sample_khz;

    if (!g_touch.seeded) {
        if (sample_khz < S40_TOUCH_SEED_MIN_KHZ) {
            g_touch.seed_sum = 0u;
            g_touch.seed_min = 0u;
            g_touch.seed_max = 0u;
            g_touch.seed_cnt = 0u;
            return S40_TOUCH_EVT_NONE;
        }
        if (g_touch.seed_cnt == 0u) {
            g_touch.seed_min = sample_khz;
            g_touch.seed_max = sample_khz;
        } else {
            if (sample_khz < g_touch.seed_min) { g_touch.seed_min = sample_khz; }
            if (sample_khz > g_touch.seed_max) { g_touch.seed_max = sample_khz; }
        }
        g_touch.seed_sum += sample_khz;
        g_touch.seed_cnt++;
        if (g_touch.seed_cnt >= S40_TOUCH_SEED_SAMPLES) {
            const uint32_t spread = (uint32_t)(g_touch.seed_max - g_touch.seed_min);
            if (spread * 100u < (uint32_t)g_touch.seed_max * S40_TOUCH_SEED_MAX_SPREAD_PCT) {
                uint32_t avg = (g_touch.seed_sum + (S40_TOUCH_SEED_SAMPLES / 2u)) /
                               S40_TOUCH_SEED_SAMPLES;
                g_touch.baseline_q8 = avg << 8u;
                g_touch.seeded      = true;
            } else {
                /* Unstable cold-start window: restart seeding from latest valid sample */
                g_touch.seed_sum = sample_khz;
                g_touch.seed_min = sample_khz;
                g_touch.seed_max = sample_khz;
                g_touch.seed_cnt = 1u;
            }
        }
        return S40_TOUCH_EVT_NONE;
    }

    uint16_t base_khz   = (uint16_t)((g_touch.baseline_q8 + 128u) >> 8u);
    int32_t  delta      = (int32_t)base_khz - (int32_t)sample_khz;
    g_touch.last_delta  = (delta > 32767) ? 32767 : ((delta < -32768) ? -32768 : (int16_t)delta);

    uint16_t press_thr = (uint16_t)(base_khz / 20u);
    if (press_thr < S40_TOUCH_MIN_PRESS_KHZ) { press_thr = S40_TOUCH_MIN_PRESS_KHZ; }
    uint16_t release_thr   = (uint16_t)(((uint32_t)press_thr * 55u) / 100u);
    uint16_t palm_fast_thr = (uint16_t)(base_khz / 7u);
    if (palm_fast_thr < S40_TOUCH_MIN_PALM_FAST_KHZ) { palm_fast_thr = S40_TOUCH_MIN_PALM_FAST_KHZ; }
    g_touch.press_thr = press_thr;

    bool in_call = s40_bt_audio_is_in_call();
    if (in_call && g_touch.palm_active) {
        end_palm(true);
        emit_evt(S40_TOUCH_EVT_PALM_END);
        return S40_TOUCH_EVT_PALM_END;
    }

    s40_touch_evt_t evt = S40_TOUCH_EVT_NONE;
    if (!g_touch.touched) {
        if (delta >= (int32_t)press_thr) {
            g_touch.press_streak++;
            if (g_touch.press_streak >= S40_TOUCH_DEBOUNCE_COUNT) {
                g_touch.touched        = true;
                g_touch.long_fired     = false;
                g_touch.moisture_recal = false;
                g_touch.touch_down_ms  = now_ms;
                g_touch.release_streak = 0u;
            }
        } else {
            g_touch.press_streak = 0u;
            int32_t sample_q8 = (int32_t)((uint32_t)sample_khz << 8u);
            int32_t err_q8    = sample_q8 - (int32_t)g_touch.baseline_q8;
            if (sample_khz > (uint16_t)(base_khz + 20u)) {
                g_touch.baseline_q8 = (uint32_t)((int32_t)g_touch.baseline_q8 + (err_q8 >> 2));
                g_touch.moisture_recal = false;
            } else if (delta < (int32_t)(release_thr / 2u)) {
                g_touch.baseline_q8 = (uint32_t)((int32_t)g_touch.baseline_q8 + (err_q8 >> 6));
            }
        }
        return S40_TOUCH_EVT_NONE;
    }

    /* Currently touched */
    uint32_t held_ms = now_ms - g_touch.touch_down_ms;
    if (delta <= (int32_t)release_thr) {
        g_touch.release_streak++;
        if (g_touch.release_streak >= S40_TOUCH_DEBOUNCE_COUNT) {
            g_touch.touched      = false;
            g_touch.press_streak = 0u;
            if (g_touch.palm_active) {
                end_palm(true);
                evt = S40_TOUCH_EVT_PALM_END;
            } else if (g_touch.cfg.tap_en && !g_touch.long_fired &&
                       held_ms >= S40_TOUCH_TAP_MIN_MS && held_ms <= S40_TOUCH_TAP_MAX_MS) {
                evt = S40_TOUCH_EVT_SHORT_TAP;
            }
            emit_evt(evt);
            return evt;
        }
        return S40_TOUCH_EVT_NONE;
    }

    g_touch.release_streak = 0u;
    if (held_ms >= S40_TOUCH_STUCK_RECAL_MS) {
        bool was_palm = g_touch.palm_active;
        end_palm(true);
        g_touch.baseline_q8    = (uint32_t)sample_khz << 8u;
        g_touch.touched        = false;
        g_touch.press_streak   = 0u;
        g_touch.moisture_recal = true;
        g_touch.recal_count++;
        if (was_palm) {
            evt = S40_TOUCH_EVT_PALM_END;
            emit_evt(evt);
        }
        return evt;
    }

    if (g_touch.cfg.palm_trans_en && !g_touch.palm_active && !in_call) {
        bool fast_palm = (delta >= (int32_t)palm_fast_thr && held_ms >= S40_TOUCH_PALM_FAST_MS);
        bool hold_palm = (held_ms >= g_touch.cfg.palm_hold_ms);
        if (fast_palm || hold_palm) {
            start_palm();
            evt = S40_TOUCH_EVT_PALM_START;
            emit_evt(evt);
        }
    } else if (!g_touch.cfg.palm_trans_en && !g_touch.long_fired && held_ms >= S40_TOUCH_LONG_HOLD_MS) {
        g_touch.long_fired = true;
        evt = S40_TOUCH_EVT_LONG_HOLD;
        emit_evt(evt);
    }
    return evt;
}

s40_touch_evt_t s40_touch_mgr_tick(uint32_t now_ms)
{
    ensure_init();
    if (!g_touch.cfg.enabled) {
        return S40_TOUCH_EVT_NONE;
    }
    uint16_t khz = 0u;
    if (!s40_hal_touch_read_lpctmu_khz(S40_TOUCH_LPCTMU_CH_RIGHT_CUP, &khz)) {
        return S40_TOUCH_EVT_NONE;
    }
    return s40_touch_mgr_feed_khz(khz, now_ms);
}

bool s40_touch_mgr_is_palm_active(void) { return g_touch.palm_active; }
void s40_touch_mgr_cancel_palm(bool restore_mode) { end_palm(restore_mode); }

void s40_touch_mgr_get_diag(s40_touch_diag_t *out_diag)
{
    ensure_init();
    if (out_diag == NULL) { return; }
    out_diag->baseline_khz   = g_touch.seeded ? (uint16_t)((g_touch.baseline_q8 + 128u) >> 8u) : 0u;
    out_diag->last_khz       = g_touch.last_khz;
    out_diag->last_delta_khz = g_touch.last_delta;
    out_diag->press_thr_khz  = g_touch.press_thr;
    out_diag->seeded         = g_touch.seeded;
    out_diag->touched        = g_touch.touched;
    out_diag->palm_active    = g_touch.palm_active;
    out_diag->moisture_recal = g_touch.moisture_recal;
    out_diag->recal_count    = g_touch.recal_count;
}
