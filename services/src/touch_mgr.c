/*
 * Phon S40 Firmware — Right-Cup Capacitive Touch Manager (E2)
 *
 * Confirmed PHON_A hardware: PB00 = P11_LPCTM0 ch 0 (1221 kHz idle -> 808 kHz
 * palm, delta = 413 kHz). Capacitive touch lowers oscillator frequency.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/touch_mgr.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/gpio.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_TOUCH_MIN_VALID_KHZ     100u
#define PHON_TOUCH_MAX_VALID_KHZ     20000u
#define PHON_TOUCH_SEED_MIN_KHZ      300u
#define PHON_TOUCH_SEED_MAX_SPREAD_PCT 15u
#define PHON_TOUCH_SEED_SAMPLES      4u
#define PHON_TOUCH_MIN_PRESS_KHZ     45u
#define PHON_TOUCH_MIN_PALM_FAST_KHZ 150u
#define PHON_TOUCH_PALM_FAST_MS      120u
#define PHON_TOUCH_TAP_MIN_MS        20u
#define PHON_TOUCH_TAP_MAX_MS        380u
#define PHON_TOUCH_LONG_HOLD_MS      800u
#define PHON_TOUCH_STUCK_RECAL_MS    12000u
#define PHON_TOUCH_DEBOUNCE_COUNT    2u

typedef struct {
    bool               initialized;
    phon_touch_cfg_t    cfg;
    phon_touch_evt_cb_t cb;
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
    phon_anc_mode_t     prior_mode;
    phon_anc_depth_t    prior_depth;
    bool               prior_wind;
} phon_touch_ctx_t;

static phon_touch_ctx_t g_touch;

static void touch_defaults(phon_touch_cfg_t *c)
{
    c->enabled         = true;
    c->palm_trans_en   = true;
    c->tap_en          = true;
    c->palm_duck_media = true;
    c->palm_duck_pct   = PHON_TOUCH_DEFAULT_PALM_DUCK_PCT;
    c->palm_hold_ms    = PHON_TOUCH_DEFAULT_PALM_HOLD_MS;
}

static void ensure_init(void)
{
    if (!g_touch.initialized) {
        phon_touch_mgr_init(NULL);
    }
}

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void emit_evt(phon_touch_evt_t evt)
{
    if (evt != PHON_TOUCH_EVT_NONE && g_touch.cb != NULL) {
        g_touch.cb(evt);
    }
}

static void start_palm(void)
{
    if (g_touch.palm_active) {
        return;
    }
    g_touch.prior_mode  = phon_anc_get_mode();
    g_touch.prior_depth = phon_anc_get_depth();
    g_touch.prior_wind  = phon_anc_get_wind_noise_cancel();
    g_touch.palm_active = true;

    if (g_touch.cfg.palm_duck_media && g_touch.cfg.palm_duck_pct > 0u) {
        phon_hal_audio_set_media_duck_pct(g_touch.cfg.palm_duck_pct);
    }
    if (g_touch.prior_mode != PHON_ANC_TRANSPARENCY) {
        (void)phon_anc_set_mode_raw(PHON_ANC_TRANSPARENCY, g_touch.prior_depth, g_touch.prior_wind);
    }
}

static void end_palm(bool restore_mode)
{
    if (!g_touch.palm_active) {
        return;
    }
    g_touch.palm_active = false;
    phon_hal_audio_set_media_duck_pct(0u);
    if (restore_mode && g_touch.prior_mode != PHON_ANC_TRANSPARENCY) {
        (void)phon_anc_set_mode_raw(g_touch.prior_mode, g_touch.prior_depth, g_touch.prior_wind);
    }
}

void phon_touch_mgr_init(phon_touch_evt_cb_t cb)
{
    memset(&g_touch, 0, sizeof(g_touch));
    touch_defaults(&g_touch.cfg);
    g_touch.cb          = cb;
    g_touch.initialized = true;
}

int phon_touch_mgr_set_cfg(const phon_touch_cfg_t *cfg)
{
    ensure_init();
    if (cfg == NULL || cfg->palm_duck_pct > 100u ||
        cfg->palm_hold_ms < 100u || cfg->palm_hold_ms > 2000u) {
        return PHON_ERR_ARG;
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
    return PHON_OK;
}

void phon_touch_mgr_get_cfg(phon_touch_cfg_t *out_cfg)
{
    ensure_init();
    if (out_cfg != NULL) {
        *out_cfg = g_touch.cfg;
    }
}

uint8_t phon_touch_mgr_get_flags_byte(void)
{
    ensure_init();
    return (uint8_t)((g_touch.cfg.enabled ? PHON_TOUCH_FLAG_ENABLED : 0u) |
                     (g_touch.cfg.palm_trans_en ? PHON_TOUCH_FLAG_PALM_TRANSPARENCY : 0u) |
                     (g_touch.cfg.tap_en ? PHON_TOUCH_FLAG_TAP_ENABLED : 0u) |
                     (g_touch.cfg.palm_duck_media ? PHON_TOUCH_FLAG_PALM_DUCK_MEDIA : 0u));
}

void phon_touch_mgr_set_flags_byte(uint8_t flags, uint16_t palm_hold_ms, uint8_t palm_duck_pct)
{
    ensure_init();
    phon_touch_cfg_t c = {
        .enabled         = (flags & PHON_TOUCH_FLAG_ENABLED) != 0u,
        .palm_trans_en   = (flags & PHON_TOUCH_FLAG_PALM_TRANSPARENCY) != 0u,
        .tap_en          = (flags & PHON_TOUCH_FLAG_TAP_ENABLED) != 0u,
        .palm_duck_media = (flags & PHON_TOUCH_FLAG_PALM_DUCK_MEDIA) != 0u,
        .palm_duck_pct   = (palm_duck_pct > 100u) ? 100u : palm_duck_pct,
        .palm_hold_ms    = clamp_u16(palm_hold_ms, 100u, 2000u)
    };
    (void)phon_touch_mgr_set_cfg(&c);
}

phon_touch_evt_t phon_touch_mgr_feed_khz(uint16_t sample_khz, uint32_t now_ms)
{
    ensure_init();
    if (!g_touch.cfg.enabled) {
        return PHON_TOUCH_EVT_NONE;
    }
    if (sample_khz < PHON_TOUCH_MIN_VALID_KHZ || sample_khz > PHON_TOUCH_MAX_VALID_KHZ) {
        return PHON_TOUCH_EVT_NONE;
    }
    g_touch.last_khz = sample_khz;

    if (!g_touch.seeded) {
        if (sample_khz < PHON_TOUCH_SEED_MIN_KHZ) {
            g_touch.seed_sum = 0u;
            g_touch.seed_min = 0u;
            g_touch.seed_max = 0u;
            g_touch.seed_cnt = 0u;
            return PHON_TOUCH_EVT_NONE;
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
        if (g_touch.seed_cnt >= PHON_TOUCH_SEED_SAMPLES) {
            const uint32_t spread = (uint32_t)(g_touch.seed_max - g_touch.seed_min);
            if (spread * 100u < (uint32_t)g_touch.seed_max * PHON_TOUCH_SEED_MAX_SPREAD_PCT) {
                uint32_t avg = (g_touch.seed_sum + (PHON_TOUCH_SEED_SAMPLES / 2u)) /
                               PHON_TOUCH_SEED_SAMPLES;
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
        return PHON_TOUCH_EVT_NONE;
    }

    uint16_t base_khz   = (uint16_t)((g_touch.baseline_q8 + 128u) >> 8u);
    int32_t  delta      = (int32_t)base_khz - (int32_t)sample_khz;
    g_touch.last_delta  = (delta > 32767) ? 32767 : ((delta < -32768) ? -32768 : (int16_t)delta);

    uint16_t press_thr = (uint16_t)(base_khz / 20u);
    if (press_thr < PHON_TOUCH_MIN_PRESS_KHZ) { press_thr = PHON_TOUCH_MIN_PRESS_KHZ; }
    uint16_t release_thr   = (uint16_t)(((uint32_t)press_thr * 55u) / 100u);
    uint16_t palm_fast_thr = (uint16_t)(base_khz / 7u);
    if (palm_fast_thr < PHON_TOUCH_MIN_PALM_FAST_KHZ) { palm_fast_thr = PHON_TOUCH_MIN_PALM_FAST_KHZ; }
    g_touch.press_thr = press_thr;

    bool in_call = phon_bt_audio_is_in_call();
    if (in_call && g_touch.palm_active) {
        end_palm(true);
        emit_evt(PHON_TOUCH_EVT_PALM_END);
        return PHON_TOUCH_EVT_PALM_END;
    }

    phon_touch_evt_t evt = PHON_TOUCH_EVT_NONE;
    if (!g_touch.touched) {
        if (delta >= (int32_t)press_thr) {
            g_touch.press_streak++;
            if (g_touch.press_streak >= PHON_TOUCH_DEBOUNCE_COUNT) {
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
        return PHON_TOUCH_EVT_NONE;
    }

    /* Currently touched */
    uint32_t held_ms = now_ms - g_touch.touch_down_ms;
    if (delta <= (int32_t)release_thr) {
        g_touch.release_streak++;
        if (g_touch.release_streak >= PHON_TOUCH_DEBOUNCE_COUNT) {
            g_touch.touched      = false;
            g_touch.press_streak = 0u;
            if (g_touch.palm_active) {
                end_palm(true);
                evt = PHON_TOUCH_EVT_PALM_END;
            } else if (g_touch.cfg.tap_en && !g_touch.long_fired &&
                       held_ms >= PHON_TOUCH_TAP_MIN_MS && held_ms <= PHON_TOUCH_TAP_MAX_MS) {
                evt = PHON_TOUCH_EVT_SHORT_TAP;
            }
            emit_evt(evt);
            return evt;
        }
        return PHON_TOUCH_EVT_NONE;
    }

    g_touch.release_streak = 0u;
    if (held_ms >= PHON_TOUCH_STUCK_RECAL_MS) {
        bool was_palm = g_touch.palm_active;
        end_palm(true);
        g_touch.baseline_q8    = (uint32_t)sample_khz << 8u;
        g_touch.touched        = false;
        g_touch.press_streak   = 0u;
        g_touch.moisture_recal = true;
        g_touch.recal_count++;
        if (was_palm) {
            evt = PHON_TOUCH_EVT_PALM_END;
            emit_evt(evt);
        }
        return evt;
    }

    if (g_touch.cfg.palm_trans_en && !g_touch.palm_active && !in_call) {
        bool fast_palm = (delta >= (int32_t)palm_fast_thr && held_ms >= PHON_TOUCH_PALM_FAST_MS);
        bool hold_palm = (held_ms >= g_touch.cfg.palm_hold_ms);
        if (fast_palm || hold_palm) {
            start_palm();
            evt = PHON_TOUCH_EVT_PALM_START;
            emit_evt(evt);
        }
    } else if (!g_touch.cfg.palm_trans_en && !g_touch.long_fired && held_ms >= PHON_TOUCH_LONG_HOLD_MS) {
        g_touch.long_fired = true;
        evt = PHON_TOUCH_EVT_LONG_HOLD;
        emit_evt(evt);
    }
    return evt;
}

phon_touch_evt_t phon_touch_mgr_tick(uint32_t now_ms)
{
    ensure_init();
    if (!g_touch.cfg.enabled) {
        return PHON_TOUCH_EVT_NONE;
    }
    uint16_t khz = 0u;
    if (!phon_hal_touch_read_lpctmu_khz(PHON_TOUCH_LPCTMU_CH_RIGHT_CUP, &khz)) {
        return PHON_TOUCH_EVT_NONE;
    }
    return phon_touch_mgr_feed_khz(khz, now_ms);
}

bool phon_touch_mgr_is_palm_active(void) { return g_touch.palm_active; }
void phon_touch_mgr_cancel_palm(bool restore_mode) { end_palm(restore_mode); }

void phon_touch_mgr_get_diag(phon_touch_diag_t *out_diag)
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
