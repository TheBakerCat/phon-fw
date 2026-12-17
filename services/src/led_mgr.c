/*
 * Phon S40 Firmware — Bi-Color Red/White LED Manager (F2)
 *
 * Drives PC03 (Red) and PB04 (White) with strict High-Z OFF in OFF_SILENT and
 * idle states, auto-heals zero color_mask when active, plays a crisp 320 ms
 * confirmation double-blink on runtime mode changes, and distinguishes all 4
 * modes (OFF_SILENT, MINIMAL stealth, STANDARD 5 s connected pulse, CHARGING_ONLY).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/led_mgr.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/gpio.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_LED_FULL_DONE_SHOW_MS   3000u
#define PHON_LED_FIND_ME_DEFAULT_MS  15000u
#define PHON_LED_PREVIEW_TOTAL_MS    320u
#define PHON_LED_CONN_POLL_MS        1000u

typedef struct {
    bool              initialized;
    phon_led_cfg_t     cfg;
    bool              connected;
    bool              conn_override;
    bool              conn_polled;
    uint32_t          last_conn_poll_ms;
    bool              pairing;
    bool              vbus_present;
    bool              full_latched;
    bool              full_shown;
    uint32_t          full_start_ms;
    uint8_t           low_bat_level;
    bool              find_me_active;
    uint32_t          find_me_start_ms;
    uint32_t          find_me_dur_ms;
    bool              preview_pending;
    bool              preview_active;
    uint32_t          preview_start_ms;
    phon_led_fx_t      fx_pending;
    phon_led_fx_t      fx_active;
    uint32_t          fx_start_ms;
    phon_led_pattern_t active_pat;
    uint32_t          pat_start_ms;
    bool              raw_red;
    bool              raw_white;
    uint16_t          pwm_red;
    uint16_t          pwm_white;
    bool              hw_synced;
    bool              manual_override;
} phon_led_ctx_t;

static phon_led_ctx_t g_led;

/* 33-point CIE/gamma-2.2 perceptual brightness LUT: round(10000 * (i/32)^2.2). */
static const uint16_t k_led_gamma22[33] = {
       0u,    5u,   22u,   54u,  102u,  167u,  249u,  350u,
     470u,  609u,  768u,  948u, 1148u, 1370u, 1613u, 1879u,
    2167u, 2478u, 2813u, 3171u, 3553u, 3960u, 4391u, 4847u,
    5329u, 5836u, 6369u, 6929u, 7515u, 8128u, 8769u, 9437u,
    10000u
};

static uint16_t led_gamma22_q10k(uint16_t lin_q10k)
{
    if (lin_q10k == 0u) { return 0u; }
    if (lin_q10k >= PHON_HAL_LED_PWM_MAX) { return PHON_HAL_LED_PWM_MAX; }
    const uint32_t scaled = (uint32_t)lin_q10k * 32u;
    const uint32_t idx    = scaled / PHON_HAL_LED_PWM_MAX;
    const uint32_t frac   = scaled % PHON_HAL_LED_PWM_MAX;
    if (idx >= 32u) { return PHON_HAL_LED_PWM_MAX; }
    const uint32_t a = k_led_gamma22[idx];
    const uint32_t b = k_led_gamma22[idx + 1u];
    uint32_t out = a + (((b - a) * frac + (PHON_HAL_LED_PWM_MAX / 2u)) / PHON_HAL_LED_PWM_MAX);
    /* No artificial floor clamp: allow smooth hardware fade all the way down to 1/6000 tick -> 0. */
    return (out > PHON_HAL_LED_PWM_MAX) ? PHON_HAL_LED_PWM_MAX : (uint16_t)out;
}

static uint16_t led_smoothstep_q10k(uint32_t num, uint32_t den)
{
    if (den == 0u || num >= den) { return PHON_HAL_LED_PWM_MAX; }
    if (num == 0u) { return 0u; }
    /* Smoothstep 3u^2 - 2u^3 in 10-bit fixed point (0..1024) -> 0..10000. */
    const uint32_t u  = (num * 1024u) / den;
    const uint32_t u2 = (u * u) >> 10u;
    const uint32_t s  = (u2 * (3072u - (2u * u))) >> 10u;
    return (uint16_t)((s * PHON_HAL_LED_PWM_MAX + 512u) >> 10u);
}

static uint16_t led_soft_pulse_env(uint32_t ph, uint32_t dur_ms,
                                   uint32_t rise_ms, uint32_t fall_ms)
{
    if (ph >= dur_ms || dur_ms == 0u) { return 0u; }
    if (rise_ms > 0u && ph < rise_ms) {
        /* Subtle 4% spark at ph==0 so short pulses respond on the first tick,
         * while falling edge fades seamlessly all the way to 0 (no bottom stall). */
        const uint32_t ramp = led_smoothstep_q10k(ph, rise_ms);
        return (uint16_t)(400u + ((ramp * 9600u) / PHON_HAL_LED_PWM_MAX));
    }
    if (fall_ms > 0u && ph > (dur_ms - fall_ms)) {
        return led_smoothstep_q10k(dur_ms - ph, fall_ms);
    }
    return PHON_HAL_LED_PWM_MAX;
}

static uint16_t led_breath_env(uint32_t ph, uint32_t active_ms)
{
    if (ph >= active_ms || active_ms < 2u) { return 0u; }
    const uint32_t half = active_ms / 2u;
    if (ph < half) {
        return led_smoothstep_q10k(ph, half);
    }
    return led_smoothstep_q10k(active_ms - ph, active_ms - half);
}

static uint32_t led_fx_duration_ms(phon_led_fx_t fx)
{
    switch (fx) {
    case PHON_LED_FX_POWER_ON:     return 860u;
    case PHON_LED_FX_POWER_OFF:    return 600u;
    case PHON_LED_FX_CONNECTED:    return 560u;
    case PHON_LED_FX_DISCONNECTED: return 440u;
    default:                      return 0u;
    }
}

static void ensure_init(void)
{
    if (!g_led.initialized) {
        phon_led_mgr_init();
    }
}

static void pick_prefer_white(bool *red, bool *white)
{
    if ((g_led.cfg.color_mask & PHON_LED_COLOR_WHITE) != 0u) {
        *white = true;
    } else if ((g_led.cfg.color_mask & PHON_LED_COLOR_RED) != 0u) {
        *red = true;
    }
}

static void pick_prefer_red(bool *red, bool *white)
{
    if ((g_led.cfg.color_mask & PHON_LED_COLOR_RED) != 0u) {
        *red = true;
    } else if ((g_led.cfg.color_mask & PHON_LED_COLOR_WHITE) != 0u) {
        *white = true;
    }
}

static void apply_hw_pwm(uint16_t red_lin, uint16_t white_lin)
{
    if ((g_led.cfg.color_mask & PHON_LED_COLOR_RED) == 0u) {
        red_lin = 0u;
    }
    if ((g_led.cfg.color_mask & PHON_LED_COLOR_WHITE) == 0u) {
        white_lin = 0u;
    }
    if (g_led.cfg.brightness_pct == 0u) {
        red_lin   = 0u;
        white_lin = 0u;
    }
    /* Strictly single color at any instant (White = link/power-on, Red = charging/alerts). */
    if (red_lin > 0u && white_lin > 0u) {
        red_lin = 0u;
    }
    const uint16_t red_scaled   = (uint16_t)(((uint32_t)red_lin   * g_led.cfg.brightness_pct + 50u) / 100u);
    const uint16_t white_scaled = (uint16_t)(((uint32_t)white_lin * g_led.cfg.brightness_pct + 50u) / 100u);
    const uint16_t red_pwm   = led_gamma22_q10k(red_scaled);
    const uint16_t white_pwm = led_gamma22_q10k(white_scaled);

    if (!g_led.hw_synced || red_pwm != g_led.pwm_red || white_pwm != g_led.pwm_white) {
        g_led.pwm_red   = red_pwm;
        g_led.pwm_white = white_pwm;
        g_led.raw_red   = (red_pwm > 0u);
        g_led.raw_white = (white_pwm > 0u);
        g_led.hw_synced = true;
        phon_hal_led_set_pwm(red_pwm, white_pwm);
    }
}

static void pick_level_prefer_white(uint16_t level, uint16_t *red, uint16_t *white)
{
    bool r = false, w = false;
    pick_prefer_white(&r, &w);
    if (r) { *red = level; }
    if (w) { *white = level; }
}

static void pick_level_prefer_red(uint16_t level, uint16_t *red, uint16_t *white)
{
    bool r = false, w = false;
    pick_prefer_red(&r, &w);
    if (r) { *red = level; }
    if (w) { *white = level; }
}

static void poll_bt_connection_if_needed(uint32_t now_ms)
{
    if (g_led.conn_override) {
        return;
    }
    if (g_led.conn_polled && (now_ms - g_led.last_conn_poll_ms) < PHON_LED_CONN_POLL_MS) {
        return;
    }
    g_led.conn_polled       = true;
    g_led.last_conn_poll_ms = now_ms;

    bool any_conn = false;
    phon_bt_host_info_t hosts[PHON_BT_MAX_HOSTS];
    uint8_t cnt = phon_hal_bt_multipoint_get_hosts(hosts, PHON_BT_MAX_HOSTS, NULL);
    for (uint8_t i = 0u; i < cnt && i < PHON_BT_MAX_HOSTS; i++) {
        if ((hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
            any_conn = true;
            break;
        }
    }
    if (!any_conn) {
        phon_ble_diag_t ble;
        memset(&ble, 0, sizeof(ble));
        if (phon_hal_ble_diag(&ble) && ble.connected) {
            any_conn = true;
        }
    }
    g_led.connected = any_conn;
}

static phon_led_pattern_t resolve_pattern(uint32_t now_ms)
{
    if (g_led.cfg.mode == (uint8_t)PHON_LED_MODE_OFF_SILENT || g_led.cfg.brightness_pct == 0u) {
        return PHON_LED_PAT_IDLE;
    }

    if (g_led.find_me_active) {
        if ((now_ms - g_led.find_me_start_ms) >= g_led.find_me_dur_ms) {
            g_led.find_me_active = false;
        } else if (g_led.cfg.mode != (uint8_t)PHON_LED_MODE_CHARGING_ONLY) {
            return PHON_LED_PAT_FIND_ME;
        }
    }

    if (g_led.cfg.mode != (uint8_t)PHON_LED_MODE_CHARGING_ONLY) {
        if (g_led.pairing) {
            return PHON_LED_PAT_PAIRING;
        }
        if (g_led.low_bat_level >= 2u && !g_led.vbus_present) {
            return PHON_LED_PAT_CRIT_BAT;
        }
        if (g_led.low_bat_level == 1u && !g_led.vbus_present) {
            return PHON_LED_PAT_LOW_BATTERY;
        }
    }

    if (g_led.cfg.mode == (uint8_t)PHON_LED_MODE_STANDARD ||
        g_led.cfg.mode == (uint8_t)PHON_LED_MODE_CHARGING_ONLY) {
        if (g_led.vbus_present) {
            if (g_led.full_latched) {
                if (!g_led.full_shown && (now_ms - g_led.full_start_ms) < PHON_LED_FULL_DONE_SHOW_MS) {
                    return PHON_LED_PAT_CHARGE_FULL;
                }
                g_led.full_shown = true;
                return PHON_LED_PAT_IDLE;
            }
            return PHON_LED_PAT_CHARGING;
        }
    }

    if (g_led.cfg.mode == (uint8_t)PHON_LED_MODE_STANDARD && !g_led.vbus_present) {
        poll_bt_connection_if_needed(now_ms);
        if (g_led.connected) {
            return PHON_LED_PAT_CONNECTED;
        }
    }

    return PHON_LED_PAT_IDLE;
}

static int apply_cfg_common(const phon_led_cfg_t *cfg, bool trigger_preview)
{
    ensure_init();
    if (cfg == NULL || cfg->mode > (uint8_t)PHON_LED_MODE_CHARGING_ONLY ||
        cfg->brightness_pct > 100u) {
        return PHON_ERR_ARG;
    }
    uint8_t mask = (uint8_t)(cfg->color_mask & PHON_LED_COLOR_BOTH);
    if (cfg->mode != (uint8_t)PHON_LED_MODE_OFF_SILENT && mask == 0u) {
        mask = PHON_LED_COLOR_BOTH;
    }
    g_led.cfg.mode           = cfg->mode;
    g_led.cfg.brightness_pct = cfg->brightness_pct;
    g_led.cfg.color_mask     = mask;

    if (g_led.cfg.mode == (uint8_t)PHON_LED_MODE_OFF_SILENT || g_led.cfg.brightness_pct == 0u) {
        g_led.preview_pending = false;
        g_led.preview_active  = false;
        g_led.active_pat      = PHON_LED_PAT_IDLE;
        apply_hw_pwm(0u, 0u);
    } else if (trigger_preview) {
        phon_led_mgr_preview();
    }
    return PHON_OK;
}

void phon_led_mgr_init(void)
{
    memset(&g_led, 0, sizeof(g_led));
    g_led.cfg.mode           = (uint8_t)PHON_LED_MODE_STANDARD;
    g_led.cfg.brightness_pct = 100u;
    g_led.cfg.color_mask     = PHON_LED_COLOR_BOTH;
    g_led.active_pat         = PHON_LED_PAT_IDLE;
    g_led.initialized        = true;
    apply_hw_pwm(0u, 0u);
}

int phon_led_mgr_set_cfg(const phon_led_cfg_t *cfg) { return apply_cfg_common(cfg, true); }
int phon_led_mgr_restore_cfg(const phon_led_cfg_t *cfg) { return apply_cfg_common(cfg, false); }

void phon_led_mgr_preview(void)
{
    ensure_init();
    if (g_led.cfg.mode == (uint8_t)PHON_LED_MODE_OFF_SILENT || g_led.cfg.brightness_pct == 0u) {
        return;
    }
    g_led.preview_pending = true;
    g_led.preview_active  = false;
}

void phon_led_mgr_get_cfg(phon_led_cfg_t *out_cfg)
{
    ensure_init();
    if (out_cfg != NULL) {
        *out_cfg = g_led.cfg;
    }
}

void phon_led_mgr_set_connected(bool connected)
{
    ensure_init();
    g_led.conn_override = true;
    g_led.connected     = connected;
}

void phon_led_mgr_set_pairing(bool active)
{
    ensure_init();
    g_led.pairing = active;
}

void phon_led_mgr_set_charging(bool vbus_present, bool full_latched, uint32_t now_ms)
{
    ensure_init();
    if (!vbus_present) {
        g_led.vbus_present = false;
        g_led.full_latched = false;
        g_led.full_shown   = false;
        return;
    }
    if (full_latched && !g_led.full_latched) {
        g_led.full_start_ms = now_ms;
        g_led.full_shown    = false;
    }
    g_led.vbus_present = true;
    g_led.full_latched = full_latched;
}

void phon_led_mgr_set_low_battery(uint8_t level)
{
    ensure_init();
    g_led.low_bat_level = (level > 2u) ? 2u : level;
}

void phon_led_mgr_trigger_find_me(uint32_t now_ms, uint32_t duration_ms)
{
    ensure_init();
    g_led.find_me_active   = true;
    g_led.find_me_start_ms = now_ms;
    g_led.find_me_dur_ms   = (duration_ms == 0u) ? PHON_LED_FIND_ME_DEFAULT_MS : duration_ms;
}

void phon_led_mgr_stop_find_me(void)
{
    ensure_init();
    g_led.find_me_active = false;
}

void phon_led_mgr_set_manual(bool active, bool red_on, bool white_on)
{
    ensure_init();
    g_led.manual_override = active;
    if (active) {
        g_led.preview_pending = false;
        g_led.preview_active  = false;
        g_led.active_pat      = PHON_LED_PAT_IDLE;
        g_led.raw_red         = red_on;
        g_led.raw_white       = white_on;
        g_led.pwm_red         = red_on ? PHON_HAL_LED_PWM_MAX : 0u;
        g_led.pwm_white       = white_on ? PHON_HAL_LED_PWM_MAX : 0u;
        g_led.hw_synced       = true;
        phon_hal_led_set_raw(red_on, white_on);
    } else {
        g_led.hw_synced = false;
    }
}

bool phon_led_mgr_is_manual(void) { return g_led.manual_override; }

void phon_led_mgr_force_off(void)
{
    ensure_init();
    g_led.manual_override = false;
    g_led.preview_pending = false;
    g_led.preview_active  = false;
    g_led.fx_pending      = PHON_LED_FX_NONE;
    g_led.fx_active       = PHON_LED_FX_NONE;
    g_led.active_pat      = PHON_LED_PAT_IDLE;
    g_led.hw_synced       = false;
    apply_hw_pwm(0u, 0u);
}

void phon_led_mgr_trigger_fx(phon_led_fx_t fx)
{
    ensure_init();
    if (fx == PHON_LED_FX_NONE || led_fx_duration_ms(fx) == 0u) {
        return;
    }
    if (g_led.cfg.mode == (uint8_t)PHON_LED_MODE_OFF_SILENT ||
        g_led.cfg.mode == (uint8_t)PHON_LED_MODE_CHARGING_ONLY ||
        g_led.cfg.brightness_pct == 0u) {
        return;
    }
    /* Never let transient link events interrupt charging breath, pairing, or power-on. */
    if (fx != PHON_LED_FX_POWER_ON && fx != PHON_LED_FX_POWER_OFF) {
        if (g_led.vbus_present || g_led.pairing || g_led.find_me_active ||
            g_led.fx_active == PHON_LED_FX_POWER_ON || g_led.fx_pending == PHON_LED_FX_POWER_ON ||
            g_led.fx_active == PHON_LED_FX_POWER_OFF) {
            return;
        }
    }
    g_led.fx_pending = fx;
}

static void eval_led_fx(phon_led_fx_t fx, uint32_t el, uint16_t *red_l, uint16_t *white_l)
{
    *red_l = 0u;
    *white_l = 0u;
    switch (fx) {
    case PHON_LED_FX_POWER_ON:
        /* One serene pure-white breath (0 -> 100% -> 0 over 860 ms). */
        pick_level_prefer_white(led_breath_env(el, 860u), red_l, white_l);
        break;
    case PHON_LED_FX_POWER_OFF:
        /* One calm red exhale to dark (600 ms). */
        pick_level_prefer_red(led_soft_pulse_env(el, 600u, 80u, 460u), red_l, white_l);
        break;
    case PHON_LED_FX_CONNECTED:
        /* Single calm pearl-white confirmation swell (560 ms). */
        pick_level_prefer_white(led_breath_env(el, 560u), red_l, white_l);
        break;
    case PHON_LED_FX_DISCONNECTED:
        /* Gentle quiet white fade-out (440 ms). */
        pick_level_prefer_white((uint16_t)(((uint32_t)led_breath_env(el, 440u) * 70u) / 100u),
                                red_l, white_l);
        break;
    default:
        break;
    }
}

void phon_led_mgr_tick(uint32_t now_ms)
{
    ensure_init();
    if (g_led.manual_override) {
        return;
    }

    if (g_led.preview_pending) {
        g_led.preview_pending  = false;
        g_led.preview_active   = true;
        g_led.preview_start_ms = now_ms;
    }
    if (g_led.preview_active) {
        uint32_t pel = now_ms - g_led.preview_start_ms;
        if (pel < PHON_LED_PREVIEW_TOTAL_MS &&
            g_led.cfg.mode != (uint8_t)PHON_LED_MODE_OFF_SILENT &&
            g_led.cfg.brightness_pct > 0u) {
            uint16_t red_l = 0u, white_l = 0u;
            uint16_t env = 0u;
            if (pel < 120u) {
                env = led_soft_pulse_env(pel, 120u, 30u, 50u);
            } else if (pel >= 200u) {
                env = led_soft_pulse_env(pel - 200u, 120u, 30u, 50u);
            }
            if (env > 0u) {
                pick_level_prefer_white(env, &red_l, &white_l);
            }
            g_led.active_pat = PHON_LED_PAT_PREVIEW;
            apply_hw_pwm(red_l, white_l);
            return;
        }
        g_led.preview_active = false;
        g_led.active_pat     = PHON_LED_PAT_IDLE;
        g_led.pat_start_ms   = now_ms;
    }

    if (g_led.fx_pending != PHON_LED_FX_NONE) {
        g_led.fx_active   = g_led.fx_pending;
        g_led.fx_pending  = PHON_LED_FX_NONE;
        g_led.fx_start_ms = now_ms;
    }
    if (g_led.fx_active != PHON_LED_FX_NONE) {
        const uint32_t dur = led_fx_duration_ms(g_led.fx_active);
        const uint32_t fel = now_ms - g_led.fx_start_ms;
        if (!g_led.find_me_active && fel < dur &&
            g_led.cfg.mode != (uint8_t)PHON_LED_MODE_OFF_SILENT &&
            g_led.cfg.mode != (uint8_t)PHON_LED_MODE_CHARGING_ONLY &&
            g_led.cfg.brightness_pct > 0u) {
            uint16_t red_l = 0u, white_l = 0u;
            eval_led_fx(g_led.fx_active, fel, &red_l, &white_l);
            g_led.active_pat = PHON_LED_PAT_FX;
            apply_hw_pwm(red_l, white_l);
            return;
        }
        g_led.fx_active  = PHON_LED_FX_NONE;
        g_led.active_pat = PHON_LED_PAT_IDLE;
        g_led.pat_start_ms = now_ms;
    }

    phon_led_pattern_t next = resolve_pattern(now_ms);
    if (next != g_led.active_pat) {
        g_led.active_pat   = next;
        g_led.pat_start_ms = now_ms;
    }

    uint32_t elapsed = now_ms - g_led.pat_start_ms;
    uint16_t red_l = 0u;
    uint16_t white_l = 0u;

    switch (g_led.active_pat) {
    case PHON_LED_PAT_IDLE:
        break;
    case PHON_LED_PAT_FIND_ME: {
        uint32_t ph = elapsed % 500u;
        if (ph < 140u) {
            pick_level_prefer_white(led_soft_pulse_env(ph, 140u, 30u, 50u), &red_l, &white_l);
        } else if (ph >= 200u && ph < 340u) {
            pick_level_prefer_red(led_soft_pulse_env(ph - 200u, 140u, 30u, 50u), &red_l, &white_l);
        }
        break;
    }
    case PHON_LED_PAT_PAIRING: {
        /* Calm continuous white breathing (1.8 s cycle: 1.5 s smooth breath + 0.3 s rest). */
        uint32_t ph = elapsed % 1800u;
        uint16_t env = led_breath_env(ph, 1500u);
        if (env > 0u) {
            pick_level_prefer_white(env, &red_l, &white_l);
        }
        break;
    }
    case PHON_LED_PAT_CRIT_BAT: {
        uint32_t ph = elapsed % 1400u;
        uint16_t env = led_soft_pulse_env(ph, 280u, 50u, 160u);
        if (env > 0u) {
            pick_level_prefer_red(env, &red_l, &white_l);
        }
        break;
    }
    case PHON_LED_PAT_LOW_BATTERY: {
        uint32_t ph = elapsed % 4000u;
        uint16_t env = led_soft_pulse_env(ph, 420u, 120u, 260u);
        if (env > 0u) {
            pick_level_prefer_red(env, &red_l, &white_l);
        }
        break;
    }
    case PHON_LED_PAT_CHARGING: {
        /* Serene 3.4 s organic breathing cycle (2.8 s seamless 0->88%->0 + 0.6 s dark rest). */
        uint32_t ph = elapsed % 3400u;
        uint16_t env = led_breath_env(ph, 2800u);
        if (env > 0u) {
            pick_level_prefer_red((uint16_t)(((uint32_t)env * 88u) / 100u), &red_l, &white_l);
        }
        break;
    }
    case PHON_LED_PAT_CHARGE_FULL: {
        /* 3.0 s completion indicator: gentle 220 ms fade-in, steady white, 480 ms fade-out. */
        uint16_t env = led_soft_pulse_env(elapsed, PHON_LED_FULL_DONE_SHOW_MS, 220u, 480u);
        if (env > 0u) {
            pick_level_prefer_white(env, &red_l, &white_l);
        }
        break;
    }
    case PHON_LED_PAT_CONNECTED: {
        /* Calm subtle 180 ms white breath pulse every 5.0 s in STANDARD mode
         * (wide enough to stay visible across 50/150 ms light-idle ticks). */
        uint32_t ph = elapsed % 5000u;
        uint16_t env = led_soft_pulse_env(ph, 180u, 45u, 75u);
        if (env > 0u) {
            pick_level_prefer_white(env, &red_l, &white_l);
        }
        break;
    }
    default:
        break;
    }

    apply_hw_pwm(red_l, white_l);
}

phon_led_pattern_t phon_led_mgr_get_active_pattern(void)
{
    if (g_led.preview_active || g_led.preview_pending) {
        return PHON_LED_PAT_PREVIEW;
    }
    return g_led.active_pat;
}

bool phon_led_mgr_is_animating(void)
{
    if (!g_led.initialized) { return false; }
    if (g_led.manual_override) { return g_led.pwm_red > 0u || g_led.pwm_white > 0u; }
    if (g_led.cfg.mode == PHON_LED_MODE_OFF_SILENT || g_led.cfg.brightness_pct == 0u) {
        return false;
    }
    if (g_led.fx_active || g_led.preview_active || g_led.preview_pending ||
        g_led.pwm_red > 0u || g_led.pwm_white > 0u) {
        return true;
    }
    switch (g_led.active_pat) {
    case PHON_LED_PAT_CHARGING:
    case PHON_LED_PAT_CHARGE_FULL:
    case PHON_LED_PAT_PAIRING:
    case PHON_LED_PAT_FIND_ME:
    case PHON_LED_PAT_LOW_BATTERY:
    case PHON_LED_PAT_CRIT_BAT:
        return true;
    default:
        return false;
    }
}

void phon_led_mgr_get_raw_state(bool *out_red, bool *out_white)
{
    if (out_red != NULL)   { *out_red   = g_led.raw_red; }
    if (out_white != NULL) { *out_white = g_led.raw_white; }
}

void phon_led_mgr_get_pwm_state(uint16_t *out_red_q10k, uint16_t *out_white_q10k)
{
    if (out_red_q10k != NULL)   { *out_red_q10k   = g_led.pwm_red; }
    if (out_white_q10k != NULL) { *out_white_q10k = g_led.pwm_white; }
}
