/*
 * Haylou S40 Clean-Slate Open Firmware — 1% Battery Filter & Low-Bat Detector
 *
 * Implements 12-point S40 LiPo curve interpolation (3100..4120 mV), ratiometric
 * MBG08 (800 mV) SARADC oversampling, dynamic IR sag compensation, 1% monotonic
 * hysteresis, and 15% / 5% low-battery cue threshold crossing detection.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/battery.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/bt_radio.h"

#include <string.h>

#define S40_PMU_MBG08_MV            800u
#define S40_PMU_VBAT_DIV_RATIO      4u
#define S40_SARADC_MAX_RAW          1023u

#define S40_CELL_RINT_NOM_MOHM      180u
#define S40_CELL_RINT_LOWSOC_MOHM   225u
#define S40_LOAD_IDLE_MA            8u
#define S40_LOAD_STD_AUDIO_MA       16u
#define S40_LOAD_LDAC_EXTRA_MA      12u
#define S40_LOAD_ANC_EXTRA_MA       10u

#define S40_CHG_POLARIZATION_MV     28u
#define S40_CHG_CV_TAPER_START_MV   4110u
#define S40_CHG_FULL_TERMINATE_MV   4155u
#define S40_BAT_OSR_WINDOW          8u
#define S40_BAT_HYSTERESIS_CPCT     35u
#define S40_EVT_ID_BATTERY_CHANGED  0x02u

typedef struct {
    bool                initialized;
    bool                charging;
    bool                vbus_present;
    bool                full_latched;
    bool                warn15_fired;
    bool                warn5_fired;
    s40_battery_alert_t pending_alert;
    uint16_t            ring_mv[S40_BAT_OSR_WINDOW];
    uint8_t             ring_head;
    uint8_t             ring_count;
    uint16_t            terminal_mv;
    uint16_t            vocv_mv;
    uint32_t            filt_centi_pct;
    uint8_t             reported_pct;
} s40_battery_ctx_t;

static s40_battery_ctx_t g_bat;

static uint32_t s40_battery_curve_centi_pct(uint16_t vocv_mv)
{
    if (vocv_mv <= k_s40_battery_curve_mv[0]) { return 0u; }
    if (vocv_mv >= k_s40_battery_curve_mv[S40_BATTERY_CURVE_POINTS - 1u]) { return 10000u; }
    for (uint32_t i = 0u; i < (S40_BATTERY_CURVE_POINTS - 1u); i++) {
        uint16_t v_lo = k_s40_battery_curve_mv[i];
        uint16_t v_hi = k_s40_battery_curve_mv[i + 1u];
        if (vocv_mv >= v_lo && vocv_mv <= v_hi) {
            uint32_t p_lo = (uint32_t)k_s40_battery_curve_pct[i] * 100u;
            uint32_t p_hi = (uint32_t)k_s40_battery_curve_pct[i + 1u] * 100u;
            uint32_t dv = (uint32_t)(v_hi - v_lo);
            return p_lo + (((uint32_t)(vocv_mv - v_lo) * (p_hi - p_lo) + (dv / 2u)) / dv);
        }
    }
    return 10000u;
}

uint8_t s40_battery_curve_lookup_1pct(uint16_t vocv_mv)
{
    uint32_t pct = (s40_battery_curve_centi_pct(vocv_mv) + 50u) / 100u;
    return (pct > 100u) ? 100u : (uint8_t)pct;
}

static uint16_t s40_battery_push_and_trim_mv(uint16_t sample_mv)
{
    g_bat.ring_mv[g_bat.ring_head] = sample_mv;
    g_bat.ring_head = (uint8_t)((g_bat.ring_head + 1u) % S40_BAT_OSR_WINDOW);
    if (g_bat.ring_count < S40_BAT_OSR_WINDOW) { g_bat.ring_count++; }
    if (g_bat.ring_count < 4u) {
        uint32_t sum = 0u;
        for (uint8_t i = 0u; i < g_bat.ring_count; i++) { sum += g_bat.ring_mv[i]; }
        return (uint16_t)((sum + (g_bat.ring_count / 2u)) / g_bat.ring_count);
    }
    uint16_t v_min = 0xFFFFu, v_max = 0u;
    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < g_bat.ring_count; i++) {
        uint16_t v = g_bat.ring_mv[i];
        sum += v;
        if (v < v_min) { v_min = v; }
        if (v > v_max) { v_max = v; }
    }
    sum -= (uint32_t)v_min + (uint32_t)v_max;
    uint32_t denom = (uint32_t)(g_bat.ring_count - 2u);
    return (uint16_t)((sum + (denom / 2u)) / denom);
}

static uint16_t s40_battery_compute_vocv_mv(uint16_t vbat_mv, bool vbus_present, bool audio_active)
{
    if (vbus_present) {
        if (vbat_mv >= S40_CHG_FULL_TERMINATE_MV) {
            return vbat_mv;
        }
        uint16_t off_mv = S40_CHG_POLARIZATION_MV;
        if (vbat_mv > S40_CHG_CV_TAPER_START_MV) {
            uint32_t rem = (uint32_t)(S40_CHG_FULL_TERMINATE_MV - vbat_mv);
            uint32_t span = (uint32_t)(S40_CHG_FULL_TERMINATE_MV - S40_CHG_CV_TAPER_START_MV);
            off_mv = (uint16_t)((S40_CHG_POLARIZATION_MV * rem) / span);
        }
        return (vbat_mv > off_mv) ? (uint16_t)(vbat_mv - off_mv) : 0u;
    }

    uint32_t i_ma = S40_LOAD_IDLE_MA;
    if (audio_active) {
        i_ma = S40_LOAD_STD_AUDIO_MA;
        if (s40_bt_audio_get_mode() == S40_BT_MODE_CLASSIC_LDAC) {
            i_ma += S40_LOAD_LDAC_EXTRA_MA;
        }
    }
    if (s40_anc_get_mode() != S40_ANC_OFF) {
        i_ma += S40_LOAD_ANC_EXTRA_MA;
    }
    uint32_t r_mohm = (vbat_mv < 3460u) ? S40_CELL_RINT_LOWSOC_MOHM : S40_CELL_RINT_NOM_MOHM;
    uint32_t vocv = (uint32_t)vbat_mv + ((i_ma * r_mohm + 500u) / 1000u);
    return (vocv > 4350u) ? 4350u : (uint16_t)vocv;
}

void s40_battery_init(void)
{
    memset(&g_bat, 0, sizeof(g_bat));
    g_bat.terminal_mv    = 3800u;
    g_bat.vocv_mv        = 3800u;
    g_bat.filt_centi_pct = s40_battery_curve_centi_pct(3800u);
    g_bat.reported_pct   = (uint8_t)((g_bat.filt_centi_pct + 50u) / 100u);
}

s40_battery_alert_t s40_battery_feed_adc_sample(uint16_t vbat_raw, uint16_t vbg_raw,
                                                bool vbus_present, bool audio_active)
{
    if (vbg_raw == 0u) {
        return S40_BAT_ALERT_NONE;
    }
    if (vbat_raw > S40_SARADC_MAX_RAW) { vbat_raw = S40_SARADC_MAX_RAW; }
    if (vbg_raw > S40_SARADC_MAX_RAW)  { vbg_raw  = S40_SARADC_MAX_RAW; }

    uint32_t numer = (uint32_t)vbat_raw * (S40_PMU_MBG08_MV * S40_PMU_VBAT_DIV_RATIO);
    uint32_t raw_mv = (numer + ((uint32_t)vbg_raw / 2u)) / (uint32_t)vbg_raw;
    if (raw_mv > 5000u) { raw_mv = 5000u; }

    bool prev_vbus = g_bat.vbus_present;
    if (g_bat.initialized && (vbus_present != prev_vbus)) {
        g_bat.ring_count = 0u;
        g_bat.ring_head  = 0u;
        if (!vbus_present) { g_bat.full_latched = false; }
    }

    uint16_t filt_mv = s40_battery_push_and_trim_mv((uint16_t)raw_mv);
    uint16_t vocv_mv = s40_battery_compute_vocv_mv(filt_mv, vbus_present, audio_active);
    uint32_t target_cpct = s40_battery_curve_centi_pct(vocv_mv);

    uint8_t prev_pct = g_bat.reported_pct;
    g_bat.terminal_mv  = filt_mv;
    g_bat.vocv_mv      = vocv_mv;
    g_bat.vbus_present = vbus_present;
    g_bat.charging     = vbus_present;

    if (!g_bat.initialized) {
        g_bat.initialized    = true;
        g_bat.filt_centi_pct = target_cpct;
        g_bat.reported_pct   = (uint8_t)((target_cpct + 50u) / 100u);
        if (vbus_present && filt_mv >= S40_CHG_FULL_TERMINATE_MV) {
            g_bat.full_latched = true;
            g_bat.reported_pct = 100u;
        }
    } else {
        int32_t diff = (int32_t)target_cpct - (int32_t)g_bat.filt_centi_pct;
        int32_t step = (diff / 4 != 0) ? (diff / 4) : ((diff > 0) ? 1 : ((diff < 0) ? -1 : 0));
        int32_t next_cpct = (int32_t)g_bat.filt_centi_pct + step;
        g_bat.filt_centi_pct = (next_cpct < 0) ? 0u : ((next_cpct > 10000) ? 10000u : (uint32_t)next_cpct);
        uint8_t cand_pct = (uint8_t)((g_bat.filt_centi_pct + 50u) / 100u);

        if (vbus_present) {
            if (filt_mv >= S40_CHG_FULL_TERMINATE_MV) {
                g_bat.full_latched   = true;
                g_bat.filt_centi_pct = 10000u;
                g_bat.reported_pct   = 100u;
            } else if (cand_pct > g_bat.reported_pct &&
                       g_bat.filt_centi_pct >= (uint32_t)g_bat.reported_pct * 100u + (100u - S40_BAT_HYSTERESIS_CPCT)) {
                g_bat.reported_pct = cand_pct;
            }
        } else if (cand_pct < g_bat.reported_pct) {
            uint32_t thr = ((uint32_t)g_bat.reported_pct * 100u > S40_BAT_HYSTERESIS_CPCT)
                               ? ((uint32_t)g_bat.reported_pct * 100u - S40_BAT_HYSTERESIS_CPCT)
                               : 0u;
            if (g_bat.filt_centi_pct <= thr) {
                g_bat.reported_pct = cand_pct;
            }
        }
    }

    s40_battery_alert_t alert = S40_BAT_ALERT_NONE;
    if (vbus_present) {
        if (g_bat.reported_pct > S40_BAT_LOW_WARN_15PCT) { g_bat.warn15_fired = false; }
        if (g_bat.reported_pct > S40_BAT_CRIT_WARN_5PCT) { g_bat.warn5_fired  = false; }
    } else if (g_bat.reported_pct <= S40_BAT_CRIT_WARN_5PCT && !g_bat.warn5_fired) {
        g_bat.warn5_fired  = true;
        g_bat.warn15_fired = true;
        alert = S40_BAT_ALERT_CRIT_5PCT;
    } else if (g_bat.reported_pct <= S40_BAT_LOW_WARN_15PCT && !g_bat.warn15_fired) {
        g_bat.warn15_fired = true;
        alert = S40_BAT_ALERT_LOW_15PCT;
    }
    if ((int)alert > (int)g_bat.pending_alert) {
        g_bat.pending_alert = alert;
    }

    if (g_bat.reported_pct != prev_pct || vbus_present != prev_vbus) {
        s40_hal_bt_notify_battery_1pct(g_bat.reported_pct);
        uint8_t evt[4] = {
            g_bat.reported_pct,
            (uint8_t)(g_bat.terminal_mv & 0xFFu),
            (uint8_t)((g_bat.terminal_mv >> 8u) & 0xFFu),
            s40_battery_get_charging_flags()
        };
        (void)s40_hal_gatt_notify_telemetry(S40_EVT_ID_BATTERY_CHANGED, evt, sizeof(evt));
    }
    return alert;
}

bool s40_battery_consume_low_alert(s40_battery_alert_t *out_alert)
{
    if (g_bat.pending_alert == S40_BAT_ALERT_NONE) {
        return false;
    }
    if (out_alert != NULL) { *out_alert = g_bat.pending_alert; }
    g_bat.pending_alert = S40_BAT_ALERT_NONE;
    return true;
}

uint8_t s40_battery_get_percent_1pct(uint16_t *out_mv, bool *out_charging)
{
    if (out_mv != NULL) { *out_mv = g_bat.terminal_mv; }
    if (out_charging != NULL) { *out_charging = g_bat.charging && !g_bat.full_latched; }
    return g_bat.reported_pct;
}

uint8_t s40_battery_get_charging_flags(void)
{
    return (uint8_t)(((g_bat.charging && !g_bat.full_latched) ? 0x01u : 0x00u) |
                     (g_bat.vbus_present ? 0x02u : 0x00u) |
                     (g_bat.full_latched ? 0x04u : 0x00u));
}

uint16_t s40_battery_get_vocv_mv(void) { return g_bat.vocv_mv; }
