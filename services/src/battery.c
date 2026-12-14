/*
 * Haylou S40 Clean-Slate Open Firmware — 12-Point LiPo Telemetry & Low-Bat (E4)
 *
 * Implements 12-point S40 LiPo curve interpolation (3100..4120 mV), ratiometric
 * MBG08 (800 mV) SARADC trimmed oversampling, 3-zone R_int load sag compensation
 * (ANC / Transparency / LDAC / HFP / IMU), Charging-while-Playing polarization
 * adjustment (flag bit 5 = 0x20), remaining runtime / time-to-full estimator,
 * and 15% / 5% low-battery alerts.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/battery.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/bsp/board_pins.h"
#include "s40/drivers/icm42607p.h"
#include "s40/hal/bt_radio.h"

#include <string.h>

#define S40_PMU_MBG08_MV            800u
#define S40_PMU_VBAT_DIV_RATIO      4u
#define S40_SARADC_MAX_RAW          1023u

#define S40_CELL_CAPACITY_MAH       650u
#define S40_CELL_RINT_HIGH_MOHM     170u
#define S40_CELL_RINT_MID_MOHM      195u
#define S40_CELL_RINT_LOWSOC_MOHM   235u

#define S40_LOAD_IDLE_MA            8u
#define S40_LOAD_STD_AUDIO_MA       14u
#define S40_LOAD_LDAC_EXTRA_MA      11u
#define S40_LOAD_HFP_CALL_MA        18u
#define S40_LOAD_ANC_EXTRA_MA       10u
#define S40_LOAD_TRANS_EXTRA_MA     8u
#define S40_LOAD_IMU_EXTRA_MA       1u
#define S40_CHG_NOM_RATE_MA         450u

#define S40_CHG_POLARIZATION_MV     220u
#define S40_CHG_POL_MIN_MV          100u
#define S40_CHG_POL_MAX_MV          380u
#define S40_CHG_CV_TAPER_START_MV   4125u
#define S40_CHG_CV_FLOAT_MV         4185u
#define S40_CHG_CV_TAIL_POL_MV       55u
#define S40_CHG_FULL_TERMINATE_MV   4172u
#define S40_CHG_FULL_MIN_CPCT       9850u
#define S40_BAT_OSR_WINDOW          8u
#define S40_BAT_HYSTERESIS_CPCT     35u
#define S40_BAT_CHG_SLEW_MAX_CPCT   3u
#define S40_BAT_DISCHG_SLEW_MAX_CPCT 150u
#define S40_BAT_VBUS_SETTLE_TICKS   2u
#define S40_BAT_VBUS_CAL_TICKS      20u
#define S40_BAT_FULL_CONFIRM_TICKS  8u
#define S40_EVT_ID_BATTERY_CHANGED  0x02u

typedef struct {
    bool                initialized, charging, vbus_present, full_latched, vbus_reseed_pending;
    bool                charging_playing, warn15_fired, warn5_fired, unplug_cal_pending;
    s40_battery_alert_t pending_alert;
    uint16_t            ring_mv[S40_BAT_OSR_WINDOW];
    uint8_t             ring_head, ring_count, reported_pct;
    uint8_t             vbus_settle_ticks, vbus_cal_ticks, full_confirm_ticks;
    uint16_t            terminal_mv, vocv_mv, pre_plug_vocv_mv, chg_pol_mv;
    uint16_t            pre_unplug_term_mv, pre_unplug_load_ma;
    uint16_t            inst_load_ma, avg_load_ma_q4;
    uint32_t            filt_centi_pct;
} s40_battery_ctx_t;

static s40_battery_ctx_t g_bat;

static uint32_t s40_battery_curve_centi_pct(uint16_t vocv_mv)
{
    if (vocv_mv <= k_s40_battery_curve_mv[0]) { return 0u; }
    if (vocv_mv >= k_s40_battery_curve_mv[S40_BATTERY_CURVE_POINTS - 1u]) { return 10000u; }
    for (uint32_t i = 0u; i < (S40_BATTERY_CURVE_POINTS - 1u); i++) {
        uint16_t v_lo = k_s40_battery_curve_mv[i], v_hi = k_s40_battery_curve_mv[i + 1u];
        if (vocv_mv >= v_lo && vocv_mv <= v_hi) {
            uint32_t p_lo = (uint32_t)k_s40_battery_curve_pct[i] * 100u;
            uint32_t p_hi = (uint32_t)k_s40_battery_curve_pct[i + 1u] * 100u;
            uint32_t dv   = (uint32_t)(v_hi - v_lo);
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
    if (g_bat.ring_count == 0u) {
        /* Pre-seed 4 slots so single-tick outliers are discarded as min/max immediately. */
        for (uint8_t i = 0u; i < 4u; i++) {
            g_bat.ring_mv[i] = sample_mv;
        }
        g_bat.ring_head  = 4u;
        g_bat.ring_count = 4u;
        return sample_mv;
    }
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

static uint16_t estimate_load_ma(bool audio_active)
{
    uint32_t i_ma = S40_LOAD_IDLE_MA;
    if (s40_bt_audio_is_in_call()) {
        i_ma = S40_LOAD_IDLE_MA + S40_LOAD_HFP_CALL_MA;
    } else if (audio_active) {
        i_ma = S40_LOAD_STD_AUDIO_MA;
        if (s40_bt_audio_get_mode() == S40_BT_MODE_CLASSIC_LDAC ||
            s40_bt_audio_get_active_codec() == (uint8_t)S40_BT_A2DP_CODEC_LDAC) {
            i_ma += S40_LOAD_LDAC_EXTRA_MA;
        }
    }
    s40_anc_mode_t anc = s40_anc_get_mode();
    if (anc == S40_ANC_ON || anc == S40_ANC_ADAPTIVE) { i_ma += S40_LOAD_ANC_EXTRA_MA; }
    else if (anc == S40_ANC_TRANSPARENCY)             { i_ma += S40_LOAD_TRANS_EXTRA_MA; }
    if (s40_icm_is_online())                          { i_ma += S40_LOAD_IMU_EXTRA_MA; }
    return (uint16_t)i_ma;
}

static uint32_t cell_rint_mohm(uint16_t vbat_mv)
{
    if (vbat_mv >= 3750u) { return S40_CELL_RINT_HIGH_MOHM; }
    if (vbat_mv >= 3460u) { return S40_CELL_RINT_MID_MOHM; }
    return S40_CELL_RINT_LOWSOC_MOHM;
}

static uint16_t compute_vocv_mv(uint16_t vbat_mv, bool vbus_present, uint16_t load_ma)
{
    uint32_t r_mohm = cell_rint_mohm(vbat_mv);
    if (vbus_present) {
        /* Terminal-voltage CC/CV curve: subtract self-calibrated CC polarization
         * (default 135 mV when booted on VBUS, auto-calibrated to 100..380 mV on
         * live VBUS plug-in to absorb external charger IC + protection-FET IR rise),
         * then taper smoothly to 55 mV float offset across 4125..4185 mV. */
        uint32_t base_pol = (g_bat.chg_pol_mv >= S40_CHG_CV_TAIL_POL_MV)
                                ? (uint32_t)g_bat.chg_pol_mv
                                : S40_CHG_POLARIZATION_MV;
        uint32_t pol_mv = base_pol;
        if (vbat_mv >= S40_CHG_CV_FLOAT_MV) {
            pol_mv = S40_CHG_CV_TAIL_POL_MV;
        } else if (vbat_mv > S40_CHG_CV_TAPER_START_MV) {
            uint32_t progress = (uint32_t)(vbat_mv - S40_CHG_CV_TAPER_START_MV);
            uint32_t span     = (uint32_t)(S40_CHG_CV_FLOAT_MV - S40_CHG_CV_TAPER_START_MV);
            uint32_t drop     = ((base_pol - S40_CHG_CV_TAIL_POL_MV) * progress) / span;
            pol_mv = base_pol - drop;
        }
        /* Under charging-while-playing, active system load offsets charge polarization */
        uint32_t extra_ma = (load_ma > S40_LOAD_IDLE_MA) ? (uint32_t)(load_ma - S40_LOAD_IDLE_MA) : 0u;
        uint32_t load_mv  = (extra_ma * r_mohm + 500u) / 1000u;
        uint32_t net_pol  = (pol_mv > load_mv) ? (pol_mv - load_mv) : 0u;
        return (vbat_mv > net_pol) ? (uint16_t)(vbat_mv - net_pol) : 0u;
    }

    uint32_t vocv = (uint32_t)vbat_mv + (((uint32_t)load_ma * r_mohm + 500u) / 1000u);
    return (vocv > 4350u) ? 4350u : (uint16_t)vocv;
}

void s40_battery_init(void)
{
    memset(&g_bat, 0, sizeof(g_bat));
    g_bat.terminal_mv    = 3800u;
    g_bat.vocv_mv        = 3800u;
    g_bat.chg_pol_mv     = S40_CHG_POLARIZATION_MV;
    g_bat.inst_load_ma   = S40_LOAD_IDLE_MA;
    g_bat.avg_load_ma_q4 = (uint16_t)(S40_LOAD_IDLE_MA << 4u);
    g_bat.filt_centi_pct = s40_battery_curve_centi_pct(3800u);
    g_bat.reported_pct   = (uint8_t)((g_bat.filt_centi_pct + 50u) / 100u);
}

s40_battery_alert_t s40_battery_feed_adc_sample(uint16_t vbat_raw, uint16_t vbg_raw,
                                                bool vbus_present, bool audio_active)
{
    if (vbg_raw == 0u) { return S40_BAT_ALERT_NONE; }
    if (vbat_raw > S40_SARADC_MAX_RAW) { vbat_raw = S40_SARADC_MAX_RAW; }
    if (vbg_raw > S40_SARADC_MAX_RAW)  { vbg_raw  = S40_SARADC_MAX_RAW; }

    uint32_t numer  = (uint32_t)vbat_raw * (S40_PMU_MBG08_MV * S40_PMU_VBAT_DIV_RATIO);
    uint32_t raw_mv = (numer + ((uint32_t)vbg_raw / 2u)) / (uint32_t)vbg_raw;
    if (raw_mv > 5000u) { raw_mv = 5000u; }

    bool prev_vbus = g_bat.vbus_present;
    bool prev_cwp  = g_bat.charging_playing;
    bool prev_full = g_bat.full_latched;
    bool vbus_changed = g_bat.initialized && (vbus_present != prev_vbus);
    if (vbus_changed) {
        /* Reject plug/unplug inrush transients across S40_BAT_VBUS_SETTLE_TICKS without
         * contaminating ring_mv or terminal_mv, then re-seed the 4-slot trimmed OSR window
         * on the first settled sample so unplugged and CC/CV-polarized regimes never mix. */
        g_bat.full_confirm_ticks = 0u;
        g_bat.vbus_settle_ticks = S40_BAT_VBUS_SETTLE_TICKS;
        g_bat.vbus_reseed_pending = true;
        if (vbus_present) {
            g_bat.pre_plug_vocv_mv   = g_bat.vocv_mv;
            g_bat.unplug_cal_pending = false;
            g_bat.vbus_cal_ticks     = S40_BAT_VBUS_CAL_TICKS;
        } else {
            g_bat.full_latched       = false;
            g_bat.vbus_cal_ticks     = 0u;
            g_bat.pre_unplug_term_mv = g_bat.terminal_mv;
            g_bat.pre_unplug_load_ma = g_bat.inst_load_ma;
            g_bat.unplug_cal_pending = (g_bat.terminal_mv > 0u &&
                                        g_bat.terminal_mv < S40_CHG_CV_TAPER_START_MV);
        }
    }

    uint16_t sample_mv = (uint16_t)raw_mv;

    uint16_t load_ma = estimate_load_ma(audio_active);
    g_bat.inst_load_ma = load_ma;
    if (!g_bat.initialized) {
        g_bat.avg_load_ma_q4 = (uint16_t)(load_ma << 4u);
    } else {
        int32_t err = (int32_t)((uint32_t)load_ma << 4u) - (int32_t)g_bat.avg_load_ma_q4;
        g_bat.avg_load_ma_q4 = (uint16_t)((int32_t)g_bat.avg_load_ma_q4 + (err / 4));
    }

    uint8_t prev_pct       = g_bat.reported_pct;
    g_bat.vbus_present     = vbus_present;
    g_bat.charging         = vbus_present;
    g_bat.charging_playing = vbus_present && audio_active;

    if (!g_bat.initialized) {
        uint16_t filt_mv     = s40_battery_push_and_trim_mv(sample_mv);
        uint16_t vocv_mv     = compute_vocv_mv(filt_mv, vbus_present, load_ma);
        uint32_t target_cpct = s40_battery_curve_centi_pct(vocv_mv);
        g_bat.terminal_mv    = filt_mv;
        g_bat.vocv_mv        = vocv_mv;
        g_bat.initialized    = true;
        g_bat.filt_centi_pct = target_cpct;
        uint8_t boot_pct     = (uint8_t)((target_cpct + 50u) / 100u);
        if (vbus_present && boot_pct > 99u) { boot_pct = 99u; }
        g_bat.reported_pct   = boot_pct;
        if (vbus_present && filt_mv >= S40_CHG_FULL_TERMINATE_MV &&
            g_bat.filt_centi_pct >= S40_CHG_FULL_MIN_CPCT) {
            g_bat.full_confirm_ticks = 1u;
        }
    } else if (g_bat.vbus_settle_ticks > 0u) {
        g_bat.vbus_settle_ticks--;
    } else {
        if (g_bat.vbus_reseed_pending) {
            g_bat.vbus_reseed_pending = false;
            g_bat.ring_head = 0u;
            g_bat.ring_count = 0u;
        }
        uint16_t filt_mv     = s40_battery_push_and_trim_mv(sample_mv);
        if (vbus_present && g_bat.vbus_cal_ticks > 0u) {
            const bool first_cal = (g_bat.vbus_cal_ticks == S40_BAT_VBUS_CAL_TICKS);
            g_bat.vbus_cal_ticks--;
            if (filt_mv < (S40_CHG_CV_FLOAT_MV - 10u) && g_bat.pre_plug_vocv_mv > 0u) {
                uint32_t r_mohm   = cell_rint_mohm(filt_mv);
                uint32_t extra_ma = (load_ma > S40_LOAD_IDLE_MA) ? (uint32_t)(load_ma - S40_LOAD_IDLE_MA) : 0u;
                uint32_t load_mv  = (extra_ma * r_mohm + 500u) / 1000u;
                uint32_t pol_need = (filt_mv > g_bat.pre_plug_vocv_mv)
                                        ? ((uint32_t)(filt_mv - g_bat.pre_plug_vocv_mv) + load_mv)
                                        : S40_CHG_POL_MIN_MV;
                uint32_t needed = pol_need;
                if (filt_mv > S40_CHG_CV_TAPER_START_MV && pol_need > S40_CHG_CV_TAIL_POL_MV) {
                    /* Back-solve base CC polarization through the 4125..4185 mV CV taper knee
                     * so plugging in at 70-85% SoC calibrates accurately instead of skipping. */
                    uint32_t span = (uint32_t)(S40_CHG_CV_FLOAT_MV - S40_CHG_CV_TAPER_START_MV);
                    uint32_t rem  = (uint32_t)(S40_CHG_CV_FLOAT_MV - filt_mv);
                    needed = S40_CHG_CV_TAIL_POL_MV +
                             (((pol_need - S40_CHG_CV_TAIL_POL_MV) * span + (rem / 2u)) / rem);
                }
                if (needed < S40_CHG_POL_MIN_MV) { needed = S40_CHG_POL_MIN_MV; }
                if (needed > S40_CHG_POL_MAX_MV) { needed = S40_CHG_POL_MAX_MV; }
                if (first_cal || needed > (uint32_t)g_bat.chg_pol_mv) {
                    g_bat.chg_pol_mv = (uint16_t)needed;
                }
            }
        }
        uint16_t vocv_mv     = compute_vocv_mv(filt_mv, vbus_present, load_ma);
        if (!vbus_present && g_bat.unplug_cal_pending) {
            g_bat.unplug_cal_pending = false;
            if (g_bat.pre_unplug_term_mv > vocv_mv) {
                uint32_t r_mohm   = cell_rint_mohm(g_bat.pre_unplug_term_mv);
                uint32_t extra_ma = (g_bat.pre_unplug_load_ma > S40_LOAD_IDLE_MA)
                                        ? (uint32_t)(g_bat.pre_unplug_load_ma - S40_LOAD_IDLE_MA) : 0u;
                uint32_t load_mv  = (extra_ma * r_mohm + 500u) / 1000u;
                uint32_t measured = (uint32_t)(g_bat.pre_unplug_term_mv - vocv_mv) + load_mv;
                if (measured < S40_CHG_POL_MIN_MV) { measured = S40_CHG_POL_MIN_MV; }
                if (measured > S40_CHG_POL_MAX_MV) { measured = S40_CHG_POL_MAX_MV; }
                g_bat.chg_pol_mv = (uint16_t)measured;
            }
        }
        uint32_t target_cpct = s40_battery_curve_centi_pct(vocv_mv);
        g_bat.terminal_mv    = filt_mv;
        g_bat.vocv_mv        = vocv_mv;

        int32_t diff = (int32_t)target_cpct - (int32_t)g_bat.filt_centi_pct;
        int32_t step = (diff / 4 != 0) ? (diff / 4) : ((diff > 0) ? 1 : ((diff < 0) ? -1 : 0));
        if (vbus_present) {
            if (step < 0) { step = 0; }
            if (step > (int32_t)S40_BAT_CHG_SLEW_MAX_CPCT) {
                step = (int32_t)S40_BAT_CHG_SLEW_MAX_CPCT;
            }
        } else {
            if (step > 0) { step = 0; }
            if (step < -(int32_t)S40_BAT_DISCHG_SLEW_MAX_CPCT) {
                step = -(int32_t)S40_BAT_DISCHG_SLEW_MAX_CPCT;
            }
        }
        int32_t next = (int32_t)g_bat.filt_centi_pct + step;
        g_bat.filt_centi_pct = (next < 0) ? 0u : ((next > 10000) ? 10000u : (uint32_t)next);

        if (vbus_present && g_bat.ring_count >= 4u &&
            filt_mv >= S40_CHG_FULL_TERMINATE_MV &&
            g_bat.filt_centi_pct >= S40_CHG_FULL_MIN_CPCT) {
            if (g_bat.full_confirm_ticks < 255u) { g_bat.full_confirm_ticks++; }
        } else {
            g_bat.full_confirm_ticks = 0u;
        }

        uint8_t cand_pct = (uint8_t)((g_bat.filt_centi_pct + 50u) / 100u);
        if (vbus_present) {
            if (g_bat.full_latched || g_bat.full_confirm_ticks >= S40_BAT_FULL_CONFIRM_TICKS) {
                g_bat.full_latched = true;
                g_bat.filt_centi_pct = 10000u;
                g_bat.reported_pct = 100u;
            } else {
                if (cand_pct > 99u) { cand_pct = 99u; }
                if (cand_pct > g_bat.reported_pct &&
                    g_bat.filt_centi_pct >= (uint32_t)g_bat.reported_pct * 100u + (100u - S40_BAT_HYSTERESIS_CPCT)) {
                    g_bat.reported_pct = cand_pct;
                }
            }
        } else if (cand_pct < g_bat.reported_pct) {
            uint32_t thr = ((uint32_t)g_bat.reported_pct * 100u > S40_BAT_HYSTERESIS_CPCT)
                               ? ((uint32_t)g_bat.reported_pct * 100u - S40_BAT_HYSTERESIS_CPCT) : 0u;
            if (g_bat.filt_centi_pct <= thr) { g_bat.reported_pct = cand_pct; }
        }
    }

    s40_battery_alert_t alert = S40_BAT_ALERT_NONE;
    if (vbus_present) {
        if (g_bat.reported_pct > S40_BAT_LOW_WARN_15PCT) { g_bat.warn15_fired = false; }
        if (g_bat.reported_pct > S40_BAT_CRIT_WARN_5PCT) { g_bat.warn5_fired  = false; }
    } else if (g_bat.reported_pct <= S40_BAT_CRIT_WARN_5PCT && !g_bat.warn5_fired) {
        g_bat.warn5_fired = true; g_bat.warn15_fired = true; alert = S40_BAT_ALERT_CRIT_5PCT;
    } else if (g_bat.reported_pct <= S40_BAT_LOW_WARN_15PCT && !g_bat.warn15_fired) {
        g_bat.warn15_fired = true; alert = S40_BAT_ALERT_LOW_15PCT;
    }
    if ((int)alert > (int)g_bat.pending_alert) { g_bat.pending_alert = alert; }

    if (g_bat.reported_pct != prev_pct || vbus_present != prev_vbus ||
        g_bat.charging_playing != prev_cwp || g_bat.full_latched != prev_full) {
        s40_hal_bt_notify_battery_1pct(g_bat.reported_pct);
        uint8_t evt[4] = {
            g_bat.reported_pct, (uint8_t)(g_bat.terminal_mv & 0xFFu),
            (uint8_t)((g_bat.terminal_mv >> 8u) & 0xFFu), s40_battery_get_charging_flags()
        };
        (void)s40_hal_gatt_notify_telemetry(S40_EVT_ID_BATTERY_CHANGED, evt, sizeof(evt));
    }
    return alert;
}

bool s40_battery_consume_low_alert(s40_battery_alert_t *out_alert)
{
    if (g_bat.pending_alert == S40_BAT_ALERT_NONE) { return false; }
    if (out_alert != NULL) { *out_alert = g_bat.pending_alert; }
    g_bat.pending_alert = S40_BAT_ALERT_NONE;
    return true;
}

uint8_t s40_battery_get_percent_1pct(uint16_t *out_mv, bool *out_charging)
{
    if (out_mv != NULL)       { *out_mv       = g_bat.terminal_mv; }
    if (out_charging != NULL) { *out_charging = g_bat.charging && !g_bat.full_latched; }
    return g_bat.reported_pct;
}

uint8_t s40_battery_get_charging_flags(void)
{
    return (uint8_t)(((g_bat.charging && !g_bat.full_latched) ? S40_BAT_FLAG_CHARGING : 0u) |
                     (g_bat.vbus_present ? S40_BAT_FLAG_VBUS_PRESENT : 0u) |
                     (g_bat.full_latched ? S40_BAT_FLAG_FULL_LATCHED : 0u) |
                     (g_bat.charging_playing ? S40_BAT_FLAG_CHARGING_PLAYING : 0u));
}

uint16_t s40_battery_get_vocv_mv(void) { return g_bat.vocv_mv; }

uint16_t s40_battery_get_load_ma(void)
{
    uint16_t avg = (uint16_t)((g_bat.avg_load_ma_q4 + 8u) >> 4u);
    return (avg < S40_LOAD_IDLE_MA) ? S40_LOAD_IDLE_MA : avg;
}

bool s40_battery_is_charging_while_playing(void) { return g_bat.charging_playing; }

uint16_t s40_battery_get_remaining_min(void)
{
    uint32_t load_ma = s40_battery_get_load_ma();
    if (g_bat.vbus_present) {
        if (g_bat.full_latched || g_bat.reported_pct >= 100u) { return 0u; }
        uint32_t rem_cpct = (g_bat.filt_centi_pct < 10000u) ? (10000u - g_bat.filt_centi_pct) : 0u;
        uint32_t need_mah = (S40_CELL_CAPACITY_MAH * rem_cpct + 5000u) / 10000u;
        uint32_t net_ma   = (S40_CHG_NOM_RATE_MA > load_ma) ? (S40_CHG_NOM_RATE_MA - load_ma) : 50u;
        uint32_t mins     = (need_mah * 75u + (net_ma / 2u)) / net_ma; /* includes CV taper */
        return (mins == 0u) ? 1u : ((mins > 65535u) ? 65535u : (uint16_t)mins);
    }
    uint32_t rem_mah = (S40_CELL_CAPACITY_MAH * g_bat.filt_centi_pct + 5000u) / 10000u;
    uint32_t mins    = (rem_mah * 60u + (load_ma / 2u)) / load_ma;
    return (mins > 65535u) ? 65535u : (uint16_t)mins;
}

void s40_battery_get_telemetry(s40_battery_telemetry_t *out)
{
    if (out == NULL) { return; }
    out->percent_1pct   = g_bat.reported_pct;
    out->terminal_mv    = g_bat.terminal_mv;
    out->vocv_mv        = g_bat.vocv_mv;
    out->est_load_ma    = s40_battery_get_load_ma();
    out->remaining_min  = s40_battery_get_remaining_min();
    out->charging_flags = s40_battery_get_charging_flags();
}
