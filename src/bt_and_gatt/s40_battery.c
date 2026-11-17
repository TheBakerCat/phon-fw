/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Module: 1% Resolution Battery Telemetry Engine (s40_battery.c)
 *
 * Implements:
 *   1. Exact 12-point calibrated LiPo discharge curve (3100..4120 mV) extracted
 *      from stock Haylou S40 v1.0.3.0 app.bin+0xad700 (XIP 0x040AD800) with
 *      0.01% (centi-percent) piecewise-linear interpolation -> 1% resolution.
 *   2. 10-bit PMU SARADC ratiometric calibration against trimmed MBG08 (800 mV)
 *      bandgap + 8-sample trimmed-mean oversampling window.
 *   3. Dynamic load-current IR sag compensation (Idle vs AAC/SBC/LC3 vs
 *      96 kHz LDAC + Hybrid ANC) and USB-C VBUS charge polarization offset.
 *   4. Direction-locked monotonic discharge / charge hysteresis filter pushing
 *      synchronized 1% updates to BLE BAS (0x180F/0x2A19), Custom GATT, & HFP.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_gatt_proto.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__has_include)
#if __has_include("s40/s40_audio_eq.h")
#include "s40/s40_audio_eq.h"
#define S40_BAT_HAS_AUDIO_EQ_H 1
#endif
#if __has_include("s40/s40_ota_rescue.h")
#include "s40/s40_ota_rescue.h"
#define S40_BAT_HAS_OTA_H 1
#endif
#endif

#ifndef S40_BAT_HAS_AUDIO_EQ_H
typedef enum {
    S40_ANC_OFF          = 0,
    S40_ANC_ON           = 1,
    S40_ANC_TRANSPARENCY = 2,
    S40_ANC_ADAPTIVE     = 3
} s40_anc_mode_t;
extern s40_anc_mode_t s40_anc_get_mode(void);
#endif

#ifndef S40_BAT_HAS_OTA_H
extern void s40_log(const char *fmt, ...);
#endif

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
extern uint32_t adc_value_to_voltage(uint32_t adc_vbg, uint32_t adc_value);
#endif

/* ==========================================================================
 * Stock S40 v1.0.3.0 Calibrated 12-Point LiPo Curve (app.bin + 0xAD700)
 * ========================================================================== */
typedef struct {
    uint8_t  soc_pct;
    uint16_t voltage_mv;
} s40_bat_curve_pt_t;

static const s40_bat_curve_pt_t k_s40_lipo_curve[12] = {
    {   0U, 3100U },
    {   5U, 3200U },
    {  10U, 3400U },
    {  20U, 3460U },
    {  30U, 3540U },
    {  40U, 3630U },
    {  50U, 3710U },
    {  60U, 3770U },
    {  70U, 3830U },
    {  80U, 3890U },
    {  90U, 3940U },
    { 100U, 4120U }
};

#define S40_BAT_CURVE_LEN           12U

/* JL7083F6 PMU SARADC & LiPo electrical constants */
#define S40_PMU_MBG08_MV            800U    /* Internal eFuse-trimmed MBG08 reference */
#define S40_PMU_VBAT_DIV_RATIO      4U      /* ADC_CH_PMU_VBAT_4 = 1/4 * VBAT */
#define S40_SARADC_MAX_RAW          1023U   /* 10-bit SARADC full scale */

/* Internal pouch cell DC resistance (mOhm) and load currents (mA) */
#define S40_CELL_RINT_NOM_MOHM      180U    /* Nominal 25 C cell + protection FET R_int */
#define S40_CELL_RINT_LOWSOC_MOHM   225U    /* Elevated R_int below 3460 mV knee */

#define S40_LOAD_IDLE_MA            8U      /* BT PageScan + BLE Adv idle */
#define S40_LOAD_STD_AUDIO_MA       16U     /* AAC / SBC / LC3 48 kHz decode + DAC */
#define S40_LOAD_LDAC_EXTRA_MA      12U     /* Extra draw for 96 kHz / 990 kbps LDAC */
#define S40_LOAD_ANC_EXTRA_MA       10U     /* 4-mic Hybrid FF+FB ANC engine + biases */

/* Charging polarization offset (<= 20 mA S40 safe internal charger / USB VBUS) */
#define S40_CHG_POLARIZATION_MV     28U
#define S40_CHG_CV_TAPER_START_MV   4110U
#define S40_CHG_FULL_TERMINATE_MV   4155U

/* Trimmed-mean oversampling window */
#define S40_BAT_OSR_WINDOW          8U

/* Hysteresis threshold in centi-percent (0.35% = 35 centi-pct) */
#define S40_BAT_HYSTERESIS_CPCT     35U

typedef struct {
    bool     initialized;
    bool     charging;
    bool     full_latched;
    uint16_t ring_mv[S40_BAT_OSR_WINDOW];
    uint8_t  ring_head;
    uint8_t  ring_count;
    uint16_t terminal_mv;       /* Filtered terminal VBAT in mV */
    uint16_t vocv_mv;           /* IR-sag / charge compensated V_OCV in mV */
    uint32_t filt_centi_pct;    /* 0 .. 10000 (0.00% .. 100.00%) */
    uint8_t  reported_pct;      /* Monotonic 0 .. 100% */
} s40_battery_ctx_t;

static s40_battery_ctx_t g_bat = {
    .initialized    = false,
    .charging       = false,
    .full_latched   = false,
    .ring_mv        = { 0 },
    .ring_head      = 0,
    .ring_count     = 0,
    .terminal_mv    = 3800U,
    .vocv_mv        = 3800U,
    .filt_centi_pct = 6500U,
    .reported_pct   = 65U
};

/* ==========================================================================
 * Piecewise-Linear Centi-Percent (0..10000) Lookup on S40 12-Point Curve
 * ========================================================================== */
static uint32_t s40_battery_curve_centi_pct(uint16_t vocv_mv)
{
    if (vocv_mv <= k_s40_lipo_curve[0].voltage_mv) {
        return 0U;
    }
    if (vocv_mv >= k_s40_lipo_curve[S40_BAT_CURVE_LEN - 1U].voltage_mv) {
        return 10000U;
    }

    for (uint32_t i = 0U; i < (S40_BAT_CURVE_LEN - 1U); i++) {
        uint16_t v_lo = k_s40_lipo_curve[i].voltage_mv;
        uint16_t v_hi = k_s40_lipo_curve[i + 1U].voltage_mv;
        if (vocv_mv >= v_lo && vocv_mv <= v_hi) {
            uint32_t p_lo_cpct = (uint32_t)k_s40_lipo_curve[i].soc_pct * 100U;
            uint32_t p_hi_cpct = (uint32_t)k_s40_lipo_curve[i + 1U].soc_pct * 100U;
            uint32_t dv = (uint32_t)(v_hi - v_lo);
            uint32_t dp = p_hi_cpct - p_lo_cpct;
            uint32_t num = (uint32_t)(vocv_mv - v_lo) * dp + (dv / 2U);
            return p_lo_cpct + (num / dv);
        }
    }
    return 10000U;
}

uint8_t s40_battery_curve_lookup_1pct(uint16_t vocv_mv)
{
    uint32_t cpct = s40_battery_curve_centi_pct(vocv_mv);
    uint32_t pct = (cpct + 50U) / 100U;
    return (pct > 100U) ? 100U : (uint8_t)pct;
}

/* ==========================================================================
 * Trimmed-Mean Oversampling Filter (Rejects RF 3-DH5 / LE 2M TX Spikes)
 * ========================================================================== */
static uint16_t s40_battery_push_and_trim_mv(uint16_t sample_mv)
{
    g_bat.ring_mv[g_bat.ring_head] = sample_mv;
    g_bat.ring_head = (uint8_t)((g_bat.ring_head + 1U) % S40_BAT_OSR_WINDOW);
    if (g_bat.ring_count < S40_BAT_OSR_WINDOW) {
        g_bat.ring_count++;
    }

    if (g_bat.ring_count < 4U) {
        uint32_t sum = 0U;
        for (uint8_t i = 0U; i < g_bat.ring_count; i++) {
            sum += g_bat.ring_mv[i];
        }
        return (uint16_t)((sum + (g_bat.ring_count / 2U)) / g_bat.ring_count);
    }

    uint16_t v_min = 0xFFFFU;
    uint16_t v_max = 0U;
    uint32_t sum   = 0U;
    for (uint8_t i = 0U; i < g_bat.ring_count; i++) {
        uint16_t v = g_bat.ring_mv[i];
        sum += v;
        if (v < v_min) {
            v_min = v;
        }
        if (v > v_max) {
            v_max = v;
        }
    }
    sum -= (uint32_t)v_min + (uint32_t)v_max;
    uint32_t denom = (uint32_t)(g_bat.ring_count - 2U);
    return (uint16_t)((sum + (denom / 2U)) / denom);
}

/* ==========================================================================
 * Estimate Dynamic System Load Current & Compensate V_OCV
 * ========================================================================== */
static uint16_t s40_battery_compute_vocv_mv(uint16_t vbat_mv, bool vbus_present, bool audio_active)
{
    if (vbus_present) {
        /* USB-C VBUS charging: remove polarization rise, tapering near CV top-off */
        if (vbat_mv >= S40_CHG_FULL_TERMINATE_MV) {
            return vbat_mv;
        }
        uint16_t offset_mv = S40_CHG_POLARIZATION_MV;
        if (vbat_mv > S40_CHG_CV_TAPER_START_MV) {
            uint32_t rem = (uint32_t)(S40_CHG_FULL_TERMINATE_MV - vbat_mv);
            uint32_t span = (uint32_t)(S40_CHG_FULL_TERMINATE_MV - S40_CHG_CV_TAPER_START_MV);
            offset_mv = (uint16_t)((S40_CHG_POLARIZATION_MV * rem) / span);
        }
        return (vbat_mv > offset_mv) ? (uint16_t)(vbat_mv - offset_mv) : 0U;
    }

    /* Discharging: compensate I_sys * R_int sag across Idle / Audio / LDAC / ANC */
    uint32_t i_load_ma = S40_LOAD_IDLE_MA;
    if (audio_active) {
        i_load_ma = S40_LOAD_STD_AUDIO_MA;
        if (s40_bt_get_audio_mode() == S40_AUDIO_MODE_CLASSIC_LDAC) {
            i_load_ma += S40_LOAD_LDAC_EXTRA_MA;
        }
    }
    if (s40_anc_get_mode() != S40_ANC_OFF) {
        i_load_ma += S40_LOAD_ANC_EXTRA_MA;
    }

    uint32_t r_int_mohm = (vbat_mv < 3460U) ? S40_CELL_RINT_LOWSOC_MOHM : S40_CELL_RINT_NOM_MOHM;
    uint32_t ir_comp_mv = (i_load_ma * r_int_mohm + 500U) / 1000U;
    uint32_t vocv = (uint32_t)vbat_mv + ir_comp_mv;
    return (vocv > 4350U) ? 4350U : (uint16_t)vocv;
}

/* ==========================================================================
 * Public Lifecycle & Sample Ingestion API
 * ========================================================================== */

void s40_battery_init(void)
{
    memset(&g_bat, 0, sizeof(g_bat));
    g_bat.terminal_mv    = 3800U;
    g_bat.vocv_mv        = 3800U;
    g_bat.filt_centi_pct = s40_battery_curve_centi_pct(3800U);
    g_bat.reported_pct   = (uint8_t)((g_bat.filt_centi_pct + 50U) / 100U);
}

void s40_battery_feed_adc_sample(uint16_t vbat_raw, uint16_t vbg_raw,
                                 bool vbus_present, bool audio_active)
{
    if (vbg_raw == 0U) {
        return;
    }
    if (vbat_raw > S40_SARADC_MAX_RAW) {
        vbat_raw = S40_SARADC_MAX_RAW;
    }
    if (vbg_raw > S40_SARADC_MAX_RAW) {
        vbg_raw = S40_SARADC_MAX_RAW;
    }

    /* Ratiometric SARADC conversion against MBG08 (800 mV) * 4x VBAT_4 divider */
    uint32_t raw_vbat_mv;
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    raw_vbat_mv = adc_value_to_voltage((uint32_t)vbg_raw, (uint32_t)vbat_raw) * S40_PMU_VBAT_DIV_RATIO;
#else
    uint32_t numer = (uint32_t)vbat_raw * (S40_PMU_MBG08_MV * S40_PMU_VBAT_DIV_RATIO);
    raw_vbat_mv = (numer + ((uint32_t)vbg_raw / 2U)) / (uint32_t)vbg_raw;
#endif
    if (raw_vbat_mv > 5000U) {
        raw_vbat_mv = 5000U;
    }

    /* Reset oversampling ring if VBUS plug state toggled to avoid stale rail lag */
    bool prev_charging = g_bat.charging;
    if (g_bat.initialized && (vbus_present != prev_charging)) {
        g_bat.ring_count = 0U;
        g_bat.ring_head  = 0U;
        if (!vbus_present) {
            g_bat.full_latched = false;
        }
    }

    uint16_t filtered_vbat_mv = s40_battery_push_and_trim_mv((uint16_t)raw_vbat_mv);
    uint16_t vocv_mv = s40_battery_compute_vocv_mv(filtered_vbat_mv, vbus_present, audio_active);
    uint32_t target_cpct = s40_battery_curve_centi_pct(vocv_mv);

    g_bat.terminal_mv = filtered_vbat_mv;
    g_bat.vocv_mv     = vocv_mv;
    g_bat.charging    = vbus_present;

    uint8_t prev_pct = g_bat.reported_pct;

    if (!g_bat.initialized) {
        g_bat.initialized    = true;
        g_bat.filt_centi_pct = target_cpct;
        g_bat.reported_pct   = (uint8_t)((target_cpct + 50U) / 100U);
        if (vbus_present && filtered_vbat_mv >= S40_CHG_FULL_TERMINATE_MV) {
            g_bat.full_latched = true;
            g_bat.reported_pct = 100U;
        }
    } else {
        /* Smooth IIR centi-percent tracking (alpha = 0.25) */
        int32_t diff = (int32_t)target_cpct - (int32_t)g_bat.filt_centi_pct;
        int32_t step = diff / 4;
        if (step == 0 && diff != 0) {
            step = (diff > 0) ? 1 : -1;
        }
        int32_t next_cpct = (int32_t)g_bat.filt_centi_pct + step;
        if (next_cpct < 0) {
            next_cpct = 0;
        } else if (next_cpct > 10000) {
            next_cpct = 10000;
        }
        g_bat.filt_centi_pct = (uint32_t)next_cpct;

        uint8_t cand_pct = (uint8_t)((g_bat.filt_centi_pct + 50U) / 100U);

        if (vbus_present) {
            /* Monotonic charging: SoC never ticks downward while VBUS is present */
            if (filtered_vbat_mv >= S40_CHG_FULL_TERMINATE_MV) {
                g_bat.full_latched   = true;
                g_bat.filt_centi_pct = 10000U;
                g_bat.reported_pct   = 100U;
            } else if (cand_pct > g_bat.reported_pct) {
                uint32_t thresh_cpct = (uint32_t)g_bat.reported_pct * 100U +
                                       (100U - S40_BAT_HYSTERESIS_CPCT);
                if (g_bat.filt_centi_pct >= thresh_cpct) {
                    g_bat.reported_pct = cand_pct;
                }
            }
        } else {
            /* Monotonic discharging: SoC never rebounds upward on load removal */
            if (cand_pct < g_bat.reported_pct) {
                uint32_t thresh_cpct = ((uint32_t)g_bat.reported_pct * 100U > S40_BAT_HYSTERESIS_CPCT)
                                       ? ((uint32_t)g_bat.reported_pct * 100U - S40_BAT_HYSTERESIS_CPCT)
                                       : 0U;
                if (g_bat.filt_centi_pct <= thresh_cpct) {
                    g_bat.reported_pct = cand_pct;
                }
            }
        }
    }

    /* Synchronized 1%-granularity push across BLE BAS 0x180F, Custom GATT, & HFP */
    if (g_bat.reported_pct != prev_pct || vbus_present != prev_charging) {
        s40_gatt_notify_battery_1pct(g_bat.reported_pct);
        s40_bt_on_hfp_battery_changed(g_bat.reported_pct);

        uint8_t evt_payload[4];
        evt_payload[0] = g_bat.reported_pct;
        evt_payload[1] = (uint8_t)(g_bat.terminal_mv & 0xFFU);
        evt_payload[2] = (uint8_t)((g_bat.terminal_mv >> 8U) & 0xFFU);
        evt_payload[3] = (uint8_t)((g_bat.charging ? 0x01U : 0x00U) |
                                   (vbus_present ? 0x02U : 0x00U) |
                                   (g_bat.full_latched ? 0x04U : 0x00U));
        s40_gatt_notify_gesture_or_state((uint8_t)S40_EVT_BATTERY_CHANGED,
                                         evt_payload, sizeof(evt_payload));
    }
}

uint8_t s40_battery_get_percent_1pct(uint16_t *out_mv, bool *out_charging)
{
    if (out_mv != NULL) {
        *out_mv = g_bat.terminal_mv;
    }
    if (out_charging != NULL) {
        *out_charging = g_bat.charging && !g_bat.full_latched;
    }
    return g_bat.reported_pct;
}

uint16_t s40_battery_get_vocv_mv(void)
{
    return g_bat.vocv_mv;
}
