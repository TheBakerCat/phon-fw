/*
 * Phon S40 Firmware — 4-Tier Smart Sleep & Live IMU Wear FSM (E3)
 *
 * Drives ICM-42607-P (0x69, WHO_AM_I=0x60) for:
 *   - 4-tier lay-flat sleep (ACTIVE -> LIGHT_IDLE -> LAYFLAT_STANDBY -> P11_DEEP_SLEEP)
 *   - Wear posture detection (ON_HEAD / ON_NECK / ON_DESK) with auto-pause & auto-ANC
 *   - Head-shake / shock gating into smart_anc.c Speak-to-Chat
 *   - Automatic PC01 VDD power-down (0 uA) whenever all IMU features are disabled
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/smart_sleep.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/led_mgr.h"
#include "phon/services/smart_anc.h"
#include "phon/services/touch_mgr.h"
#include "phon/board/descriptor.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

extern void phon_proto_kv_flush_now(void);

#define PHON_FLAT_UP_MAX_G            0.25f
#define PHON_FLAT_RIGHT_MIN_G         0.85f
#define PHON_WORN_UP_MIN_G            0.40f
#define PHON_WORN_FWD_MIN_G           0.45f
#define PHON_WORN_RIGHT_MAX_G         0.85f
#define PHON_GYRO_BIAS_SEED_MAX_DPS   6.0f
#define PHON_GYRO_BIAS_UPD_MAX_DPS    3.0f
#define PHON_GYRO_BIAS_TAU_MS         8000.0f
#define PHON_IMU_LPF_TAU_MS           150.0f
#define PHON_DESK_GYRO_AC_MAX_DPS     0.55f
#define PHON_DESK_GYRO_LP_MAX_DPS     0.20f
#define PHON_DESK_JITTER_MAX_G        0.015f
#define PHON_DESK_REF_DRIFT_MAX_G     0.008f
#define PHON_ULTRA_GYRO_MAX_DPS       0.12f
#define PHON_ULTRA_JITTER_MAX_G       0.005f
#define PHON_STILL_NORM_MIN_SQ        (0.88f * 0.88f)
#define PHON_STILL_NORM_MAX_SQ        (1.12f * 1.12f)
#define PHON_DOFF_NORM_MIN_SQ         (0.92f * 0.92f)
#define PHON_DOFF_NORM_MAX_SQ         (1.08f * 1.08f)
#define PHON_MOTION_WAKE_ACC_DELTA_G  0.08f
#define PHON_MOTION_WAKE_GYRO_DPS     18.0f
#define PHON_DOFF_MOTION_GYRO_DPS     22.0f
#define PHON_DOFF_PRECEDENT_MAX_MS    12000u
#define PHON_SHAKE_GATE_GYRO_DPS      65.0f
#define PHON_SHAKE_GATE_ACC_DELTA_G   0.35f
#define PHON_SHAKE_GATE_HOLDOFF_MS    650u
#define PHON_WEAR_DOFF_STILL_MS       2800u
#define PHON_WEAR_DOFF_ULTRA_MS       15000u
#define PHON_WEAR_ON_DEBOUNCE_MS      350u
#define PHON_WEAR_RESUME_MAX_MS       300000u
#define PHON_EVT_ID_SLEEP_TIER        0x06u

typedef struct {
    bool             initialized, audio_streaming, call_active, vbus_present, clock_seeded;
    bool             currently_still, prev_acc_valid, ema_valid, has_sample_ts, imu_powered_off;
    bool             gyro_bias_valid, desk_ref_valid, has_doff_motion;
    bool             wear_auto_paused, wear_anc_suspended, wear_prior_wind;
    phon_power_tier_t tier;
    phon_wear_state_t wear_state;
    phon_anc_mode_t   wear_prior_anc;
    phon_anc_depth_t  wear_prior_depth;
    phon_gesture_cb_t gesture_cb;
    uint16_t         idle_to_standby_sec, layflat_to_deep_sec;
    uint8_t          wom_threshold_mg, gestures_mask, imu_flags, auto_off_min;
    uint32_t         last_activity_ms, still_start_ms, standby_enter_ms;
    uint32_t         last_sample_ms, still_ms, flat_still_ms, ultra_flat_still_ms;
    uint32_t         still_enter_ms, last_doff_motion_ms, head_up_ms, wear_pause_ms;
    float            prev_acc_g[3];
    float            acc_lp[3];
    float            gyro_bias_dps[3];
    float            gyro_lp[3];
    float            acc_desk_ref[3];
} phon_sleep_fsm_t;

static phon_sleep_fsm_t g_sleep = {
    .tier                = PHON_PWR_ACTIVE,
    .wear_state          = PHON_WEAR_UNKNOWN,
    .idle_to_standby_sec = PHON_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC,
    .layflat_to_deep_sec = PHON_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC,
    .wom_threshold_mg    = PHON_SLEEP_DEFAULT_WOM_THRESHOLD_MG,
    .gestures_mask       = PHON_GESTURE_MASK_ALL,
    .imu_flags           = PHON_IMU_FLAGS_DEFAULT
};

static inline float abs_f(float x) { return (x < 0.0f) ? -x : x; }
static inline float max_f(float a, float b) { return (a > b) ? a : b; }
static bool imu_features_enabled(void) { return (g_sleep.imu_flags != 0u) || (g_sleep.gestures_mask != 0u); }

static void set_tier_and_notify(phon_power_tier_t next_tier)
{
    if (g_sleep.tier != next_tier) {
        g_sleep.tier = next_tier;
        uint8_t p[1] = { (uint8_t)next_tier };
        (void)phon_hal_gatt_notify_telemetry(PHON_EVT_ID_SLEEP_TIER, p, 1u);
    }
}

static void reset_stillness_window(uint32_t now_ms)
{
    g_sleep.currently_still     = false;
    g_sleep.still_start_ms      = now_ms;
    g_sleep.still_ms            = 0u;
    g_sleep.flat_still_ms       = 0u;
    g_sleep.ultra_flat_still_ms = 0u;
    g_sleep.prev_acc_valid      = false;
    g_sleep.ema_valid           = false;
    g_sleep.desk_ref_valid      = false;
}

static int apply_active_imu_rate(void)
{
    if (!imu_features_enabled()) {
        (void)phon_icm_power_down();
        g_sleep.imu_powered_off = true;
        g_sleep.wear_state      = PHON_WEAR_UNKNOWN;
        return PHON_OK;
    }
    if (g_sleep.imu_powered_off || !phon_icm_is_online()) {
        int rc = phon_icm_init();
        if (rc != PHON_OK) { return rc; }
        g_sleep.imu_powered_off = false;
    }
    if ((g_sleep.gestures_mask & PHON_GESTURE_MASK_DOUBLE_TAP) != 0u) { return phon_icm_set_fifo_rate(true); }
    if ((g_sleep.gestures_mask & (PHON_GESTURE_MASK_NOD | PHON_GESTURE_MASK_SHAKE)) != 0u ||
        (g_sleep.imu_flags & (PHON_IMU_FLAG_SHAKE_SPEAK_GATE | PHON_IMU_FLAG_WEAR_EN)) != 0u) {
        return phon_icm_set_fifo_rate(false);
    }
    return phon_icm_enable_lp_accel_12p5hz();
}

static void try_wear_resume(uint32_t now_ms)
{
    if (!g_sleep.wear_auto_paused) {
        return;
    }
    if ((now_ms - g_sleep.wear_pause_ms) > PHON_WEAR_RESUME_MAX_MS) {
        g_sleep.wear_auto_paused = false;
        return;
    }
    if (g_sleep.call_active || phon_fit_calib_is_running()) {
        /* Preserve wear_auto_paused while held for call/fit so it resumes once released */
        return;
    }
    g_sleep.wear_auto_paused = false;
    if ((g_sleep.imu_flags & PHON_IMU_FLAG_WEAR_PAUSE) != 0u) {
        phon_hal_bt_media_control(PHON_MEDIA_PLAY);
    }
}

static void apply_wear_transition(phon_wear_state_t prev, phon_wear_state_t next, uint32_t now_ms)
{
    bool off_head = (next == PHON_WEAR_ON_NECK || next == PHON_WEAR_ON_DESK);
    if (prev == PHON_WEAR_ON_HEAD && off_head) {
        if ((g_sleep.imu_flags & PHON_IMU_FLAG_WEAR_PAUSE) != 0u &&
            g_sleep.audio_streaming && !g_sleep.call_active && !phon_fit_calib_is_running()) {
            phon_hal_bt_media_control(PHON_MEDIA_PAUSE);
            g_sleep.wear_auto_paused = true;
            g_sleep.wear_pause_ms    = now_ms;
        }
        if ((g_sleep.imu_flags & PHON_IMU_FLAG_WEAR_ANC) != 0u &&
            !g_sleep.call_active && !phon_touch_mgr_is_palm_active()) {
            phon_anc_mode_t cur = phon_anc_get_mode();
            if (cur != PHON_ANC_OFF) {
                g_sleep.wear_prior_anc     = cur;
                g_sleep.wear_prior_depth   = phon_anc_get_depth();
                g_sleep.wear_prior_wind    = phon_anc_get_wind_noise_cancel();
                g_sleep.wear_anc_suspended = true;
                (void)phon_anc_set_mode_raw(PHON_ANC_OFF, g_sleep.wear_prior_depth, false);
            }
        }
    } else if (next == PHON_WEAR_ON_HEAD) {
        if (g_sleep.wear_anc_suspended) {
            g_sleep.wear_anc_suspended = false;
            if (phon_anc_get_mode() == PHON_ANC_OFF) {
                (void)phon_anc_set_mode_raw(g_sleep.wear_prior_anc, g_sleep.wear_prior_depth,
                                           g_sleep.wear_prior_wind);
            }
        }
        try_wear_resume(now_ms);
    }
}

static void update_wear_posture(const phon_icm_sample_t *s, uint32_t dt_ms,
                                bool desk_still, bool ultra_still)
{
    if ((g_sleep.imu_flags & PHON_IMU_FLAG_WEAR_EN) == 0u) {
        g_sleep.wear_state          = PHON_WEAR_UNKNOWN;
        g_sleep.flat_still_ms       = 0u;
        g_sleep.ultra_flat_still_ms = 0u;
        g_sleep.head_up_ms          = 0u;
        return;
    }

    const float a_up = abs_f(s->acc_up_g);
    const float a_rt = abs_f(s->acc_right_g);

    /* Over-ear S40 earcups swivel flat onto a desk on the right/left axis only;
     * supine lying (acc_fwd_g ~= +1.0g) never matches is_flat_desk. */
    const bool is_flat_desk = (a_rt >= PHON_FLAT_RIGHT_MIN_G) && (a_up <= PHON_FLAT_UP_MAX_G);
    /* Sitting, reclining, or lying supine in bed registers as worn pose. */
    const bool is_worn_pose = (a_rt < PHON_WORN_RIGHT_MAX_G) &&
                              ((s->acc_up_g >= PHON_WORN_UP_MIN_G) ||
                               (s->acc_fwd_g >= PHON_WORN_FWD_MIN_G));

    if (is_flat_desk && desk_still) {
        if (g_sleep.flat_still_ms < 600000u) { g_sleep.flat_still_ms += dt_ms; }
        if (ultra_still) {
            if (g_sleep.ultra_flat_still_ms < 600000u) { g_sleep.ultra_flat_still_ms += dt_ms; }
        } else {
            g_sleep.ultra_flat_still_ms = 0u;
        }
    } else {
        g_sleep.flat_still_ms       = 0u;
        g_sleep.ultra_flat_still_ms = 0u;
    }

    if (is_worn_pose) {
        if (g_sleep.head_up_ms < 600000u) { g_sleep.head_up_ms += dt_ms; }
    } else {
        g_sleep.head_up_ms = 0u;
    }

    const bool recent_doff = g_sleep.has_doff_motion &&
                             (g_sleep.still_enter_ms >= g_sleep.last_doff_motion_ms) &&
                             ((g_sleep.still_enter_ms - g_sleep.last_doff_motion_ms) <= PHON_DOFF_PRECEDENT_MAX_MS);
    const bool fast_doff_ready  = is_flat_desk && desk_still && recent_doff &&
                                  (g_sleep.still_ms >= PHON_WEAR_DOFF_STILL_MS) &&
                                  (g_sleep.flat_still_ms >= PHON_WEAR_DOFF_STILL_MS);
    const bool ultra_doff_ready = is_flat_desk && ultra_still &&
                                  (g_sleep.ultra_flat_still_ms >= PHON_WEAR_DOFF_ULTRA_MS);

    if (g_sleep.wear_state != PHON_WEAR_ON_DESK && (fast_doff_ready || ultra_doff_ready)) {
        phon_wear_state_t prev = g_sleep.wear_state;
        g_sleep.wear_state = PHON_WEAR_ON_DESK;
        apply_wear_transition(prev, PHON_WEAR_ON_DESK, s->timestamp_ms);
    } else if (g_sleep.wear_state != PHON_WEAR_ON_HEAD &&
               is_worn_pose && g_sleep.head_up_ms >= PHON_WEAR_ON_DEBOUNCE_MS) {
        phon_wear_state_t prev = g_sleep.wear_state;
        g_sleep.wear_state = PHON_WEAR_ON_HEAD;
        apply_wear_transition(prev, PHON_WEAR_ON_HEAD, s->timestamp_ms);
    }
}

static bool eval_motion_and_stillness(const phon_icm_sample_t *s, uint32_t dt_ms,
                                      bool *out_spike, bool *out_ultra_still)
{
    const float cur[3]  = { s->acc_up_g, s->acc_fwd_g, s->acc_right_g };
    const float gyro[3] = { s->gyro_pitch_dps, s->gyro_yaw_dps, s->gyro_roll_dps };
    float acc_d = 0.0f;
    if (g_sleep.prev_acc_valid) {
        acc_d = max_f(abs_f(cur[0] - g_sleep.prev_acc_g[0]),
                      max_f(abs_f(cur[1] - g_sleep.prev_acc_g[1]), abs_f(cur[2] - g_sleep.prev_acc_g[2])));
    }

    const float gyro_raw_max = s->has_gyro
        ? max_f(abs_f(gyro[0]), max_f(abs_f(gyro[1]), abs_f(gyro[2]))) : 0.0f;

    /* DC gyro ZRO bias tracker (tau = 8000 ms), immune to +-2 dps silicon offset */
    if (s->has_gyro && !g_sleep.gyro_bias_valid &&
        gyro_raw_max <= PHON_GYRO_BIAS_SEED_MAX_DPS && acc_d < 0.05f) {
        memcpy(g_sleep.gyro_bias_dps, gyro, sizeof(gyro));
        g_sleep.gyro_bias_valid = true;
    }

    float gyro_ac[3] = { 0.0f, 0.0f, 0.0f };
    if (s->has_gyro) {
        if (g_sleep.gyro_bias_valid) {
            gyro_ac[0] = gyro[0] - g_sleep.gyro_bias_dps[0];
            gyro_ac[1] = gyro[1] - g_sleep.gyro_bias_dps[1];
            gyro_ac[2] = gyro[2] - g_sleep.gyro_bias_dps[2];
        } else {
            memcpy(gyro_ac, gyro, sizeof(gyro_ac));
        }
    }
    const float gyro_ac_max = s->has_gyro
        ? max_f(abs_f(gyro_ac[0]), max_f(abs_f(gyro_ac[1]), abs_f(gyro_ac[2]))) : 0.0f;

    if (s->has_gyro && g_sleep.gyro_bias_valid &&
        gyro_ac_max < PHON_GYRO_BIAS_UPD_MAX_DPS && acc_d < 0.03f) {
        const float alpha_bias = (dt_ms > 0u)
            ? ((float)dt_ms / (PHON_GYRO_BIAS_TAU_MS + (float)dt_ms))
            : (2.5f / (PHON_GYRO_BIAS_TAU_MS + 2.5f));
        g_sleep.gyro_bias_dps[0] += alpha_bias * (gyro[0] - g_sleep.gyro_bias_dps[0]);
        g_sleep.gyro_bias_dps[1] += alpha_bias * (gyro[1] - g_sleep.gyro_bias_dps[1]);
        g_sleep.gyro_bias_dps[2] += alpha_bias * (gyro[2] - g_sleep.gyro_bias_dps[2]);
    }

    const float norm_sq = cur[0] * cur[0] + cur[1] * cur[1] + cur[2] * cur[2];
    const bool norm_dev = (norm_sq <= PHON_DOFF_NORM_MIN_SQ) || (norm_sq >= PHON_DOFF_NORM_MAX_SQ);
    const bool spike = (acc_d >= PHON_MOTION_WAKE_ACC_DELTA_G) ||
                       (gyro_ac_max >= PHON_MOTION_WAKE_GYRO_DPS) || norm_dev;
    const bool doff_motion = (acc_d >= PHON_MOTION_WAKE_ACC_DELTA_G) ||
                             (gyro_ac_max >= PHON_DOFF_MOTION_GYRO_DPS) || norm_dev;
    if (doff_motion) {
        g_sleep.last_doff_motion_ms = s->timestamp_ms;
        g_sleep.has_doff_motion     = true;
    }

    if ((g_sleep.imu_flags & PHON_IMU_FLAG_SHAKE_SPEAK_GATE) != 0u &&
        (gyro_ac_max >= PHON_SHAKE_GATE_GYRO_DPS || acc_d >= PHON_SHAKE_GATE_ACC_DELTA_G)) {
        phon_smart_anc_notify_head_shake(s->timestamp_ms, PHON_SHAKE_GATE_HOLDOFF_MS);
    }

    g_sleep.prev_acc_valid = true;
    memcpy(g_sleep.prev_acc_g, cur, sizeof(cur));

    /* 150 ms ODR-invariant LPF on accel + AC gyro (passes 0.25 Hz breathing) */
    float jitter_g = 0.0f;
    if (!g_sleep.ema_valid) {
        memcpy(g_sleep.acc_lp, cur, sizeof(cur));
        memcpy(g_sleep.gyro_lp, gyro_ac, sizeof(gyro_ac));
        g_sleep.ema_valid = true;
    } else if (spike) {
        jitter_g = acc_d;
        memcpy(g_sleep.acc_lp, cur, sizeof(cur));
        memcpy(g_sleep.gyro_lp, gyro_ac, sizeof(gyro_ac));
    } else {
        jitter_g = abs_f(cur[0] - g_sleep.acc_lp[0]) +
                   abs_f(cur[1] - g_sleep.acc_lp[1]) +
                   abs_f(cur[2] - g_sleep.acc_lp[2]);
        const float alpha_lp = (dt_ms > 0u)
            ? ((float)dt_ms / (PHON_IMU_LPF_TAU_MS + (float)dt_ms))
            : (2.5f / (PHON_IMU_LPF_TAU_MS + 2.5f));
        for (int k = 0; k < 3; k++) {
            g_sleep.acc_lp[k]  += alpha_lp * (cur[k]     - g_sleep.acc_lp[k]);
            g_sleep.gyro_lp[k] += alpha_lp * (gyro_ac[k] - g_sleep.gyro_lp[k]);
        }
    }

    const float gyro_lp_max = s->has_gyro
        ? max_f(abs_f(g_sleep.gyro_lp[0]), max_f(abs_f(g_sleep.gyro_lp[1]), abs_f(g_sleep.gyro_lp[2]))) : 0.0f;
    const bool norm_ok = (norm_sq >= PHON_STILL_NORM_MIN_SQ) && (norm_sq <= PHON_STILL_NORM_MAX_SQ);
    const bool base_desk_still = (!spike) && norm_ok && (jitter_g < PHON_DESK_JITTER_MAX_G) &&
                                 (!s->has_gyro || (gyro_ac_max < PHON_DESK_GYRO_AC_MAX_DPS &&
                                                   gyro_lp_max < PHON_DESK_GYRO_LP_MAX_DPS));

    bool desk_still = false;
    if (base_desk_still) {
        if (!g_sleep.desk_ref_valid) {
            memcpy(g_sleep.acc_desk_ref, g_sleep.acc_lp, sizeof(g_sleep.acc_desk_ref));
            g_sleep.desk_ref_valid = true;
            g_sleep.still_enter_ms = s->timestamp_ms;
        }
        const float ref_drift = abs_f(g_sleep.acc_lp[0] - g_sleep.acc_desk_ref[0]) +
                                abs_f(g_sleep.acc_lp[1] - g_sleep.acc_desk_ref[1]) +
                                abs_f(g_sleep.acc_lp[2] - g_sleep.acc_desk_ref[2]);
        if (ref_drift < PHON_DESK_REF_DRIFT_MAX_G) {
            desk_still = true;
        } else {
            g_sleep.desk_ref_valid = false;
        }
    } else {
        g_sleep.desk_ref_valid = false;
    }

    const bool ultra_still = desk_still && (jitter_g < PHON_ULTRA_JITTER_MAX_G) &&
                             (!s->has_gyro || (gyro_ac_max < PHON_ULTRA_GYRO_MAX_DPS &&
                                               gyro_lp_max < PHON_ULTRA_GYRO_MAX_DPS));

    if (desk_still) {
        if (g_sleep.still_ms < 3600000u) { g_sleep.still_ms += dt_ms; }
    } else {
        g_sleep.still_ms = 0u;
    }

    *out_spike       = spike;
    *out_ultra_still = ultra_still;
    return desk_still;
}

int phon_smart_sleep_init(phon_gesture_cb_t cb)
{
    memset(&g_sleep, 0, sizeof(g_sleep));
    g_sleep.tier                = PHON_PWR_ACTIVE;
    g_sleep.wear_state          = PHON_WEAR_UNKNOWN;
    g_sleep.gesture_cb          = cb;
    g_sleep.idle_to_standby_sec = PHON_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC;
    g_sleep.layflat_to_deep_sec = PHON_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC;
    g_sleep.wom_threshold_mg    = PHON_SLEEP_DEFAULT_WOM_THRESHOLD_MG;
    g_sleep.gestures_mask       = PHON_GESTURE_MASK_ALL;
    g_sleep.imu_flags           = PHON_IMU_FLAGS_DEFAULT;
    phon_gestures_set_mask(g_sleep.gestures_mask);
    phon_gestures_reset();

    int rc = phon_icm_init();
    if (rc != PHON_OK) { return rc; }
    rc = apply_active_imu_rate();
    if (rc != PHON_OK) { return rc; }
    g_sleep.initialized = true;
    return PHON_OK;
}

int phon_smart_sleep_set_config(uint16_t idle_to_standby_sec, uint16_t layflat_to_deep_sec,
                               uint8_t wom_threshold_mg, uint8_t gestures_mask)
{
    if (idle_to_standby_sec == 0u || wom_threshold_mg == 0u) { return PHON_ERR_ARG; }
    g_sleep.idle_to_standby_sec = idle_to_standby_sec;
    g_sleep.layflat_to_deep_sec = layflat_to_deep_sec;
    g_sleep.wom_threshold_mg    = wom_threshold_mg;
    g_sleep.gestures_mask       = (uint8_t)(gestures_mask & PHON_GESTURE_MASK_ALL);
    phon_gestures_set_mask(g_sleep.gestures_mask);
    if (g_sleep.initialized) {
        if (!imu_features_enabled() || g_sleep.tier == PHON_PWR_ACTIVE) { (void)apply_active_imu_rate(); }
        else if (g_sleep.tier == PHON_PWR_LIGHT_IDLE) {
            if ((g_sleep.gestures_mask & PHON_GESTURE_MASK_DOUBLE_TAP) != 0u) { (void)apply_active_imu_rate(); }
            else { (void)phon_icm_enable_lp_accel_12p5hz(); }
        }
        else if (g_sleep.tier == PHON_PWR_LAYFLAT_STANDBY) { (void)phon_icm_enable_wom_lp(wom_threshold_mg); }
    }
    return PHON_OK;
}

void phon_smart_sleep_get_config(uint16_t *out_idle_s, uint16_t *out_deep_s,
                                uint8_t *out_wom_mg, uint8_t *out_gestures_mask)
{
    if (out_idle_s != NULL)        { *out_idle_s = g_sleep.idle_to_standby_sec; }
    if (out_deep_s != NULL)        { *out_deep_s = g_sleep.layflat_to_deep_sec; }
    if (out_wom_mg != NULL)        { *out_wom_mg = g_sleep.wom_threshold_mg; }
    if (out_gestures_mask != NULL) { *out_gestures_mask = g_sleep.gestures_mask; }
}

int phon_smart_sleep_set_imu_flags(uint8_t imu_flags, uint8_t auto_off_min)
{
    if (auto_off_min > 240u) { return PHON_ERR_ARG; }
    g_sleep.imu_flags    = (uint8_t)(imu_flags & PHON_IMU_FLAGS_MASK);
    g_sleep.auto_off_min = auto_off_min;
    if ((g_sleep.imu_flags & PHON_IMU_FLAG_WEAR_EN) == 0u) {
        g_sleep.wear_state = PHON_WEAR_UNKNOWN;
        g_sleep.wear_auto_paused = false;
        g_sleep.wear_anc_suspended = false;
    }
    if (g_sleep.initialized) {
        if (!imu_features_enabled()) {
            set_tier_and_notify(PHON_PWR_ACTIVE);
            (void)apply_active_imu_rate();
        } else if (g_sleep.tier == PHON_PWR_ACTIVE || g_sleep.imu_powered_off) {
            (void)apply_active_imu_rate();
        }
    }
    return PHON_OK;
}

void phon_smart_sleep_notify_activity(uint32_t now_ms, bool audio_streaming, bool call_active)
{
    const bool prev_streaming = g_sleep.audio_streaming;
    const bool was_busy = g_sleep.audio_streaming || g_sleep.call_active;
    g_sleep.clock_seeded = true;
    g_sleep.audio_streaming = audio_streaming;
    g_sleep.call_active = call_active;

    /* Clear wear_auto_paused ONLY if a fresh false->true stream started while still ON_DESK */
    if (!prev_streaming && audio_streaming && g_sleep.wear_state == PHON_WEAR_ON_DESK) {
        g_sleep.wear_auto_paused = false;
    }
    if (!g_sleep.has_sample_ts) {
        g_sleep.last_sample_ms = now_ms;
        g_sleep.has_sample_ts  = true;
    }
    if (audio_streaming || call_active) {
        g_sleep.last_activity_ms = now_ms;
        g_sleep.still_start_ms   = now_ms;
        if (g_sleep.tier != PHON_PWR_ACTIVE) { set_tier_and_notify(PHON_PWR_ACTIVE); (void)apply_active_imu_rate(); }
    } else if (was_busy || g_sleep.last_activity_ms == 0u) {
        g_sleep.last_activity_ms = now_ms; g_sleep.still_start_ms = now_ms;
    }
    if (g_sleep.wear_state == PHON_WEAR_ON_HEAD && g_sleep.wear_auto_paused && !call_active) {
        try_wear_resume(now_ms);
    }
}

void phon_smart_sleep_set_vbus_present(bool vbus_present)
{
    const bool was_vbus = g_sleep.vbus_present;
    g_sleep.vbus_present = vbus_present;
    if (vbus_present && g_sleep.initialized && g_sleep.tier != PHON_PWR_ACTIVE) {
        const uint32_t now_ms = phon_hal_uptime_ms();
        g_sleep.last_activity_ms = now_ms;
        g_sleep.still_start_ms   = now_ms;
        set_tier_and_notify(PHON_PWR_ACTIVE);
        (void)apply_active_imu_rate();
    } else if (was_vbus && !vbus_present) {
        const uint32_t now_ms = phon_hal_uptime_ms();
        g_sleep.last_activity_ms = now_ms;
        g_sleep.still_start_ms   = now_ms;
    }
}

void phon_smart_sleep_tick(uint32_t now_ms)
{
    static phon_icm_sample_t s_samples[16];
    if (!g_sleep.initialized) { return; }
    if (!g_sleep.clock_seeded) {
        g_sleep.clock_seeded = true; g_sleep.last_activity_ms = now_ms; g_sleep.still_start_ms = now_ms;
        if (!g_sleep.has_sample_ts) { g_sleep.last_sample_ms = now_ms; g_sleep.has_sample_ts = true; }
    }
    if (g_sleep.imu_powered_off || !imu_features_enabled()) {
        if (g_sleep.auto_off_min > 0u && !g_sleep.audio_streaming &&
            !g_sleep.call_active && !g_sleep.vbus_present &&
            (now_ms - g_sleep.last_activity_ms) >= (uint32_t)g_sleep.auto_off_min * 60000u) {
            phon_smart_sleep_hard_poweroff();
        }
        return;
    }
    if (phon_fit_calib_is_running()) {
        g_sleep.last_activity_ms = now_ms;
        return;
    }

    if (g_sleep.tier == PHON_PWR_P11_DEEP_SLEEP || g_sleep.tier == PHON_PWR_LAYFLAT_STANDBY) {
        uint8_t st2 = 0u;
        if (phon_icm_clear_wom_status(&st2) == 0 && (st2 & 0x07u) != 0u) {
            set_tier_and_notify(PHON_PWR_ACTIVE);
            g_sleep.last_activity_ms = now_ms; reset_stillness_window(now_ms); phon_gestures_reset();
            g_sleep.last_sample_ms = now_ms; g_sleep.has_sample_ts = true;
            (void)apply_active_imu_rate();
            if ((g_sleep.gestures_mask & PHON_GESTURE_MASK_PICKUP) != 0u && g_sleep.gesture_cb != NULL) {
                g_sleep.gesture_cb(PHON_GESTURE_PICKUP);
            }
            return;
        }
        if (g_sleep.tier == PHON_PWR_LAYFLAT_STANDBY &&
            g_sleep.layflat_to_deep_sec > 0u &&
            (now_ms - g_sleep.standby_enter_ms) >= (uint32_t)g_sleep.layflat_to_deep_sec * 1000u) {
            phon_led_mgr_force_off(); phon_touch_mgr_cancel_palm(false);
            (void)phon_icm_enable_wom_lp(g_sleep.wom_threshold_mg);
            (void)phon_hal_p11_stage_wom_watch(g_sleep.wom_threshold_mg, phon_icm_get_detected_int_pin());
            set_tier_and_notify(PHON_PWR_P11_DEEP_SLEEP);
            phon_proto_kv_flush_now();
            phon_hal_pm_enter_smart_soff();
        }
        return;
    }

    for (unsigned pass = 0u; pass < 6u; pass++) {
        size_t count = 0u;
        if (phon_icm_read_fifo(s_samples, 16u, now_ms, &count) != 0 || count == 0u) {
            break;
        }
        for (size_t i = 0u; i < count; i++) {
            uint32_t dt_ms = 0u;
            if (!g_sleep.has_sample_ts) {
                g_sleep.last_sample_ms = s_samples[i].timestamp_ms;
                g_sleep.has_sample_ts  = true;
            } else if (s_samples[i].timestamp_ms > g_sleep.last_sample_ms) {
                dt_ms = s_samples[i].timestamp_ms - g_sleep.last_sample_ms;
                if (dt_ms > 250u) { dt_ms = 250u; }
                g_sleep.last_sample_ms = s_samples[i].timestamp_ms;
            }
            bool spike = false, ultra_still = false;
            bool still = eval_motion_and_stillness(&s_samples[i], dt_ms, &spike, &ultra_still);
            update_wear_posture(&s_samples[i], dt_ms, still, ultra_still);
            if (spike) {
                g_sleep.last_activity_ms = s_samples[i].timestamp_ms;
                g_sleep.currently_still  = false; g_sleep.still_start_ms = s_samples[i].timestamp_ms;
                if (g_sleep.tier == PHON_PWR_LIGHT_IDLE) { set_tier_and_notify(PHON_PWR_ACTIVE); (void)apply_active_imu_rate(); }
            } else if (still) {
                if (!g_sleep.currently_still) { g_sleep.currently_still = true; g_sleep.still_start_ms = s_samples[i].timestamp_ms; }
            } else {
                g_sleep.currently_still = false; g_sleep.still_start_ms = s_samples[i].timestamp_ms;
            }
            if (g_sleep.tier == PHON_PWR_ACTIVE && g_sleep.gestures_mask != 0u) {
                phon_gesture_t g = phon_gestures_feed_sample(
                    s_samples[i].acc_up_g, s_samples[i].acc_fwd_g, s_samples[i].acc_right_g,
                    s_samples[i].gyro_pitch_dps, s_samples[i].gyro_roll_dps, s_samples[i].gyro_yaw_dps,
                    s_samples[i].timestamp_ms, s_samples[i].has_gyro);
                if (g != PHON_GESTURE_NONE) {
                    g_sleep.last_activity_ms = s_samples[i].timestamp_ms;
                    reset_stillness_window(s_samples[i].timestamp_ms);
                    if ((g == PHON_GESTURE_SHAKE || g == PHON_GESTURE_DOUBLE_TAP) &&
                        (g_sleep.imu_flags & PHON_IMU_FLAG_SHAKE_SPEAK_GATE) != 0u) {
                        phon_smart_anc_notify_head_shake(s_samples[i].timestamp_ms, 900u);
                    }
                    if (g_sleep.gesture_cb != NULL) { g_sleep.gesture_cb(g); }
                }
            }
        }
        if (count < 16u) {
            break;
        }
    }

    if (g_sleep.wear_state == PHON_WEAR_ON_HEAD && g_sleep.wear_auto_paused) {
        try_wear_resume(now_ms);
    }

    if (g_sleep.audio_streaming || g_sleep.call_active || g_sleep.vbus_present) {
        g_sleep.last_activity_ms = now_ms;
        g_sleep.still_start_ms   = now_ms;
        return;
    }
    if (g_sleep.auto_off_min > 0u && (now_ms - g_sleep.last_activity_ms) >= (uint32_t)g_sleep.auto_off_min * 60000u) {
        phon_smart_sleep_hard_poweroff();
        return;
    }
    uint32_t standby_ms = (uint32_t)g_sleep.idle_to_standby_sec * 1000u;
    uint32_t light_ms = (standby_ms / 4u > 10000u) ? 10000u : ((standby_ms / 4u < 250u) ? 250u : (standby_ms / 4u));
    if (g_sleep.tier == PHON_PWR_ACTIVE && (now_ms - g_sleep.last_activity_ms) >= light_ms) {
        set_tier_and_notify(PHON_PWR_LIGHT_IDLE);
        if ((g_sleep.gestures_mask & PHON_GESTURE_MASK_DOUBLE_TAP) == 0u) {
            (void)phon_icm_enable_lp_accel_12p5hz();
        }
    }
    if (g_sleep.tier == PHON_PWR_LIGHT_IDLE && g_sleep.currently_still && (now_ms - g_sleep.still_start_ms) >= standby_ms) {
        (void)phon_icm_enable_wom_lp(g_sleep.wom_threshold_mg);
        set_tier_and_notify(PHON_PWR_LAYFLAT_STANDBY);
        g_sleep.standby_enter_ms = now_ms;
    }
}

phon_power_tier_t phon_smart_sleep_get_tier(void) { return g_sleep.tier; }
uint8_t phon_smart_sleep_get_gestures_mask(void) { return g_sleep.gestures_mask; }
uint8_t phon_smart_sleep_get_imu_flags(void) { return g_sleep.imu_flags; }
uint8_t phon_smart_sleep_get_auto_off_min(void) { return g_sleep.auto_off_min; }
phon_wear_state_t phon_smart_sleep_get_wear_state(void) { return g_sleep.wear_state; }
int phon_smart_sleep_get_detected_int_pin(void) { return phon_icm_get_detected_int_pin(); }

uint8_t phon_smart_sleep_get_imu_status_byte(void)
{
    uint8_t st = (uint8_t)((phon_icm_is_online() ? 0x01u : 0x00u) |
                           ((phon_icm_get_detected_int_pin() >= 0) ? 0x02u : 0x00u) |
                           (((uint8_t)g_sleep.wear_state & 0x03u) << 2u));
    return (uint8_t)(st | ((g_sleep.gestures_mask & 0x0Fu) << 4u));
}

void phon_smart_sleep_hard_poweroff(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_proto_kv_flush_now();
    phon_led_mgr_force_off();
    phon_touch_mgr_cancel_palm(false);
    (void)phon_icm_power_down();
    phon_hal_pm_enter_hard_poweroff(bd->pin_power_hold, bd->pin_imu_vdd_en);
}
