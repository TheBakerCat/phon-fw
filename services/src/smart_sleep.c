/*
 * Haylou S40 Clean-Slate Open Firmware — 4-Tier Lay-Flat Smart Sleep FSM
 *
 * Evaluates desk lay-flat posture and < (8 mg)^2 3-axis micro-variance across
 * ACTIVE -> LIGHT_IDLE -> LAYFLAT_STANDBY -> P11_DEEP_SLEEP, staging P11 WOM
 * watch via s40_hal_p11_stage_wom_watch() -> s40_hal_pm_enter_smart_soff().
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/smart_sleep.h"
#include "s40/bsp/board_pins.h"
#include "s40/drivers/icm42607p.h"
#include "s40/hal/bt_radio.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

#define S40_LAYFLAT_RIGHT_MIN_G     0.75f
#define S40_LAYFLAT_UP_MAX_G        0.35f
#define S40_VARIANCE_WIN_LEN        25u
#define S40_VARIANCE_MAX_G2         0.000064f
#define S40_MOTION_WAKE_ACC_DELTA_G 0.08f
#define S40_MOTION_WAKE_GYRO_DPS    18.0f
#define S40_EVT_ID_SLEEP_TIER       0x06u

typedef struct {
    bool             initialized, audio_streaming, call_active, clock_seeded;
    bool             currently_still, prev_acc_valid;
    s40_power_tier_t tier;
    s40_gesture_cb_t gesture_cb;
    uint16_t         idle_to_standby_sec, layflat_to_deep_sec;
    uint8_t          wom_threshold_mg, gestures_mask, win_idx, win_count;
    uint32_t         last_activity_ms, still_start_ms, standby_enter_ms;
    float            prev_acc_g[3];
    float            win_acc_g[S40_VARIANCE_WIN_LEN][3];
} s40_sleep_fsm_t;

static s40_sleep_fsm_t g_sleep = {
    .tier                = S40_PWR_ACTIVE,
    .idle_to_standby_sec = S40_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC,
    .layflat_to_deep_sec = S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC,
    .wom_threshold_mg    = S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG,
    .gestures_mask       = S40_GESTURE_MASK_ALL
};

static inline float abs_f(float x) { return (x < 0.0f) ? -x : x; }
static inline float max_f(float a, float b) { return (a > b) ? a : b; }

static void set_tier_and_notify(s40_power_tier_t next_tier)
{
    if (g_sleep.tier != next_tier) {
        g_sleep.tier = next_tier;
        uint8_t p[1] = {(uint8_t)next_tier};
        (void)s40_hal_gatt_notify_telemetry(S40_EVT_ID_SLEEP_TIER, p, 1u);
    }
}

static void reset_stillness_window(uint32_t now_ms)
{
    g_sleep.currently_still = false;
    g_sleep.still_start_ms  = now_ms;
    g_sleep.prev_acc_valid  = false;
    g_sleep.win_idx         = 0u;
    g_sleep.win_count       = 0u;
}

static int apply_active_imu_rate(void)
{
    if (!s40_icm_is_online()) { return S40_ERR_IO; }
    if ((g_sleep.gestures_mask & S40_GESTURE_MASK_DOUBLE_TAP) != 0u) { return s40_icm_set_fifo_rate(true); }
    if ((g_sleep.gestures_mask & (S40_GESTURE_MASK_NOD | S40_GESTURE_MASK_SHAKE)) != 0u) {
        return s40_icm_set_fifo_rate(false);
    }
    return s40_icm_enable_lp_accel_12p5hz();
}

static bool eval_unworn_stillness(const s40_icm_sample_t *s, bool *out_spike)
{
    float cur[3] = {s->acc_up_g, s->acc_fwd_g, s->acc_right_g};
    bool spike = g_sleep.prev_acc_valid &&
                 (abs_f(cur[0] - g_sleep.prev_acc_g[0]) > S40_MOTION_WAKE_ACC_DELTA_G ||
                  abs_f(cur[1] - g_sleep.prev_acc_g[1]) > S40_MOTION_WAKE_ACC_DELTA_G ||
                  abs_f(cur[2] - g_sleep.prev_acc_g[2]) > S40_MOTION_WAKE_ACC_DELTA_G);
    if (s->has_gyro && max_f(abs_f(s->gyro_pitch_dps),
                             max_f(abs_f(s->gyro_yaw_dps), abs_f(s->gyro_roll_dps))) > S40_MOTION_WAKE_GYRO_DPS) {
        spike = true;
    }
    g_sleep.prev_acc_valid = true;
    memcpy(g_sleep.prev_acc_g, cur, sizeof(cur));
    memcpy(g_sleep.win_acc_g[g_sleep.win_idx], cur, sizeof(cur));
    g_sleep.win_idx = (uint8_t)((g_sleep.win_idx + 1u) % S40_VARIANCE_WIN_LEN);
    if (g_sleep.win_count < S40_VARIANCE_WIN_LEN) { g_sleep.win_count++; }

    *out_spike = spike;
    if (spike) { return false; }
    if (abs_f(s->acc_right_g) > S40_LAYFLAT_RIGHT_MIN_G && abs_f(s->acc_up_g) < S40_LAYFLAT_UP_MAX_G) {
        return true;
    }
    if (g_sleep.win_count < S40_VARIANCE_WIN_LEN) { return false; }

    float m[3] = {0.0f, 0.0f, 0.0f}, inv = 1.0f / (float)g_sleep.win_count, vsum = 0.0f;
    for (uint8_t i = 0u; i < g_sleep.win_count; i++) {
        m[0] += g_sleep.win_acc_g[i][0]; m[1] += g_sleep.win_acc_g[i][1]; m[2] += g_sleep.win_acc_g[i][2];
    }
    m[0] *= inv; m[1] *= inv; m[2] *= inv;
    for (uint8_t i = 0u; i < g_sleep.win_count; i++) {
        float ex = g_sleep.win_acc_g[i][0] - m[0], ey = g_sleep.win_acc_g[i][1] - m[1], ez = g_sleep.win_acc_g[i][2] - m[2];
        vsum += ex * ex + ey * ey + ez * ez;
    }
    return (vsum * inv) < S40_VARIANCE_MAX_G2;
}

int s40_smart_sleep_init(s40_gesture_cb_t cb)
{
    memset(&g_sleep, 0, sizeof(g_sleep));
    g_sleep.tier                = S40_PWR_ACTIVE;
    g_sleep.gesture_cb          = cb;
    g_sleep.idle_to_standby_sec = S40_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC;
    g_sleep.layflat_to_deep_sec = S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC;
    g_sleep.wom_threshold_mg    = S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG;
    g_sleep.gestures_mask       = S40_GESTURE_MASK_ALL;
    s40_gestures_set_mask(g_sleep.gestures_mask);
    s40_gestures_reset();

    int rc = s40_icm_init();
    if (rc != 0) { return rc; }
    (void)s40_icm_probe_int_pin(NULL);
    rc = apply_active_imu_rate();
    if (rc != 0) { return rc; }
    g_sleep.initialized = true;
    return S40_OK;
}

int s40_smart_sleep_set_config(uint16_t idle_to_standby_sec, uint16_t layflat_to_deep_sec,
                               uint8_t wom_threshold_mg, uint8_t gestures_mask)
{
    if (idle_to_standby_sec == 0u || layflat_to_deep_sec == 0u || wom_threshold_mg == 0u) { return S40_ERR_ARG; }
    g_sleep.idle_to_standby_sec = idle_to_standby_sec;
    g_sleep.layflat_to_deep_sec = layflat_to_deep_sec;
    g_sleep.wom_threshold_mg    = wom_threshold_mg;
    g_sleep.gestures_mask       = (uint8_t)(gestures_mask & S40_GESTURE_MASK_ALL);
    s40_gestures_set_mask(g_sleep.gestures_mask);
    if (g_sleep.initialized) {
        if (g_sleep.tier == S40_PWR_ACTIVE) { (void)apply_active_imu_rate(); }
        else if (g_sleep.tier == S40_PWR_LAYFLAT_STANDBY) { (void)s40_icm_enable_wom_lp(wom_threshold_mg); }
    }
    return S40_OK;
}

void s40_smart_sleep_notify_activity(uint32_t now_ms, bool audio_streaming, bool call_active)
{
    bool was_busy = g_sleep.audio_streaming || g_sleep.call_active;
    g_sleep.clock_seeded = true; g_sleep.audio_streaming = audio_streaming; g_sleep.call_active = call_active;
    if (audio_streaming || call_active) {
        g_sleep.last_activity_ms = now_ms;
        reset_stillness_window(now_ms);
        if (g_sleep.tier != S40_PWR_ACTIVE) { set_tier_and_notify(S40_PWR_ACTIVE); (void)apply_active_imu_rate(); }
    } else if (was_busy || g_sleep.last_activity_ms == 0u) {
        g_sleep.last_activity_ms = now_ms; g_sleep.still_start_ms = now_ms;
    }
}

void s40_smart_sleep_tick(uint32_t now_ms)
{
    static s40_icm_sample_t s_samples[64];
    if (!g_sleep.initialized) { return; }
    if (!g_sleep.clock_seeded) {
        g_sleep.clock_seeded = true; g_sleep.last_activity_ms = now_ms; g_sleep.still_start_ms = now_ms;
    }

    if (g_sleep.tier == S40_PWR_P11_DEEP_SLEEP || g_sleep.tier == S40_PWR_LAYFLAT_STANDBY) {
        uint8_t st2 = 0u;
        if (s40_icm_clear_wom_status(&st2) == 0 && (st2 & 0x07u) != 0u) {
            set_tier_and_notify(S40_PWR_ACTIVE);
            g_sleep.last_activity_ms = now_ms;
            reset_stillness_window(now_ms);
            s40_gestures_reset();
            (void)apply_active_imu_rate();
            if ((g_sleep.gestures_mask & S40_GESTURE_MASK_PICKUP) != 0u && g_sleep.gesture_cb != NULL) {
                g_sleep.gesture_cb(S40_GESTURE_PICKUP);
            }
            return;
        }
        if (g_sleep.tier == S40_PWR_LAYFLAT_STANDBY &&
            (now_ms - g_sleep.standby_enter_ms) >= (uint32_t)g_sleep.layflat_to_deep_sec * 1000u) {
            (void)s40_icm_enable_wom_lp(g_sleep.wom_threshold_mg);
            (void)s40_hal_p11_stage_wom_watch(g_sleep.wom_threshold_mg, s40_icm_get_detected_int_pin());
            set_tier_and_notify(S40_PWR_P11_DEEP_SLEEP);
            s40_hal_pm_enter_smart_soff();
        }
        return;
    }

    size_t count = 0u;
    if (s40_icm_read_fifo(s_samples, 64u, now_ms, &count) == 0) {
        for (size_t i = 0u; i < count; i++) {
            bool spike = false, still = eval_unworn_stillness(&s_samples[i], &spike);
            if (spike) {
                g_sleep.last_activity_ms = s_samples[i].timestamp_ms;
                g_sleep.currently_still  = false;
                g_sleep.still_start_ms   = s_samples[i].timestamp_ms;
                if (g_sleep.tier == S40_PWR_LIGHT_IDLE) { set_tier_and_notify(S40_PWR_ACTIVE); (void)apply_active_imu_rate(); }
            } else if (still) {
                if (!g_sleep.currently_still) { g_sleep.currently_still = true; g_sleep.still_start_ms = s_samples[i].timestamp_ms; }
            } else {
                g_sleep.currently_still = false; g_sleep.still_start_ms = s_samples[i].timestamp_ms;
            }
            if (g_sleep.tier == S40_PWR_ACTIVE) {
                s40_gesture_t g = s40_gestures_feed_sample(
                    s_samples[i].acc_up_g, s_samples[i].acc_fwd_g, s_samples[i].acc_right_g,
                    s_samples[i].gyro_pitch_dps, s_samples[i].gyro_roll_dps, s_samples[i].gyro_yaw_dps,
                    s_samples[i].timestamp_ms, s_samples[i].has_gyro);
                if (g != S40_GESTURE_NONE) {
                    g_sleep.last_activity_ms = s_samples[i].timestamp_ms;
                    reset_stillness_window(s_samples[i].timestamp_ms);
                    if (g_sleep.gesture_cb != NULL) { g_sleep.gesture_cb(g); }
                }
            }
        }
    }

    if (g_sleep.audio_streaming || g_sleep.call_active) { g_sleep.last_activity_ms = now_ms; return; }
    uint32_t standby_ms = (uint32_t)g_sleep.idle_to_standby_sec * 1000u;
    uint32_t light_ms = (standby_ms / 4u > 10000u) ? 10000u : ((standby_ms / 4u < 250u) ? 250u : (standby_ms / 4u));
    if (g_sleep.tier == S40_PWR_ACTIVE && (now_ms - g_sleep.last_activity_ms) >= light_ms) {
        set_tier_and_notify(S40_PWR_LIGHT_IDLE);
        (void)s40_icm_enable_lp_accel_12p5hz();
    }
    if (g_sleep.tier == S40_PWR_LIGHT_IDLE && g_sleep.currently_still && (now_ms - g_sleep.still_start_ms) >= standby_ms) {
        (void)s40_icm_enable_wom_lp(g_sleep.wom_threshold_mg);
        set_tier_and_notify(S40_PWR_LAYFLAT_STANDBY);
        g_sleep.standby_enter_ms = now_ms;
    }
}

s40_power_tier_t s40_smart_sleep_get_tier(void) { return g_sleep.tier; }
uint8_t s40_smart_sleep_get_gestures_mask(void) { return g_sleep.gestures_mask; }
int s40_smart_sleep_get_detected_int_pin(void) { return s40_icm_get_detected_int_pin(); }
uint8_t s40_smart_sleep_get_imu_status_byte(void)
{
    uint8_t st = (uint8_t)((s40_icm_is_online() ? 0x01u : 0x00u) | ((s40_icm_get_detected_int_pin() >= 0) ? 0x02u : 0x00u));
    return (uint8_t)(st | ((g_sleep.gestures_mask & 0x0Fu) << 4u));
}
void s40_smart_sleep_hard_poweroff(void)
{
    (void)s40_icm_power_down();
    s40_hal_pm_enter_hard_poweroff(S40_PIN_POWER_HOLD, S40_PIN_IMU_VDD_EN);
}
