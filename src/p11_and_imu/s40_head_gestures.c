/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * File: src/p11_and_imu/s40_head_gestures.c
 *
 * 100% Deblobbed 3D Spatial Head Gesture & Shell Double-Tap Classifier
 * (Clean C11 replacement for closed-source SomatosensoryControl.a):
 *
 * Operates in S40 earcup head frame (-X = Up, -Y = Forward, -Z = Right):
 *   1. Head Nod (S40_GESTURE_NOD = 1):
 *      - Pitch angular velocity (gyro_pitch) bipolar pulse (>+90 deg/s <->
 *        <-90 deg/s within 150..700 ms) while yaw & roll peaks < 55% of pitch.
 *   2. Head Shake (S40_GESTURE_SHAKE = 2):
 *      - Yaw angular velocity (gyro_yaw) alternating zero-crossings (>= 2
 *        reversals > 100 deg/s within 180..850 ms) while pitch & roll < 55%
 *        of yaw (cleanly rejecting one-way head turns!).
 *   3. Earcup Shell Double-Tap (S40_GESTURE_DOUBLE_TAP = 3):
 *      - High-pass filtered acc_right (-Z shell normal) jerk spike pair
 *        (> 1.8 g delta, < 35 ms impulse width, inter-tap gap 90..380 ms,
 *        600 ms post-detection refractory cooldown).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_imu_p11.h"

#include <string.h>

static inline float s40_fabsf(float x)
{
    return (x < 0.0f) ? -x : x;
}

static inline float s40_fmaxf(float a, float b)
{
    return (a > b) ? a : b;
}

/* ==========================================================================
 * 1. Classifier Thresholds & Timing Invariants
 * ========================================================================== */

#define S40_NOD_PITCH_THR_DPS           90.0f
#define S40_NOD_QUIET_EXIT_DPS          35.0f
#define S40_NOD_MIN_WINDOW_MS           150u
#define S40_NOD_MAX_WINDOW_MS           700u
#define S40_NOD_CROSS_AXIS_RATIO_MAX    0.55f

#define S40_SHAKE_YAW_THR_DPS           100.0f
#define S40_SHAKE_QUIET_EXIT_DPS        35.0f
#define S40_SHAKE_MIN_REVERSALS         2u      /* >= 3 alternating >100 dps lobes */
#define S40_SHAKE_MIN_WINDOW_MS         180u
#define S40_SHAKE_MAX_WINDOW_MS         850u
#define S40_SHAKE_CROSS_AXIS_RATIO_MAX  0.55f

#define S40_TAP_JERK_DELTA_THR_G        1.80f
#define S40_TAP_RINGDOWN_EXIT_G         0.60f
#define S40_TAP_MAX_WIDTH_MS            35u     /* Strictly < 35 ms impulse width */
#define S40_TAP_MIN_GAP_MS              90u
#define S40_TAP_MAX_GAP_MS              380u
#define S40_TAP_BLANKING_AFTER_IMP_MS   45u
#define S40_TAP_GYRO_VETO_DPS           160.0f

#define S40_GESTURE_REFRACTORY_MS       600u

/* ==========================================================================
 * 2. Deterministic Sub-Sample Timestamp Tracker (Supports 100 Hz & 400 Hz)
 * ========================================================================== */

/* Note: At 400 Hz, frame period is 2.5 ms; tracking internal time in 0.5 ms
 * half-millisecond ticks avoids integer truncation on 2.5 ms FIFO bursts! */
typedef struct {
    uint8_t  enabled_mask;
    bool     has_time_base;
    uint32_t last_frame_ms;
    uint32_t cur_half_ms;
    uint32_t refractory_until_hms;

    /* Head Nod (Pitch) bipolar pulse tracker */
    bool     nod_active;
    int8_t   nod_first_sign;     /* +1 or -1 */
    bool     nod_second_lobe;    /* Reached opposite polarity > 90 deg/s */
    uint32_t nod_start_hms;
    uint32_t nod_last_lobe_hms;
    uint32_t nod_second_hms;
    float    nod_max_pitch;
    float    nod_max_yaw;
    float    nod_max_roll;

    /* Head Shake (Yaw) sliding 3-lobe (>= 2 reversals) tracker */
    uint8_t  shake_lobe_cnt;     /* 0..3 alternating > 100 deg/s lobes */
    int8_t   shake_last_sign;    /* Sign of most recent > 100 deg/s lobe */
    uint32_t shake_lobe_start_hms[3];
    float    shake_lobe_yaw[3];
    uint32_t shake_last_lobe_hms;
    float    shake_win_pitch;
    float    shake_win_roll;

    /* Shell Double-Tap (-Z normal) high-pass impulse pair tracker */
    bool     tap_hp_primed;
    float    tap_prev_z;
    float    tap_hp_z;
    bool     tap_in_impulse;
    uint32_t tap_imp_start_hms;
    float    tap_imp_peak_g;
    float    tap_imp_max_gyro;
    uint32_t tap_blank_until_hms;
    bool     tap_have_first;
    uint32_t tap_first_hms;
} s40_gesture_classifier_t;

static s40_gesture_classifier_t g_gest = {
    .enabled_mask = S40_GESTURE_MASK_ALL
};

void s40_gestures_reset(void)
{
    uint8_t saved_mask = g_gest.enabled_mask;
    memset(&g_gest, 0, sizeof(g_gest));
    g_gest.enabled_mask = saved_mask;
}

void s40_gestures_set_mask(uint8_t gestures_mask)
{
    g_gest.enabled_mask = (uint8_t)(gestures_mask & S40_GESTURE_MASK_ALL);
}

uint8_t s40_gestures_get_mask(void)
{
    return g_gest.enabled_mask;
}

static void reset_nod_tracker(void)
{
    g_gest.nod_active      = false;
    g_gest.nod_first_sign  = 0;
    g_gest.nod_second_lobe = false;
    g_gest.nod_max_pitch   = 0.0f;
    g_gest.nod_max_yaw     = 0.0f;
    g_gest.nod_max_roll    = 0.0f;
}

static void reset_shake_tracker(void)
{
    g_gest.shake_lobe_cnt    = 0u;
    g_gest.shake_last_sign   = 0;
    g_gest.shake_win_pitch   = 0.0f;
    g_gest.shake_win_roll    = 0.0f;
    memset(g_gest.shake_lobe_start_hms, 0, sizeof(g_gest.shake_lobe_start_hms));
    memset(g_gest.shake_lobe_yaw, 0, sizeof(g_gest.shake_lobe_yaw));
}

/* ==========================================================================
 * 3. Per-Frame DSP Update
 * ========================================================================== */

s40_gesture_t s40_gestures_feed_frame(const s40_head_frame_t *frame)
{
    if (frame == NULL) {
        return S40_GESTURE_NONE;
    }

    /* Advance monotonic half-ms clock accurately for both 400 Hz (2.5 ms) & 100 Hz (10 ms) */
    if (!g_gest.has_time_base) {
        g_gest.has_time_base = true;
        g_gest.last_frame_ms = frame->timestamp_ms;
        g_gest.cur_half_ms   = frame->timestamp_ms * 2u;
    } else {
        uint32_t target_hms = frame->timestamp_ms * 2u;
        if (target_hms > g_gest.cur_half_ms + 1u) {
            g_gest.cur_half_ms = target_hms;
        } else {
            /* Sub-millisecond 400 Hz burst frames where integer ms stepped by 2 or 3 */
            g_gest.cur_half_ms += 5u; /* +2.5 ms */
            if (target_hms > g_gest.cur_half_ms + 6u) {
                g_gest.cur_half_ms = target_hms;
            }
        }
        g_gest.last_frame_ms = frame->timestamp_ms;
    }

    const uint32_t now_hms = g_gest.cur_half_ms;
    const bool in_refractory = (now_hms < g_gest.refractory_until_hms);

    const float pitch     = frame->gyro_pitch_dps;
    const float yaw       = frame->gyro_yaw_dps;
    const float roll      = frame->gyro_roll_dps;
    const float abs_pitch = s40_fabsf(pitch);
    const float abs_yaw   = s40_fabsf(yaw);
    const float abs_roll  = s40_fabsf(roll);
    const float max_gyro  = s40_fmaxf(abs_pitch, s40_fmaxf(abs_yaw, abs_roll));

    /* ----------------------------------------------------------------------
     * A. Shell Double-Tap Detector (-Z shell normal high-pass jerk pair)
     * ---------------------------------------------------------------------- */
    if ((g_gest.enabled_mask & S40_GESTURE_MASK_DOUBLE_TAP) != 0u) {
        if (!g_gest.tap_hp_primed) {
            g_gest.tap_hp_primed = true;
            g_gest.tap_prev_z    = frame->acc_right_g;
            g_gest.tap_hp_z      = 0.0f;
        } else {
            /* 1st-order high-pass filter stripping static gravity & head tilt */
            float dz = frame->acc_right_g - g_gest.tap_prev_z;
            g_gest.tap_prev_z = frame->acc_right_g;
            g_gest.tap_hp_z   = 0.82f * (g_gest.tap_hp_z + dz);

            float abs_jerk = s40_fmaxf(s40_fabsf(g_gest.tap_hp_z), s40_fabsf(dz));

            if (g_gest.tap_have_first &&
                (now_hms - g_gest.tap_first_hms) > (S40_TAP_MAX_GAP_MS * 2u)) {
                g_gest.tap_have_first = false;
            }

            if (!in_refractory && now_hms >= g_gest.tap_blank_until_hms) {
                if (!g_gest.tap_in_impulse) {
                    if (abs_jerk > S40_TAP_JERK_DELTA_THR_G) {
                        g_gest.tap_in_impulse   = true;
                        g_gest.tap_imp_start_hms = now_hms;
                        g_gest.tap_imp_peak_g   = abs_jerk;
                        g_gest.tap_imp_max_gyro = max_gyro;
                    }
                } else {
                    if (abs_jerk > g_gest.tap_imp_peak_g) {
                        g_gest.tap_imp_peak_g = abs_jerk;
                    }
                    if (max_gyro > g_gest.tap_imp_max_gyro) {
                        g_gest.tap_imp_max_gyro = max_gyro;
                    }
                    uint32_t width_hms = now_hms - g_gest.tap_imp_start_hms;

                    if (width_hms >= (S40_TAP_MAX_WIDTH_MS * 2u)) {
                        /* Impulse too wide (>= 35 ms): shove/footstep -> reject */
                        g_gest.tap_in_impulse      = false;
                        g_gest.tap_blank_until_hms = now_hms + (S40_TAP_BLANKING_AFTER_IMP_MS * 2u);
                    } else if (abs_jerk < S40_TAP_RINGDOWN_EXIT_G) {
                        /* Clean crisp impulse (< 35 ms) completed! */
                        g_gest.tap_in_impulse      = false;
                        g_gest.tap_blank_until_hms = now_hms + (S40_TAP_BLANKING_AFTER_IMP_MS * 2u);

                        if (g_gest.tap_imp_max_gyro < S40_TAP_GYRO_VETO_DPS) {
                            if (!g_gest.tap_have_first) {
                                g_gest.tap_have_first = true;
                                g_gest.tap_first_hms  = g_gest.tap_imp_start_hms;
                            } else {
                                uint32_t gap_hms = g_gest.tap_imp_start_hms - g_gest.tap_first_hms;
                                if (gap_hms >= (S40_TAP_MIN_GAP_MS * 2u) &&
                                    gap_hms <= (S40_TAP_MAX_GAP_MS * 2u)) {
                                    g_gest.tap_have_first       = false;
                                    g_gest.refractory_until_hms = now_hms + (S40_GESTURE_REFRACTORY_MS * 2u);
                                    reset_nod_tracker();
                                    reset_shake_tracker();
                                    return S40_GESTURE_DOUBLE_TAP;
                                }
                                /* Gap < 90 ms (ringing) ignored; > 380 ms already promoted */
                                if (gap_hms > (S40_TAP_MAX_GAP_MS * 2u)) {
                                    g_gest.tap_first_hms = g_gest.tap_imp_start_hms;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if (!frame->has_gyro || in_refractory) {
        return S40_GESTURE_NONE;
    }

    /* ----------------------------------------------------------------------
     * B. Head Nod Classifier (Pitch bipolar pulse >+90 <-> <-90 in 150..700 ms)
     * ---------------------------------------------------------------------- */
    if ((g_gest.enabled_mask & S40_GESTURE_MASK_NOD) != 0u) {
        if (!g_gest.nod_active) {
            if (abs_pitch > S40_NOD_PITCH_THR_DPS && abs_yaw < abs_pitch) {
                g_gest.nod_active        = true;
                g_gest.nod_first_sign    = (pitch > 0.0f) ? 1 : -1;
                g_gest.nod_second_lobe   = false;
                g_gest.nod_start_hms     = now_hms;
                g_gest.nod_last_lobe_hms = now_hms;
                g_gest.nod_max_pitch     = abs_pitch;
                g_gest.nod_max_yaw       = abs_yaw;
                g_gest.nod_max_roll      = abs_roll;
            }
        } else {
            if (abs_pitch >= S40_NOD_QUIET_EXIT_DPS) {
                g_gest.nod_last_lobe_hms = now_hms;
            }
            if (abs_pitch > g_gest.nod_max_pitch) {
                g_gest.nod_max_pitch = abs_pitch;
            }
            if (abs_yaw > g_gest.nod_max_yaw) {
                g_gest.nod_max_yaw = abs_yaw;
            }
            if (abs_roll > g_gest.nod_max_roll) {
                g_gest.nod_max_roll = abs_roll;
            }

            uint32_t elapsed_hms = now_hms - g_gest.nod_start_hms;
            if (elapsed_hms > (S40_NOD_MAX_WINDOW_MS * 2u) ||
                (!g_gest.nod_second_lobe &&
                 abs_pitch < S40_NOD_QUIET_EXIT_DPS &&
                 (now_hms - g_gest.nod_last_lobe_hms) > (150u * 2u))) {
                reset_nod_tracker();
            } else {
                if (!g_gest.nod_second_lobe) {
                    if ((g_gest.nod_first_sign > 0 && pitch < -S40_NOD_PITCH_THR_DPS) ||
                        (g_gest.nod_first_sign < 0 && pitch > +S40_NOD_PITCH_THR_DPS)) {
                        g_gest.nod_second_lobe = true;
                        g_gest.nod_second_hms  = now_hms;
                    }
                } else if (abs_pitch < S40_NOD_QUIET_EXIT_DPS) {
                    /* Bipolar pulse completed: validate duration & <55% yaw/roll veto */
                    if (elapsed_hms >= (S40_NOD_MIN_WINDOW_MS * 2u) &&
                        elapsed_hms <= (S40_NOD_MAX_WINDOW_MS * 2u) &&
                        g_gest.nod_max_yaw  < (S40_NOD_CROSS_AXIS_RATIO_MAX * g_gest.nod_max_pitch) &&
                        g_gest.nod_max_roll < (S40_NOD_CROSS_AXIS_RATIO_MAX * g_gest.nod_max_pitch)) {
                        g_gest.refractory_until_hms = now_hms + (S40_GESTURE_REFRACTORY_MS * 2u);
                        reset_nod_tracker();
                        reset_shake_tracker();
                        return S40_GESTURE_NOD;
                    }
                    reset_nod_tracker();
                }
            }
        }
    }

    /* ----------------------------------------------------------------------
     * C. Head Shake Classifier (Yaw >= 2 reversals >100 dps in 180..850 ms)
     * ---------------------------------------------------------------------- */
    if ((g_gest.enabled_mask & S40_GESTURE_MASK_SHAKE) != 0u) {
        if (g_gest.shake_lobe_cnt > 0u &&
            ((now_hms - g_gest.shake_last_lobe_hms) > (350u * 2u) ||
             (g_gest.shake_lobe_cnt < 3u &&
              abs_yaw < S40_SHAKE_QUIET_EXIT_DPS &&
              (now_hms - g_gest.shake_last_lobe_hms) > (150u * 2u)))) {
            /* Single one-way head turn settled at rest -> reset cleanly */
            reset_shake_tracker();
        }

        if (g_gest.shake_lobe_cnt > 0u) {
            if (abs_pitch > g_gest.shake_win_pitch) {
                g_gest.shake_win_pitch = abs_pitch;
            }
            if (abs_roll > g_gest.shake_win_roll) {
                g_gest.shake_win_roll = abs_roll;
            }
        }

        if (abs_yaw > S40_SHAKE_YAW_THR_DPS) {
            int8_t sign_now = (yaw > 0.0f) ? 1 : -1;
            if (g_gest.shake_lobe_cnt == 0u) {
                if (abs_pitch < abs_yaw) {
                    g_gest.shake_lobe_cnt          = 1u;
                    g_gest.shake_last_sign         = sign_now;
                    g_gest.shake_lobe_start_hms[0] = now_hms;
                    g_gest.shake_lobe_yaw[0]       = abs_yaw;
                    g_gest.shake_win_pitch         = abs_pitch;
                    g_gest.shake_win_roll          = abs_roll;
                    g_gest.shake_last_lobe_hms     = now_hms;
                }
            } else if (sign_now == g_gest.shake_last_sign) {
                uint8_t idx = (uint8_t)(g_gest.shake_lobe_cnt - 1u);
                if (abs_yaw > g_gest.shake_lobe_yaw[idx]) {
                    g_gest.shake_lobe_yaw[idx] = abs_yaw;
                }
                g_gest.shake_last_lobe_hms = now_hms;
            } else {
                /* Alternating sign reversal > 100 deg/s! */
                g_gest.shake_last_sign     = sign_now;
                g_gest.shake_last_lobe_hms = now_hms;
                if (g_gest.shake_lobe_cnt < 3u) {
                    uint8_t idx = g_gest.shake_lobe_cnt++;
                    g_gest.shake_lobe_start_hms[idx] = now_hms;
                    g_gest.shake_lobe_yaw[idx]       = abs_yaw;
                } else {
                    /* Slide window to latest 3 alternating lobes */
                    g_gest.shake_lobe_start_hms[0] = g_gest.shake_lobe_start_hms[1];
                    g_gest.shake_lobe_start_hms[1] = g_gest.shake_lobe_start_hms[2];
                    g_gest.shake_lobe_start_hms[2] = now_hms;
                    g_gest.shake_lobe_yaw[0]       = g_gest.shake_lobe_yaw[1];
                    g_gest.shake_lobe_yaw[1]       = g_gest.shake_lobe_yaw[2];
                    g_gest.shake_lobe_yaw[2]       = abs_yaw;
                }
            }
        } else if (g_gest.shake_lobe_cnt >= 3u && abs_yaw < S40_SHAKE_QUIET_EXIT_DPS) {
            uint32_t span_hms = now_hms - g_gest.shake_lobe_start_hms[0];
            float max_yaw = s40_fmaxf(g_gest.shake_lobe_yaw[0],
                                      s40_fmaxf(g_gest.shake_lobe_yaw[1], g_gest.shake_lobe_yaw[2]));
            if (span_hms >= (S40_SHAKE_MIN_WINDOW_MS * 2u) &&
                span_hms <= (S40_SHAKE_MAX_WINDOW_MS * 2u) &&
                g_gest.shake_win_pitch < (S40_SHAKE_CROSS_AXIS_RATIO_MAX * max_yaw) &&
                g_gest.shake_win_roll  < (S40_SHAKE_CROSS_AXIS_RATIO_MAX * max_yaw)) {
                g_gest.refractory_until_hms = now_hms + (S40_GESTURE_REFRACTORY_MS * 2u);
                reset_shake_tracker();
                reset_nod_tracker();
                return S40_GESTURE_SHAKE;
            }
            reset_shake_tracker();
        }
    }

    return S40_GESTURE_NONE;
}
