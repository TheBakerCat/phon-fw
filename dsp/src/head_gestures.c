/*
 * 3D Spatial Head Gesture (Nod, Shake) & 400 Hz Earcup Shell Double-Tap Classifier
 */

#include "s40/dsp/head_gestures.h"
#include "dsp_math.h"

#define S40_NOD_PITCH_THR_DPS   90.0f
#define S40_SHAKE_YAW_THR_DPS   100.0f
#define S40_QUIET_EXIT_DPS      35.0f
#define S40_CROSS_MAX_RATIO     0.55f
#define S40_NOD_MIN_HMS         300u
#define S40_NOD_MAX_HMS         1400u
#define S40_SHAKE_MIN_HMS       360u
#define S40_SHAKE_MAX_HMS       1700u
#define S40_TAP_JERK_THR_G      1.80f
#define S40_TAP_RING_G          0.60f
#define S40_TAP_MAX_W_HMS       70u
#define S40_TAP_MIN_GAP_HMS     180u
#define S40_TAP_MAX_GAP_HMS     760u
#define S40_TAP_BLANK_HMS       90u
#define S40_TAP_GYRO_VETO_DPS   160.0f
#define S40_REFRACTORY_HMS      1200u

typedef struct {
    uint8_t  enabled_mask;
    bool     has_time_base;
    uint32_t cur_hms, refractory_until_hms;

    bool     nod_active, nod_second_lobe;
    int8_t   nod_first_sign;
    uint32_t nod_start_hms, nod_last_lobe_hms;
    float    nod_max_pitch, nod_max_yaw, nod_max_roll;

    uint8_t  shake_lobe_cnt;
    int8_t   shake_last_sign;
    uint32_t shake_lobe_hms[3], shake_last_hms;
    float    shake_lobe_yaw[3], shake_win_pitch, shake_win_roll;

    bool     tap_primed, tap_in_imp, tap_have_first;
    float    tap_prev_z, tap_hp_z, tap_imp_max_gyro;
    uint32_t tap_imp_start_hms, tap_blank_until_hms, tap_first_hms;
} s40_gesture_state_t;

static s40_gesture_state_t g_gest = { .enabled_mask = S40_GESTURE_MASK_ALL };

static void clear_nod(void)
{
    g_gest.nod_active = false; g_gest.nod_second_lobe = false;
    g_gest.nod_max_pitch = 0.0f; g_gest.nod_max_yaw = 0.0f; g_gest.nod_max_roll = 0.0f;
}

static void clear_shake(void)
{
    g_gest.shake_lobe_cnt = 0u; g_gest.shake_last_sign = 0;
    g_gest.shake_win_pitch = 0.0f; g_gest.shake_win_roll = 0.0f;
}

void s40_gestures_reset(void)
{
    const uint8_t mask = g_gest.enabled_mask;
    memset(&g_gest, 0, sizeof(g_gest));
    g_gest.enabled_mask = mask;
}

void s40_gestures_set_mask(uint8_t m) { g_gest.enabled_mask = (uint8_t)(m & S40_GESTURE_MASK_ALL); }
uint8_t s40_gestures_get_mask(void) { return g_gest.enabled_mask; }

static s40_gesture_t check_tap(const s40_motion_frame_t *f, uint32_t now, bool refract, float max_gyr)
{
    if ((g_gest.enabled_mask & S40_GESTURE_MASK_DOUBLE_TAP) == 0u) return S40_GESTURE_NONE;
    if (!g_gest.tap_primed) {
        g_gest.tap_primed = true; g_gest.tap_prev_z = f->acc_right_g;
        return S40_GESTURE_NONE;
    }
    const float dz = f->acc_right_g - g_gest.tap_prev_z;
    g_gest.tap_prev_z = f->acc_right_g;
    g_gest.tap_hp_z   = 0.82f * (g_gest.tap_hp_z + dz);
    const float jerk  = s40_dsp_fmaxf(s40_dsp_fabsf(g_gest.tap_hp_z), s40_dsp_fabsf(dz));

    if (g_gest.tap_have_first && (now - g_gest.tap_first_hms) > S40_TAP_MAX_GAP_HMS) {
        g_gest.tap_have_first = false;
    }
    if (refract || now < g_gest.tap_blank_until_hms) return S40_GESTURE_NONE;

    if (!g_gest.tap_in_imp) {
        if (jerk > S40_TAP_JERK_THR_G) {
            g_gest.tap_in_imp = true; g_gest.tap_imp_start_hms = now; g_gest.tap_imp_max_gyro = max_gyr;
        }
        return S40_GESTURE_NONE;
    }
    if (max_gyr > g_gest.tap_imp_max_gyro) g_gest.tap_imp_max_gyro = max_gyr;
    if ((now - g_gest.tap_imp_start_hms) >= S40_TAP_MAX_W_HMS) {
        g_gest.tap_in_imp = false; g_gest.tap_blank_until_hms = now + S40_TAP_BLANK_HMS;
    } else if (jerk < S40_TAP_RING_G) {
        g_gest.tap_in_imp = false; g_gest.tap_blank_until_hms = now + S40_TAP_BLANK_HMS;
        if (g_gest.tap_imp_max_gyro < S40_TAP_GYRO_VETO_DPS) {
            if (!g_gest.tap_have_first) {
                g_gest.tap_have_first = true; g_gest.tap_first_hms = g_gest.tap_imp_start_hms;
            } else {
                const uint32_t gap = g_gest.tap_imp_start_hms - g_gest.tap_first_hms;
                if (gap >= S40_TAP_MIN_GAP_HMS && gap <= S40_TAP_MAX_GAP_HMS) {
                    g_gest.tap_have_first = false;
                    g_gest.refractory_until_hms = now + S40_REFRACTORY_HMS;
                    clear_nod(); clear_shake();
                    return S40_GESTURE_DOUBLE_TAP;
                }
            }
        }
    }
    return S40_GESTURE_NONE;
}

s40_gesture_t s40_gestures_feed_frame(const s40_motion_frame_t *f)
{
    if (f == NULL) return S40_GESTURE_NONE;
    if (!g_gest.has_time_base) {
        g_gest.has_time_base = true; g_gest.cur_hms = f->timestamp_ms * 2u;
    } else {
        const uint32_t tgt = f->timestamp_ms * 2u;
        if (tgt > g_gest.cur_hms + 1u) g_gest.cur_hms = tgt;
        else { g_gest.cur_hms += 5u; if (tgt > g_gest.cur_hms + 6u) g_gest.cur_hms = tgt; }
    }

    const uint32_t now  = g_gest.cur_hms;
    const bool refract  = (now < g_gest.refractory_until_hms);
    const float ap      = s40_dsp_fabsf(f->gyro_pitch_dps);
    const float ay      = s40_dsp_fabsf(f->gyro_yaw_dps);
    const float ar      = s40_dsp_fabsf(f->gyro_roll_dps);
    const float max_gyr = s40_dsp_fmaxf(ap, s40_dsp_fmaxf(ay, ar));

    if (check_tap(f, now, refract, max_gyr) == S40_GESTURE_DOUBLE_TAP) return S40_GESTURE_DOUBLE_TAP;
    if (!f->has_gyro || refract) return S40_GESTURE_NONE;

    if ((g_gest.enabled_mask & S40_GESTURE_MASK_NOD) != 0u) {
        if (!g_gest.nod_active) {
            if (ap > S40_NOD_PITCH_THR_DPS && ay < ap) {
                g_gest.nod_active = true; g_gest.nod_first_sign = (f->gyro_pitch_dps > 0.0f) ? 1 : -1;
                g_gest.nod_second_lobe = false; g_gest.nod_start_hms = now; g_gest.nod_last_lobe_hms = now;
                g_gest.nod_max_pitch = ap; g_gest.nod_max_yaw = ay; g_gest.nod_max_roll = ar;
            }
        } else {
            if (ap >= S40_QUIET_EXIT_DPS) g_gest.nod_last_lobe_hms = now;
            if (ap > g_gest.nod_max_pitch) g_gest.nod_max_pitch = ap;
            if (ay > g_gest.nod_max_yaw)   g_gest.nod_max_yaw = ay;
            if (ar > g_gest.nod_max_roll)  g_gest.nod_max_roll = ar;
            const uint32_t el = now - g_gest.nod_start_hms;
            if (el > S40_NOD_MAX_HMS || (!g_gest.nod_second_lobe && ap < S40_QUIET_EXIT_DPS && (now - g_gest.nod_last_lobe_hms) > 300u)) {
                clear_nod();
            } else if (!g_gest.nod_second_lobe) {
                if ((g_gest.nod_first_sign > 0 && f->gyro_pitch_dps < -S40_NOD_PITCH_THR_DPS) ||
                    (g_gest.nod_first_sign < 0 && f->gyro_pitch_dps > +S40_NOD_PITCH_THR_DPS)) {
                    g_gest.nod_second_lobe = true;
                }
            } else if (ap < S40_QUIET_EXIT_DPS) {
                const bool ok = el >= S40_NOD_MIN_HMS && el <= S40_NOD_MAX_HMS &&
                                g_gest.nod_max_yaw  < (S40_CROSS_MAX_RATIO * g_gest.nod_max_pitch) &&
                                g_gest.nod_max_roll < (S40_CROSS_MAX_RATIO * g_gest.nod_max_pitch);
                clear_nod();
                if (ok) { g_gest.refractory_until_hms = now + S40_REFRACTORY_HMS; clear_shake(); return S40_GESTURE_NOD; }
            }
        }
    }

    if ((g_gest.enabled_mask & S40_GESTURE_MASK_SHAKE) != 0u) {
        if (g_gest.shake_lobe_cnt > 0u &&
            ((now - g_gest.shake_last_hms) > 700u ||
             (g_gest.shake_lobe_cnt < 3u && ay < S40_QUIET_EXIT_DPS && (now - g_gest.shake_last_hms) > 300u))) {
            clear_shake();
        }
        if (g_gest.shake_lobe_cnt > 0u) {
            if (ap > g_gest.shake_win_pitch) g_gest.shake_win_pitch = ap;
            if (ar > g_gest.shake_win_roll)  g_gest.shake_win_roll = ar;
        }
        if (ay > S40_SHAKE_YAW_THR_DPS) {
            const int8_t sn = (f->gyro_yaw_dps > 0.0f) ? 1 : -1;
            if (g_gest.shake_lobe_cnt == 0u && ap < ay) {
                g_gest.shake_lobe_cnt = 1u; g_gest.shake_last_sign = sn;
                g_gest.shake_lobe_hms[0] = now; g_gest.shake_lobe_yaw[0] = ay;
                g_gest.shake_win_pitch = ap; g_gest.shake_win_roll = ar; g_gest.shake_last_hms = now;
            } else if (g_gest.shake_lobe_cnt > 0u && sn == g_gest.shake_last_sign) {
                const uint8_t idx = (uint8_t)(g_gest.shake_lobe_cnt - 1u);
                if (ay > g_gest.shake_lobe_yaw[idx]) g_gest.shake_lobe_yaw[idx] = ay;
                g_gest.shake_last_hms = now;
            } else if (g_gest.shake_lobe_cnt > 0u) {
                g_gest.shake_last_sign = sn; g_gest.shake_last_hms = now;
                if (g_gest.shake_lobe_cnt < 3u) {
                    const uint8_t idx = g_gest.shake_lobe_cnt++;
                    g_gest.shake_lobe_hms[idx] = now; g_gest.shake_lobe_yaw[idx] = ay;
                } else {
                    g_gest.shake_lobe_hms[0] = g_gest.shake_lobe_hms[1];
                    g_gest.shake_lobe_hms[1] = g_gest.shake_lobe_hms[2];
                    g_gest.shake_lobe_hms[2] = now;
                    g_gest.shake_lobe_yaw[0] = g_gest.shake_lobe_yaw[1];
                    g_gest.shake_lobe_yaw[1] = g_gest.shake_lobe_yaw[2];
                    g_gest.shake_lobe_yaw[2] = ay;
                }
            }
        } else if (g_gest.shake_lobe_cnt >= 3u && ay < S40_QUIET_EXIT_DPS) {
            const uint32_t span = now - g_gest.shake_lobe_hms[0];
            const float my = s40_dsp_fmaxf(g_gest.shake_lobe_yaw[0],
                             s40_dsp_fmaxf(g_gest.shake_lobe_yaw[1], g_gest.shake_lobe_yaw[2]));
            const bool ok = span >= S40_SHAKE_MIN_HMS && span <= S40_SHAKE_MAX_HMS &&
                            g_gest.shake_win_pitch < (S40_CROSS_MAX_RATIO * my) &&
                            g_gest.shake_win_roll  < (S40_CROSS_MAX_RATIO * my);
            clear_shake();
            if (ok) { g_gest.refractory_until_hms = now + S40_REFRACTORY_HMS; clear_nod(); return S40_GESTURE_SHAKE; }
        }
    }
    return S40_GESTURE_NONE;
}

s40_gesture_t s40_gestures_feed_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                       float gyro_pitch_dps, float gyro_roll_dps,
                                       float gyro_yaw_dps, uint32_t timestamp_ms, bool has_gyro)
{
    const s40_motion_frame_t f = {
        acc_up_g, acc_fwd_g, acc_right_g, gyro_pitch_dps, gyro_roll_dps, gyro_yaw_dps, timestamp_ms, has_gyro
    };
    return s40_gestures_feed_frame(&f);
}
