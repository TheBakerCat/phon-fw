/*
 * 3D Spatial Head Gesture (Nod, Shake) & 400 Hz Earcup Shell Double-Tap Classifier
 */

#include "phon/dsp/head_gestures.h"
#include "dsp_math.h"

#define PHON_NOD_PITCH_THR_DPS   90.0f
#define PHON_SHAKE_YAW_THR_DPS   100.0f
#define PHON_QUIET_EXIT_DPS      35.0f
#define PHON_CROSS_MAX_RATIO     0.55f
#define PHON_NOD_MIN_HMS         300u
#define PHON_NOD_MAX_HMS         1400u
#define PHON_SHAKE_MIN_HMS       360u
#define PHON_SHAKE_MAX_HMS       1700u
#define PHON_TAP_JERK_THR_G      1.80f
#define PHON_TAP_RING_G          0.60f
#define PHON_TAP_MAX_W_HMS       70u
#define PHON_TAP_MIN_GAP_HMS     180u
#define PHON_TAP_MAX_GAP_HMS     760u
#define PHON_TAP_BLANK_HMS       90u
#define PHON_TAP_GYRO_VETO_DPS   160.0f
#define PHON_REFRACTORY_HMS      1200u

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
} phon_gesture_state_t;

static phon_gesture_state_t g_gest = { .enabled_mask = PHON_GESTURE_MASK_ALL };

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

void phon_gestures_reset(void)
{
    const uint8_t mask = g_gest.enabled_mask;
    memset(&g_gest, 0, sizeof(g_gest));
    g_gest.enabled_mask = mask;
}

void phon_gestures_set_mask(uint8_t m) { g_gest.enabled_mask = (uint8_t)(m & PHON_GESTURE_MASK_ALL); }
uint8_t phon_gestures_get_mask(void) { return g_gest.enabled_mask; }

static phon_gesture_t check_tap(const phon_motion_frame_t *f, uint32_t now, bool refract, float max_gyr)
{
    if ((g_gest.enabled_mask & PHON_GESTURE_MASK_DOUBLE_TAP) == 0u) return PHON_GESTURE_NONE;
    if (!g_gest.tap_primed) {
        g_gest.tap_primed = true; g_gest.tap_prev_z = f->acc_right_g;
        return PHON_GESTURE_NONE;
    }
    const float dz = f->acc_right_g - g_gest.tap_prev_z;
    g_gest.tap_prev_z = f->acc_right_g;
    g_gest.tap_hp_z   = 0.82f * (g_gest.tap_hp_z + dz);
    const float jerk  = phon_dsp_fmaxf(phon_dsp_fabsf(g_gest.tap_hp_z), phon_dsp_fabsf(dz));

    if (g_gest.tap_have_first && (now - g_gest.tap_first_hms) > PHON_TAP_MAX_GAP_HMS) {
        g_gest.tap_have_first = false;
    }
    if (refract || now < g_gest.tap_blank_until_hms) return PHON_GESTURE_NONE;

    if (!g_gest.tap_in_imp) {
        if (jerk > PHON_TAP_JERK_THR_G) {
            g_gest.tap_in_imp = true; g_gest.tap_imp_start_hms = now; g_gest.tap_imp_max_gyro = max_gyr;
        }
        return PHON_GESTURE_NONE;
    }
    if (max_gyr > g_gest.tap_imp_max_gyro) g_gest.tap_imp_max_gyro = max_gyr;
    if ((now - g_gest.tap_imp_start_hms) >= PHON_TAP_MAX_W_HMS) {
        g_gest.tap_in_imp = false; g_gest.tap_blank_until_hms = now + PHON_TAP_BLANK_HMS;
    } else if (jerk < PHON_TAP_RING_G) {
        g_gest.tap_in_imp = false; g_gest.tap_blank_until_hms = now + PHON_TAP_BLANK_HMS;
        if (g_gest.tap_imp_max_gyro < PHON_TAP_GYRO_VETO_DPS) {
            if (!g_gest.tap_have_first) {
                g_gest.tap_have_first = true; g_gest.tap_first_hms = g_gest.tap_imp_start_hms;
            } else {
                const uint32_t gap = g_gest.tap_imp_start_hms - g_gest.tap_first_hms;
                if (gap >= PHON_TAP_MIN_GAP_HMS && gap <= PHON_TAP_MAX_GAP_HMS) {
                    g_gest.tap_have_first = false;
                    g_gest.refractory_until_hms = now + PHON_REFRACTORY_HMS;
                    clear_nod(); clear_shake();
                    return PHON_GESTURE_DOUBLE_TAP;
                }
            }
        }
    }
    return PHON_GESTURE_NONE;
}

phon_gesture_t phon_gestures_feed_frame(const phon_motion_frame_t *f)
{
    if (f == NULL) return PHON_GESTURE_NONE;
    if (!g_gest.has_time_base) {
        g_gest.has_time_base = true; g_gest.cur_hms = f->timestamp_ms * 2u;
    } else {
        const uint32_t tgt = f->timestamp_ms * 2u;
        if (tgt > g_gest.cur_hms + 1u) g_gest.cur_hms = tgt;
        else { g_gest.cur_hms += 5u; if (tgt > g_gest.cur_hms + 6u) g_gest.cur_hms = tgt; }
    }

    const uint32_t now  = g_gest.cur_hms;
    const bool refract  = (now < g_gest.refractory_until_hms);
    const float ap      = phon_dsp_fabsf(f->gyro_pitch_dps);
    const float ay      = phon_dsp_fabsf(f->gyro_yaw_dps);
    const float ar      = phon_dsp_fabsf(f->gyro_roll_dps);
    const float max_gyr = phon_dsp_fmaxf(ap, phon_dsp_fmaxf(ay, ar));

    if (check_tap(f, now, refract, max_gyr) == PHON_GESTURE_DOUBLE_TAP) return PHON_GESTURE_DOUBLE_TAP;
    if (!f->has_gyro || refract) return PHON_GESTURE_NONE;

    if ((g_gest.enabled_mask & PHON_GESTURE_MASK_NOD) != 0u) {
        if (!g_gest.nod_active) {
            if (ap > PHON_NOD_PITCH_THR_DPS && ay < ap) {
                g_gest.nod_active = true; g_gest.nod_first_sign = (f->gyro_pitch_dps > 0.0f) ? 1 : -1;
                g_gest.nod_second_lobe = false; g_gest.nod_start_hms = now; g_gest.nod_last_lobe_hms = now;
                g_gest.nod_max_pitch = ap; g_gest.nod_max_yaw = ay; g_gest.nod_max_roll = ar;
            }
        } else {
            if (ap >= PHON_QUIET_EXIT_DPS) g_gest.nod_last_lobe_hms = now;
            if (ap > g_gest.nod_max_pitch) g_gest.nod_max_pitch = ap;
            if (ay > g_gest.nod_max_yaw)   g_gest.nod_max_yaw = ay;
            if (ar > g_gest.nod_max_roll)  g_gest.nod_max_roll = ar;
            const uint32_t el = now - g_gest.nod_start_hms;
            if (el > PHON_NOD_MAX_HMS || (!g_gest.nod_second_lobe && ap < PHON_QUIET_EXIT_DPS && (now - g_gest.nod_last_lobe_hms) > 300u)) {
                clear_nod();
            } else if (!g_gest.nod_second_lobe) {
                if ((g_gest.nod_first_sign > 0 && f->gyro_pitch_dps < -PHON_NOD_PITCH_THR_DPS) ||
                    (g_gest.nod_first_sign < 0 && f->gyro_pitch_dps > +PHON_NOD_PITCH_THR_DPS)) {
                    g_gest.nod_second_lobe = true;
                }
            } else if (ap < PHON_QUIET_EXIT_DPS) {
                const bool ok = el >= PHON_NOD_MIN_HMS && el <= PHON_NOD_MAX_HMS &&
                                g_gest.nod_max_yaw  < (PHON_CROSS_MAX_RATIO * g_gest.nod_max_pitch) &&
                                g_gest.nod_max_roll < (PHON_CROSS_MAX_RATIO * g_gest.nod_max_pitch);
                clear_nod();
                if (ok) { g_gest.refractory_until_hms = now + PHON_REFRACTORY_HMS; clear_shake(); return PHON_GESTURE_NOD; }
            }
        }
    }

    if ((g_gest.enabled_mask & PHON_GESTURE_MASK_SHAKE) != 0u) {
        if (g_gest.shake_lobe_cnt > 0u &&
            ((now - g_gest.shake_last_hms) > 700u ||
             (g_gest.shake_lobe_cnt < 3u && ay < PHON_QUIET_EXIT_DPS && (now - g_gest.shake_last_hms) > 300u))) {
            clear_shake();
        }
        if (g_gest.shake_lobe_cnt > 0u) {
            if (ap > g_gest.shake_win_pitch) g_gest.shake_win_pitch = ap;
            if (ar > g_gest.shake_win_roll)  g_gest.shake_win_roll = ar;
        }
        if (ay > PHON_SHAKE_YAW_THR_DPS) {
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
        } else if (g_gest.shake_lobe_cnt >= 3u && ay < PHON_QUIET_EXIT_DPS) {
            const uint32_t span = now - g_gest.shake_lobe_hms[0];
            const float my = phon_dsp_fmaxf(g_gest.shake_lobe_yaw[0],
                             phon_dsp_fmaxf(g_gest.shake_lobe_yaw[1], g_gest.shake_lobe_yaw[2]));
            const bool ok = span >= PHON_SHAKE_MIN_HMS && span <= PHON_SHAKE_MAX_HMS &&
                            g_gest.shake_win_pitch < (PHON_CROSS_MAX_RATIO * my) &&
                            g_gest.shake_win_roll  < (PHON_CROSS_MAX_RATIO * my);
            clear_shake();
            if (ok) { g_gest.refractory_until_hms = now + PHON_REFRACTORY_HMS; clear_nod(); return PHON_GESTURE_SHAKE; }
        }
    }
    return PHON_GESTURE_NONE;
}

phon_gesture_t phon_gestures_feed_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                       float gyro_pitch_dps, float gyro_roll_dps,
                                       float gyro_yaw_dps, uint32_t timestamp_ms, bool has_gyro)
{
    const phon_motion_frame_t f = {
        acc_up_g, acc_fwd_g, acc_right_g, gyro_pitch_dps, gyro_roll_dps, gyro_yaw_dps, timestamp_ms, has_gyro
    };
    return phon_gestures_feed_frame(&f);
}
