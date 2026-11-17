/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * File: src/p11_and_imu/s40_smart_sleep.c
 *
 * 4-Tier Lay-Flat Smart Deep Sleep & IMU Hub Coordinator:
 *   - S40_PWR_ACTIVE (0) -> S40_PWR_LIGHT_IDLE (1) ->
 *     S40_PWR_LAYFLAT_STANDBY (2) -> S40_PWR_P11_DEEP_SLEEP (3).
 *   - Overrides weak SDK hook uint32_t lpctmu_is_sf_keep(void):
 *       returns 1 when Smart Deep Sleep is enabled (keeping PVDD + LRC alive
 *       for P11_NVRAM WOM watch), and returns 0 on manual button hard power-off.
 *   - Protects IO_PORTC_01 (PC01 2.8 V IMU VDD), IO_PORTB_02 (SDA), and
 *     IO_PORTB_03 (SCL) via PORT_PROTECT() across Smart soft_poweroff, while
 *     s40_imu_enter_hard_poweroff() drives PC01 LOW (0.0 uA).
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
 * 1. JL7083F6 (br50) Power & PORT_PROTECT Hooks (power_api.h / power_port.h)
 * ========================================================================== */

#define S40_IO_PORTB_01         17u /* PB01 ADKEY */
#define S40_IO_PORTB_02         18u /* PB02 I2C SDA */
#define S40_IO_PORTB_03         19u /* PB03 I2C SCL */
#define S40_IO_PORTC_01         33u /* PC01 IMU VDD */

#define S40_IO_PORT_PA_MASK     0x007Fu
#define S40_IO_PORT_PB_MASK     0x001Fu
#define S40_IO_PORT_PC_MASK     0x00FFu
#define S40_IO_PORT_PD_MASK     0x03FFu
#define S40_IO_PORT_PF_MASK     0x003Fu
#define S40_IO_PORT_PP_MASK     0x0001u
#define S40_IO_PORT_USB_MASK    0x0003u

/* PCONTROL_CMD constants from br50/asm/power/power_api.h */
#define S40_PCONTROL_PD_VDDIO_KEEP  0x104u
#define S40_PCONTROL_SF_KEEP_LRC    0x108u
#define S40_PCONTROL_SF_VDDIO_KEEP  0x109u
#define S40_PCONTROL_SF_KEEP_NVDD   0x10Au
#define S40_PCONTROL_SF_KEEP_PVDD   0x10Bu
#define S40_VDDIO_KEEP_TYPE_NORMAL  1u /* Hold VDDIOM = 2.8 V across sleep/soff */

#if !defined(S40_HOST_TEST)

extern unsigned int __attribute__((weak)) power_control(unsigned int cmd, unsigned int arg);
extern void __attribute__((weak)) port_protect(unsigned int *gpio_config, unsigned int gpio);
extern void *__attribute__((weak)) __port_init(unsigned int arg);
extern void __attribute__((weak)) power_set_soft_poweroff(void);

static void s40_port_protect_pin(uint32_t gpio_config[7], uint32_t gpio)
{
    if (port_protect != NULL) {
        port_protect((unsigned int *)gpio_config, (unsigned int)gpio);
    } else {
        uint32_t grp = gpio / 16u;
        uint32_t bit = gpio % 16u;
        if (grp < 4u) {
            gpio_config[grp] &= ~(1u << bit);
        } else if (grp == 5u) {
            gpio_config[4] &= ~(1u << bit);
        }
    }
}

#else /* S40_HOST_TEST */

static uint32_t g_sim_soff_protected_mask[7];

static void s40_port_protect_pin(uint32_t gpio_config[7], uint32_t gpio)
{
    uint32_t grp = gpio / 16u;
    uint32_t bit = gpio % 16u;
    uint32_t tbl_idx = (grp < 4u) ? grp : ((grp == 5u) ? 4u : 7u);
    if (tbl_idx < 7u) {
        gpio_config[tbl_idx] &= ~(1u << bit);
        g_sim_soff_protected_mask[tbl_idx] |= (1u << bit);
    }
}

uint32_t s40_imu_sim_get_soff_protected_mask(uint8_t port_group_idx)
{
    return (port_group_idx < 7u) ? g_sim_soff_protected_mask[port_group_idx] : 0u;
}

#endif /* S40_HOST_TEST */

#define PORT_PROTECT(gpio) s40_port_protect_pin(gpio_config, (gpio))

/* ==========================================================================
 * 2. Stillness Physics & 4-Tier Power FSM State
 * ========================================================================== */

#define S40_LAYFLAT_RIGHT_MIN_G     0.75f  /* |acc_right_g| > 0.75g on desk */
#define S40_LAYFLAT_UP_MAX_G        0.35f  /* |acc_up_g| < 0.35g on desk */
#define S40_VARIANCE_WIN_LEN        25u    /* 2.0 s window @ 12.5 Hz */
#define S40_VARIANCE_MAX_G2         0.000064f /* (8 mg)^2 = 6.4e-5 g^2 */
#define S40_MOTION_WAKE_ACC_DELTA_G 0.08f
#define S40_MOTION_WAKE_GYRO_DPS    18.0f

typedef struct {
    bool                     initialized;
    bool                     hard_poweroff_mode;
    uint32_t                 sf_keep_flag;
    s40_power_tier_t         tier;
    s40_deep_sleep_submode_t deep_submode;
    s40_gesture_cb_t         gesture_cb;

    /* Configurable timers & thresholds */
    uint16_t idle_to_standby_sec;
    uint16_t layflat_to_deep_sec;
    uint8_t  wom_threshold_mg;
    uint8_t  gestures_mask;

    /* Activity & stillness tracking */
    bool     audio_streaming;
    bool     call_active;
    bool     clock_seeded;
    uint32_t last_activity_ms;
    uint32_t still_start_ms;
    uint32_t standby_enter_ms;
    bool     currently_unworn_still;

    /* Sliding 3-axis sample ring for variance stillness gate */
    bool     prev_acc_valid;
    float    prev_acc_g[3];
    float    win_acc_g[S40_VARIANCE_WIN_LEN][3];
    uint8_t  win_idx;
    uint8_t  win_count;
} s40_smart_sleep_fsm_t;

static s40_smart_sleep_fsm_t g_sleep = {
    .sf_keep_flag        = 1u,
    .tier                = S40_PWR_ACTIVE,
    .idle_to_standby_sec = S40_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC,
    .layflat_to_deep_sec = S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC,
    .wom_threshold_mg    = S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG,
    .gestures_mask       = S40_GESTURE_MASK_ALL
};

static void reset_stillness_window(uint32_t now_ms)
{
    g_sleep.currently_unworn_still = false;
    g_sleep.still_start_ms         = now_ms;
    g_sleep.prev_acc_valid         = false;
    g_sleep.win_idx                = 0u;
    g_sleep.win_count              = 0u;
}

static int apply_active_imu_mode(void)
{
    if (!s40_imu_is_online()) {
        return -1;
    }
    if ((g_sleep.gestures_mask & S40_GESTURE_MASK_DOUBLE_TAP) != 0u) {
        return s40_icm_configure_fifo_stream(true);  /* 400 Hz LN 6-axis */
    }
    if ((g_sleep.gestures_mask & (S40_GESTURE_MASK_NOD | S40_GESTURE_MASK_SHAKE)) != 0u) {
        return s40_icm_configure_fifo_stream(false); /* 100 Hz LN 6-axis */
    }
    return s40_icm_configure_lp_accel_12p5hz();
}

static bool evaluate_frame_unworn_stillness(const s40_head_frame_t *f, bool *out_motion_spike)
{
    float cur[3] = {f->acc_up_g, f->acc_fwd_g, f->acc_right_g};
    bool motion_spike = false;

    if (g_sleep.prev_acc_valid) {
        float dx = s40_fabsf(cur[0] - g_sleep.prev_acc_g[0]);
        float dy = s40_fabsf(cur[1] - g_sleep.prev_acc_g[1]);
        float dz = s40_fabsf(cur[2] - g_sleep.prev_acc_g[2]);
        if (dx > S40_MOTION_WAKE_ACC_DELTA_G ||
            dy > S40_MOTION_WAKE_ACC_DELTA_G ||
            dz > S40_MOTION_WAKE_ACC_DELTA_G) {
            motion_spike = true;
        }
    }
    if (f->has_gyro) {
        float max_w = s40_fmaxf(s40_fabsf(f->gyro_pitch_dps),
                                s40_fmaxf(s40_fabsf(f->gyro_yaw_dps), s40_fabsf(f->gyro_roll_dps)));
        if (max_w > S40_MOTION_WAKE_GYRO_DPS) {
            motion_spike = true;
        }
    }

    g_sleep.prev_acc_valid = true;
    memcpy(g_sleep.prev_acc_g, cur, sizeof(cur));

    /* Push into 25-sample sliding variance ring */
    memcpy(g_sleep.win_acc_g[g_sleep.win_idx], cur, sizeof(cur));
    g_sleep.win_idx = (uint8_t)((g_sleep.win_idx + 1u) % S40_VARIANCE_WIN_LEN);
    if (g_sleep.win_count < S40_VARIANCE_WIN_LEN) {
        g_sleep.win_count++;
    }

    if (out_motion_spike != NULL) {
        *out_motion_spike = motion_spike;
    }
    if (motion_spike) {
        return false;
    }

    /* Criterion A: Desk lay-flat posture (|acc_right| > 0.75g && |acc_up| < 0.35g) */
    bool is_layflat = (s40_fabsf(f->acc_right_g) > S40_LAYFLAT_RIGHT_MIN_G) &&
                      (s40_fabsf(f->acc_up_g)    < S40_LAYFLAT_UP_MAX_G);
    if (is_layflat) {
        return true;
    }

    /* Criterion B: Arbitrary-posture micro-stillness (< (8 mg)^2 3-axis variance) */
    if (g_sleep.win_count >= S40_VARIANCE_WIN_LEN) {
        float mean[3] = {0.0f, 0.0f, 0.0f};
        for (uint8_t i = 0u; i < g_sleep.win_count; i++) {
            mean[0] += g_sleep.win_acc_g[i][0];
            mean[1] += g_sleep.win_acc_g[i][1];
            mean[2] += g_sleep.win_acc_g[i][2];
        }
        float inv_n = 1.0f / (float)g_sleep.win_count;
        mean[0] *= inv_n;
        mean[1] *= inv_n;
        mean[2] *= inv_n;

        float var_sum = 0.0f;
        for (uint8_t i = 0u; i < g_sleep.win_count; i++) {
            float ex = g_sleep.win_acc_g[i][0] - mean[0];
            float ey = g_sleep.win_acc_g[i][1] - mean[1];
            float ez = g_sleep.win_acc_g[i][2] - mean[2];
            var_sum += (ex * ex) + (ey * ey) + (ez * ez);
        }
        var_sum *= inv_n;
        if (var_sum < S40_VARIANCE_MAX_G2) {
            return true;
        }
    }
    return false;
}

/* ==========================================================================
 * 3. Weak SDK Soft-Poweroff Hooks (lpctmu_is_sf_keep & PORT_PROTECT)
 * ========================================================================== */

uint32_t lpctmu_is_sf_keep(void)
{
    if (g_sleep.hard_poweroff_mode) {
        return 0u;
    }
    return g_sleep.sf_keep_flag;
}

void s40_imu_apply_soff_port_protect(uint32_t gpio_config[7])
{
    if (gpio_config == NULL || g_sleep.hard_poweroff_mode) {
        return;
    }
    /* Keep PC01 HIGH (2.8 V IMU VDD) and PB02/PB03 I2C pads active in Smart soff */
    PORT_PROTECT(S40_IO_PORTC_01);
    PORT_PROTECT(S40_IO_PORTB_02);
    PORT_PROTECT(S40_IO_PORTB_03);

    int int_pin = s40_imu_get_detected_int_pin();
    if (int_pin >= 0) {
        PORT_PROTECT((uint32_t)int_pin);
    }
}

void __attribute__((weak)) gpio_config_soft_poweroff(void)
{
    uint32_t gpio_config[7] = {
        S40_IO_PORT_PA_MASK,
        S40_IO_PORT_PB_MASK,
        S40_IO_PORT_PC_MASK,
        S40_IO_PORT_PD_MASK,
        S40_IO_PORT_PF_MASK,
        S40_IO_PORT_PP_MASK,
        S40_IO_PORT_USB_MASK
    };
    PORT_PROTECT(S40_IO_PORTB_01); /* PB01 power/ADKEY wakeup */
    s40_imu_apply_soff_port_protect(gpio_config);
#if !defined(S40_HOST_TEST)
    if (__port_init != NULL) {
        (void)__port_init((unsigned int)(uintptr_t)gpio_config);
    }
#endif
}

/* ==========================================================================
 * 4. Hardware WOM Wakeup Recovery & Deep-Sleep Entry
 * ========================================================================== */

void s40_sleep_on_hardware_wom_wake(uint32_t now_ms, uint8_t status2)
{
    (void)status2;
    (void)s40_p11_wom_disarm();
    g_sleep.tier            = S40_PWR_ACTIVE;
    g_sleep.deep_submode    = S40_DEEP_SUBMODE_NONE;
    g_sleep.last_activity_ms = now_ms;
    reset_stillness_window(now_ms);
    s40_gestures_reset();
    (void)apply_active_imu_mode();

    if ((g_sleep.gestures_mask & S40_GESTURE_MASK_PICKUP) != 0u &&
        g_sleep.gesture_cb != NULL) {
        g_sleep.gesture_cb(S40_GESTURE_PICKUP);
    }
}

static void enter_tier3_p11_deep_sleep(uint32_t now_ms)
{
    (void)now_ms;
    int int_pin = s40_imu_get_detected_int_pin();
    s40_deep_sleep_submode_t submode = (int_pin >= 0)
        ? S40_DEEP_SUBMODE_3A_P33_INT
        : S40_DEEP_SUBMODE_3B_P11_I2C;

    g_sleep.hard_poweroff_mode = false;
    g_sleep.sf_keep_flag       = 1u; /* lpctmu_is_sf_keep() == 1 */
    g_sleep.deep_submode       = submode;

    /* Ensure ICM-42607-P is armed in 12.5 Hz LP WOM mode */
    (void)s40_icm_configure_wom(g_sleep.wom_threshold_mg);

    /* Stage P11_NVRAM @ 0x00F2165C + configure 2 Hz LPTMR1 / P33 edge */
    (void)s40_p11_wom_stage_nvram(submode, int_pin, 500u);
    if (submode == S40_DEEP_SUBMODE_3B_P11_I2C) {
        (void)s40_p11_wom_enter_bus_handoff();
    }

    /* Record PORT_PROTECT(PC01, PB02, PB03) for soft_poweroff pad latch */
#ifdef S40_HOST_TEST
    memset(g_sim_soff_protected_mask, 0, sizeof(g_sim_soff_protected_mask));
#endif
    gpio_config_soft_poweroff();

#if !defined(S40_HOST_TEST)
    if (power_control != NULL) {
        (void)power_control(S40_PCONTROL_SF_VDDIO_KEEP, S40_VDDIO_KEEP_TYPE_NORMAL);
        (void)power_control(S40_PCONTROL_SF_KEEP_NVDD, 1u);
        (void)power_control(S40_PCONTROL_SF_KEEP_LRC, 1u);
        (void)power_control(S40_PCONTROL_SF_KEEP_PVDD, 1u);
    }
#endif

    g_sleep.tier = S40_PWR_P11_DEEP_SLEEP;

#if !defined(S40_HOST_TEST)
    if (power_set_soft_poweroff != NULL) {
        power_set_soft_poweroff();
    }
#endif
}

/* ==========================================================================
 * 5. Public Subsystem API
 * ========================================================================== */

int s40_imu_p11_init(s40_gesture_cb_t cb)
{
    uint8_t prior_wom_status = 0u;
    bool woke_from_wom = s40_p11_wom_check_and_clear_wakeup(&prior_wom_status);

    memset(&g_sleep, 0, sizeof(g_sleep));
    g_sleep.sf_keep_flag        = 1u;
    g_sleep.tier                = S40_PWR_ACTIVE;
    g_sleep.deep_submode        = S40_DEEP_SUBMODE_NONE;
    g_sleep.gesture_cb          = cb;
    g_sleep.idle_to_standby_sec = S40_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC;
    g_sleep.layflat_to_deep_sec = S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC;
    g_sleep.wom_threshold_mg    = S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG;
    g_sleep.gestures_mask       = S40_GESTURE_MASK_ALL;

    s40_gestures_set_mask(g_sleep.gestures_mask);
    s40_gestures_reset();

    if (s40_icm_hw_power_on_and_probe(woke_from_wom) != 0) {
        return -1;
    }

#if !defined(S40_HOST_TEST)
    if (power_control != NULL) {
        (void)power_control(S40_PCONTROL_PD_VDDIO_KEEP, S40_VDDIO_KEEP_TYPE_NORMAL);
        (void)power_control(S40_PCONTROL_SF_VDDIO_KEEP, S40_VDDIO_KEEP_TYPE_NORMAL);
    }
#endif

    if (apply_active_imu_mode() != 0) {
        return -1;
    }

    g_sleep.initialized = true;

    if (woke_from_wom && cb != NULL &&
        (g_sleep.gestures_mask & S40_GESTURE_MASK_PICKUP) != 0u) {
        cb(S40_GESTURE_PICKUP);
    }
    return 0;
}

int s40_sleep_set_config(uint16_t idle_to_standby_sec, uint16_t layflat_to_deep_sec,
                         uint8_t wom_threshold_mg, uint8_t gestures_mask)
{
    if (idle_to_standby_sec == 0u || layflat_to_deep_sec == 0u || wom_threshold_mg == 0u) {
        return -1;
    }
    g_sleep.idle_to_standby_sec = idle_to_standby_sec;
    g_sleep.layflat_to_deep_sec = layflat_to_deep_sec;
    g_sleep.wom_threshold_mg    = wom_threshold_mg;
    g_sleep.gestures_mask       = (uint8_t)(gestures_mask & S40_GESTURE_MASK_ALL);

    s40_gestures_set_mask(g_sleep.gestures_mask);

    if (g_sleep.initialized && !g_sleep.hard_poweroff_mode) {
        if (g_sleep.tier == S40_PWR_ACTIVE) {
            (void)apply_active_imu_mode();
        } else if (g_sleep.tier == S40_PWR_LAYFLAT_STANDBY) {
            (void)s40_icm_configure_wom(g_sleep.wom_threshold_mg);
        }
    }
    return 0;
}

void s40_sleep_notify_audio_or_bt_activity(uint32_t now_ms, bool audio_streaming, bool call_active)
{
    bool was_busy = g_sleep.audio_streaming || g_sleep.call_active;
    g_sleep.clock_seeded    = true;
    g_sleep.audio_streaming = audio_streaming;
    g_sleep.call_active     = call_active;

    if (audio_streaming || call_active) {
        g_sleep.last_activity_ms = now_ms;
        reset_stillness_window(now_ms);
        if (g_sleep.tier != S40_PWR_ACTIVE && !g_sleep.hard_poweroff_mode) {
            (void)s40_p11_wom_disarm();
            g_sleep.tier         = S40_PWR_ACTIVE;
            g_sleep.deep_submode = S40_DEEP_SUBMODE_NONE;
            (void)apply_active_imu_mode();
        }
    } else if (was_busy || g_sleep.last_activity_ms == 0u) {
        g_sleep.last_activity_ms = now_ms;
        g_sleep.still_start_ms   = now_ms;
    }
}

void s40_imu_poll_fifo_tick(uint32_t now_ms)
{
    if (!g_sleep.initialized || g_sleep.hard_poweroff_mode) {
        return;
    }
    if (!g_sleep.clock_seeded) {
        g_sleep.clock_seeded     = true;
        g_sleep.last_activity_ms = now_ms;
        g_sleep.still_start_ms   = now_ms;
    }

    /* Tier 3: P11 Deep Sleep — check if P11/P33 raised a WOM wakeup */
    if (g_sleep.tier == S40_PWR_P11_DEEP_SLEEP) {
        uint8_t st2 = 0u;
        if (s40_p11_wom_check_and_clear_wakeup(&st2)) {
            s40_sleep_on_hardware_wom_wake(now_ms, st2);
        }
        return;
    }

    /* Tier 2: Lay-Flat Warm Standby — check WOM pickup or advance to Tier 3 */
    if (g_sleep.tier == S40_PWR_LAYFLAT_STANDBY) {
        uint8_t st2 = 0u;
        if (s40_icm_read_reg(S40_ICM_REG_INT_STATUS2, &st2, 1u) == 0 &&
            (st2 & 0x07u) != 0u) {
            s40_sleep_on_hardware_wom_wake(now_ms, st2);
            return;
        }
        uint32_t standby_elapsed_ms = now_ms - g_sleep.standby_enter_ms;
        if (standby_elapsed_ms >= (uint32_t)g_sleep.layflat_to_deep_sec * 1000u) {
            enter_tier3_p11_deep_sleep(now_ms);
        }
        return;
    }

    /* Tier 0 (Active) & Tier 1 (Light Idle): Drain hardware FIFO & process frames */
    static s40_head_frame_t frames[128];
    size_t count = 0u;
    if (s40_icm_drain_fifo_frames(frames, 128u, now_ms, &count) == 0) {
        for (size_t i = 0u; i < count; i++) {
            bool motion_spike = false;
            bool unworn_still = evaluate_frame_unworn_stillness(&frames[i], &motion_spike);

            if (motion_spike) {
                g_sleep.last_activity_ms       = frames[i].timestamp_ms;
                g_sleep.currently_unworn_still = false;
                g_sleep.still_start_ms         = frames[i].timestamp_ms;
                if (g_sleep.tier == S40_PWR_LIGHT_IDLE) {
                    g_sleep.tier = S40_PWR_ACTIVE;
                    (void)apply_active_imu_mode();
                }
            } else if (unworn_still) {
                if (!g_sleep.currently_unworn_still) {
                    g_sleep.currently_unworn_still = true;
                    g_sleep.still_start_ms         = frames[i].timestamp_ms;
                }
            } else {
                g_sleep.currently_unworn_still = false;
                g_sleep.still_start_ms         = frames[i].timestamp_ms;
            }

            if (g_sleep.tier == S40_PWR_ACTIVE) {
                s40_gesture_t g = s40_gestures_feed_frame(&frames[i]);
                if (g != S40_GESTURE_NONE) {
                    g_sleep.last_activity_ms = frames[i].timestamp_ms;
                    reset_stillness_window(frames[i].timestamp_ms);
                    if (g_sleep.gesture_cb != NULL) {
                        g_sleep.gesture_cb(g);
                    }
                }
            }
        }
    }

    if (g_sleep.audio_streaming || g_sleep.call_active) {
        g_sleep.last_activity_ms = now_ms;
        return;
    }

    /* Tier 0 -> Tier 1 transition after brief audio-idle quiet window */
    uint32_t standby_ms = (uint32_t)g_sleep.idle_to_standby_sec * 1000u;
    uint32_t light_idle_delay_ms = standby_ms / 4u;
    if (light_idle_delay_ms > 10000u) {
        light_idle_delay_ms = 10000u;
    } else if (light_idle_delay_ms < 250u) {
        light_idle_delay_ms = 250u;
    }

    if (g_sleep.tier == S40_PWR_ACTIVE &&
        (now_ms - g_sleep.last_activity_ms) >= light_idle_delay_ms) {
        g_sleep.tier = S40_PWR_LIGHT_IDLE;
        (void)s40_icm_configure_lp_accel_12p5hz();
    }

    /* Tier 1 -> Tier 2 transition once unworn lay-flat / micro-stillness >= idle_to_standby_sec */
    if (g_sleep.tier == S40_PWR_LIGHT_IDLE &&
        g_sleep.currently_unworn_still &&
        (now_ms - g_sleep.still_start_ms) >= standby_ms) {
        (void)s40_icm_configure_wom(g_sleep.wom_threshold_mg);
        g_sleep.tier             = S40_PWR_LAYFLAT_STANDBY;
        g_sleep.standby_enter_ms = now_ms;
    }
}

s40_power_tier_t s40_sleep_get_tier(void)
{
    return g_sleep.tier;
}

s40_deep_sleep_submode_t s40_sleep_get_deep_submode(void)
{
    return g_sleep.deep_submode;
}

uint8_t s40_sleep_get_gestures_mask(void)
{
    return g_sleep.gestures_mask;
}

uint8_t s40_imu_get_status_byte(void)
{
    /* Matches s40_device_state_snapshot_t.imu_status:
     *   bit0: online, bit1: int1_wired, bits4..7: gestures_mask */
    uint8_t st = 0u;
    if (s40_imu_is_online()) {
        st |= (1u << 0);
    }
    if (s40_imu_get_detected_int_pin() >= 0) {
        st |= (1u << 1);
    }
    st |= (uint8_t)((g_sleep.gestures_mask & 0x0Fu) << 4);
    return st;
}

int s40_imu_enter_hard_poweroff(void)
{
    /* Manual button hard power-off:
     *   - lpctmu_is_sf_keep() returns 0 (cuts PVDD + P11 CPU in soft_poweroff)
     *   - Omits PORT_PROTECT(PC01, PB02, PB03)
     *   - Drives PC01 LOW -> 0.0 uA IMU supply draw */
    g_sleep.hard_poweroff_mode = true;
    g_sleep.sf_keep_flag       = 0u;
    g_sleep.deep_submode       = S40_DEEP_SUBMODE_NONE;
    (void)s40_p11_wom_disarm();

#ifdef S40_HOST_TEST
    memset(g_sim_soff_protected_mask, 0, sizeof(g_sim_soff_protected_mask));
#endif
    gpio_config_soft_poweroff();

    return s40_icm_hw_power_off_rail();
}
