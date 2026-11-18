/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * File: tests/test_imu_gestures_sleep.c
 *
 * Native Host Verification Suite (C11, -Wall -Wextra -Werror, ASan + UBSan):
 *   1. Bit-banged I2C0 (PB03/PB02 @ 0x69), PC01 power rail, WHO_AM_I (0x60/0x67)
 *      & <2 ms Boot INT1/INT2 0b101010 GPIO Auto-Discovery (Wired vs NC).
 *   2. MREG1 indirect access (0x79/0x7A/0x7B + MCLK_RDY) & WOM setup (0x4B..0x4D).
 *   3. S40 tranval_t earcup mounting transform & deblobbed 3D Spatial Gestures:
 *      Head Nod, Head Shake, one-way Head-Turn rejection, diagonal cross-axis
 *      veto, and 400 Hz Earcup Shell Double-Tap (+ wide-shock & refractory guards).
 *   4. 4-Tier Lay-Flat Smart Sleep FSM -> P11_NVRAM (0x00F2165C) staging ->
 *      Sub-mode 3B (2 Hz LPTMR1 + PB_SEL bit-bang I2C INT_STATUS2 pickup wake)
 *      & Sub-mode 3A (P33 hardware edge wake) + PC01=LOW hard power-off!
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_HOST_TEST
#define S40_HOST_TEST 1
#endif

#include "s40/s40_imu_p11.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define TEST_ASSERT(cond, msg)                                                      \
    do {                                                                            \
        if (!(cond)) {                                                              \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg));       \
            exit(EXIT_FAILURE);                                                     \
        }                                                                           \
    } while (0)

/* Recorded callback log */
static s40_gesture_t g_cb_log[32];
static size_t        g_cb_count = 0u;

static void reset_cb_log(void)
{
    memset(g_cb_log, 0, sizeof(g_cb_log));
    g_cb_count = 0u;
}

static void on_test_gesture(s40_gesture_t gesture)
{
    if (g_cb_count < (sizeof(g_cb_log) / sizeof(g_cb_log[0]))) {
        g_cb_log[g_cb_count++] = gesture;
    }
}

/* ==========================================================================
 * Test 1: PC01 Rail, WHO_AM_I (0x60 & 0x67), and <2 ms INT1/INT2 Auto-Probe
 * ========================================================================== */
static void test_boot_probe_and_whoami(void)
{
    /* 1A. Stock S40 hardware: ICM-42607-P (0x60), INT1/INT2 unconnected (NC) */
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, -1, -1);
    reset_cb_log();

    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "ICM-42607-P (0x60) init must succeed");
    TEST_ASSERT(s40_imu_sim_is_pc01_high(), "PC01 must be driven HIGH (2.8 V IMU VDD)");
    TEST_ASSERT(s40_imu_is_online(), "IMU must report online");
    TEST_ASSERT(s40_imu_get_whoami() == 0x60u, "WHO_AM_I must match 0x60");
    TEST_ASSERT(s40_imu_get_detected_int_pin() == -1, "NC PCB must report -1 INT pin");
    TEST_ASSERT(s40_imu_get_detected_int_line() == 0, "NC PCB must report INT line 0");
    TEST_ASSERT((s40_imu_get_status_byte() & 0x03u) == 0x01u, "status bit0=1, bit1=0");

    /* 1B. Forward-compatible ICM-42670-P (0x67) with INT1 wired to PC05 (GPIO 37) */
    const int k_pc05_gpio = 2 * 16 + 5; /* IO_PORTC_05 = 37 */
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42670P, k_pc05_gpio, -1);
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "ICM-42670-P (0x67) init must succeed");
    TEST_ASSERT(s40_imu_get_whoami() == 0x67u, "WHO_AM_I must match 0x67");
    TEST_ASSERT(s40_imu_get_detected_int_pin() == k_pc05_gpio,
                "0b101010 probe must auto-discover INT1 on PC05 (37)");
    TEST_ASSERT(s40_imu_get_detected_int_line() == 1, "Discovered line must be INT1 (1)");
    TEST_ASSERT((s40_imu_get_status_byte() & 0x03u) == 0x03u, "status bit0=1, bit1=1");

    /* 1C. INT2 wired to unallocated PD05 (GPIO 53) */
    const int k_pd05_gpio = 3 * 16 + 5; /* IO_PORTD_05 = 53 */
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, -1, k_pd05_gpio);
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "INT2 probe init must succeed");
    TEST_ASSERT(s40_imu_get_detected_int_pin() == k_pd05_gpio,
                "0b101010 probe must auto-discover INT2 on PD05 (53)");
    TEST_ASSERT(s40_imu_get_detected_int_line() == 2, "Discovered line must be INT2 (2)");

    /* 1D. Allocated ANC mic pin PA05 (GPIO 5) must NEVER be probed/disturbed */
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, 5, -1);
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "Init must succeed");
    TEST_ASSERT(s40_imu_get_detected_int_pin() == -1,
                "Allocated ANC mic pin PA05 must be excluded from GPIO scan");

    /* 1E. Unexpected WHO_AM_I (e.g. 0xFF bus float) must fail cleanly */
    s40_imu_sim_reset_all(0xFFu, -1, -1);
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) != 0, "Invalid WHO_AM_I must return error");
    TEST_ASSERT(!s40_imu_is_online(), "IMU must report offline after failed init");

    printf("[PASS] test_boot_probe_and_whoami\n");
}

/* ==========================================================================
 * Test 2: MREG1 Indirect Engine, WOM Registers & S40 Earcup Axis Transform
 * ========================================================================== */
static void test_mreg1_wom_and_axis_transform(void)
{
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, -1, -1);
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "Init must succeed");

    /* Put IMU in register sleep (IDLE=0) first to prove MCLK_RDY handshake works! */
    TEST_ASSERT(s40_icm_enter_register_sleep() == 0, "Enter register sleep");
    TEST_ASSERT((s40_imu_sim_peek_bank0_reg(S40_ICM_REG_PWR_MGMT0) & 0x10u) == 0u,
                "IDLE bit must be 0 in sleep");

    TEST_ASSERT(s40_icm_write_mreg1(0x4Bu, 0x2Au) == 0, "MREG1 write must wake MCLK");
    uint8_t rd_val = 0u;
    TEST_ASSERT(s40_icm_read_mreg1(0x4Bu, &rd_val) == 0, "MREG1 read must succeed");
    TEST_ASSERT(rd_val == 0x2Au, "MREG1 readback must equal 0x2A");
    TEST_ASSERT((s40_imu_sim_peek_bank0_reg(S40_ICM_REG_PWR_MGMT0) & 0x10u) == 0u,
                "IDLE bit must be restored to 0 after MREG1 access");

    /* Verify hardware WOM setup for 62 mg (~16 LSB * 3.90625 mg = 62.5 mg) */
    TEST_ASSERT(s40_icm_configure_wom(62u) == 0, "Configure WOM 62 mg");
    TEST_ASSERT(s40_imu_sim_peek_mreg1_reg(S40_ICM_MREG1_ACCEL_WOM_X_THR) == 16u, "WOM_X_THR == 16");
    TEST_ASSERT(s40_imu_sim_peek_mreg1_reg(S40_ICM_MREG1_ACCEL_WOM_Y_THR) == 16u, "WOM_Y_THR == 16");
    TEST_ASSERT(s40_imu_sim_peek_mreg1_reg(S40_ICM_MREG1_ACCEL_WOM_Z_THR) == 16u, "WOM_Z_THR == 16");
    TEST_ASSERT(s40_imu_sim_peek_bank0_reg(S40_ICM_REG_ACCEL_CONFIG0) == 0x0Cu,
                "ACCEL_CONFIG0 must be +-16g @ 12.5 Hz LP (0x0C)");
    TEST_ASSERT(s40_imu_sim_peek_bank0_reg(S40_ICM_REG_WOM_CONFIG) == 0x0Bu,
                "WOM_CONFIG must be differential (WOM_MODE=1), OR-ed (INT_MODE=0), enabled (0x0B)");
    TEST_ASSERT(s40_imu_sim_peek_bank0_reg(S40_ICM_REG_PWR_MGMT0) == 0x02u,
                "PWR_MGMT0 must be LP Accel with IDLE cleared (0x02)");

    /* Verify stock S40 tranval_t @ 0x04007F6A (-X=Up, -Y=Fwd, -Z=Right) */
    const int16_t raw_acc[3]  = {-2048, -1024, -512};
    const int16_t raw_gyro[3] = {-16384, 8192, -4096};
    s40_head_frame_t hf;
    s40_icm_transform_raw_to_head(raw_acc, raw_gyro, true, 1234u, &hf);

    TEST_ASSERT(fabsf(hf.acc_up_g - 1.0f) < 1e-4f, "-X_s (-2048) -> +1.0g Up");
    TEST_ASSERT(fabsf(hf.acc_fwd_g - 0.5f) < 1e-4f, "-Y_s (-1024) -> +0.5g Forward");
    TEST_ASSERT(fabsf(hf.acc_right_g - 0.25f) < 1e-4f, "-Z_s (-512) -> +0.25g Right");
    TEST_ASSERT(fabsf(hf.gyro_yaw_dps - 1000.0f) < 0.1f, "-gx_s -> +1000 dps Yaw");
    TEST_ASSERT(fabsf(hf.gyro_roll_dps + 500.0f) < 0.1f, "-gy_s -> -500 dps Roll");
    TEST_ASSERT(fabsf(hf.gyro_pitch_dps - 250.0f) < 0.1f, "-gz_s -> +250 dps Pitch");

    printf("[PASS] test_mreg1_wom_and_axis_transform\n");
}

/* ==========================================================================
 * Test 3: Synthetic Nod, Shake, Head-Turn Rejection & 400 Hz Double-Tap
 * ========================================================================== */
static void test_spatial_gestures_and_rejections(void)
{
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, -1, -1);
    reset_cb_log();
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "Init must succeed");
    TEST_ASSERT(s40_sleep_set_config(60u, 1800u, 62u,
                                     S40_GESTURE_MASK_NOD | S40_GESTURE_MASK_SHAKE) == 0,
                "Configure 100 Hz Nod+Shake mode");

    uint32_t t_ms = 1000u;

    /* 3A. Synthetic Head Nod: 400 ms bipolar pitch wave (+145 <-> -145 dps), yaw < 15 dps */
    for (uint32_t step = 0u; step < 50u; step++) {
        float t_sec = (float)step * 0.010f;
        float pitch = (t_sec <= 0.40f) ? (145.0f * sinf((float)(2.0 * M_PI * t_sec / 0.40))) : 0.0f;
        float yaw   = (t_sec <= 0.40f) ? (12.0f  * sinf((float)(2.0 * M_PI * t_sec / 0.40))) : 0.0f;
        s40_imu_sim_push_head_sample(1.0f, 0.0f, 0.0f, pitch, 0.0f, yaw, true);
        t_ms += 10u;
    }
    s40_imu_poll_fifo_tick(t_ms);
    TEST_ASSERT(g_cb_count == 1u && g_cb_log[0] == S40_GESTURE_NOD,
                "Bipolar pitch pulse must classify as S40_GESTURE_NOD");

    /* Advance past 600 ms refractory window with worn stillness */
    for (uint32_t step = 0u; step < 80u; step++) {
        s40_imu_sim_push_head_sample(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true);
        t_ms += 10u;
    }
    s40_imu_poll_fifo_tick(t_ms);

    /* 3B. Diagonal Cross-Axis Rejection: pitch=145 dps WITH yaw=95 dps (>55%) -> REJECT */
    reset_cb_log();
    for (uint32_t step = 0u; step < 50u; step++) {
        float t_sec = (float)step * 0.010f;
        float pitch = (t_sec <= 0.40f) ? (145.0f * sinf((float)(2.0 * M_PI * t_sec / 0.40))) : 0.0f;
        float yaw   = (t_sec <= 0.40f) ? (95.0f  * sinf((float)(2.0 * M_PI * t_sec / 0.40))) : 0.0f;
        s40_imu_sim_push_head_sample(1.0f, 0.0f, 0.0f, pitch, 0.0f, yaw, true);
        t_ms += 10u;
    }
    s40_imu_poll_fifo_tick(t_ms);
    TEST_ASSERT(g_cb_count == 0u, "Diagonal motion with yaw >= 55% of pitch must be rejected");

    /* 3C. One-Way Head Turn Rejection: user looks left (+165 dps unipolar bell, 0 reversals) */
    for (uint32_t step = 0u; step < 60u; step++) {
        float t_sec = (float)step * 0.010f;
        float yaw   = (t_sec <= 0.28f) ? (165.0f * sinf((float)(M_PI * t_sec / 0.28))) : 0.0f;
        s40_imu_sim_push_head_sample(1.0f, 0.0f, 0.0f, 5.0f, 0.0f, yaw, true);
        t_ms += 10u;
    }
    s40_imu_poll_fifo_tick(t_ms);
    TEST_ASSERT(g_cb_count == 0u, "Single one-way head turn must NOT trigger S40_GESTURE_SHAKE");

    /* 3D. Synthetic Head Shake: 600 ms 1.5-cycle yaw wave (+155 -> -155 -> +155 dps = 2 reversals) */
    for (uint32_t step = 0u; step < 70u; step++) {
        float t_sec = (float)step * 0.010f;
        float yaw   = (t_sec <= 0.60f) ? (155.0f * sinf((float)(2.0 * M_PI * t_sec / 0.40))) : 0.0f;
        float pitch = (t_sec <= 0.60f) ? (18.0f  * sinf((float)(2.0 * M_PI * t_sec / 0.40))) : 0.0f;
        s40_imu_sim_push_head_sample(1.0f, 0.0f, 0.0f, pitch, 0.0f, yaw, true);
        t_ms += 10u;
    }
    s40_imu_poll_fifo_tick(t_ms);
    TEST_ASSERT(g_cb_count == 1u && g_cb_log[0] == S40_GESTURE_SHAKE,
                "1.5-cycle alternating yaw wave must classify as S40_GESTURE_SHAKE");

    /* 3E. Earcup Shell Double-Tap at 400 Hz (2.5 ms/sample):
     *     First reject a wide 50 ms shock, then accept two 12.5 ms >1.8g spikes 180 ms apart,
     *     and verify 600 ms refractory blocks an immediate 3rd tap! */
    reset_cb_log();
    TEST_ASSERT(s40_sleep_set_config(60u, 1800u, 62u, S40_GESTURE_MASK_ALL) == 0,
                "Enable 400 Hz Double-Tap mode");
    TEST_ASSERT(s40_imu_sim_peek_bank0_reg(S40_ICM_REG_ACCEL_CONFIG0) == 0x07u,
                "400 Hz ODR (0x07) must be active when Double-Tap enabled");

    /* Settle HPF baseline + inject 50 ms wide shove (>= 35 ms -> must be rejected) */
    for (uint32_t i = 0u; i < 60u; i++) {
        float z = (i >= 10u && i < 32u) ? 2.4f : 0.0f; /* 22 * 2.5 ms = 55 ms wide */
        s40_imu_sim_push_head_sample(1.0f, 0.0f, z, 0.0f, 0.0f, 0.0f, true);
    }
    t_ms += 150u;
    s40_imu_poll_fifo_tick(t_ms);
    for (uint32_t i = 0u; i < 60u; i++) {
        float z = (i >= 10u && i < 32u) ? 2.4f : 0.0f;
        s40_imu_sim_push_head_sample(1.0f, 0.0f, z, 0.0f, 0.0f, 0.0f, true);
    }
    t_ms += 150u;
    s40_imu_poll_fifo_tick(t_ms);
    TEST_ASSERT(g_cb_count == 0u, "Wide 55 ms shock pair (>= 35 ms) must be rejected");

    /* Now inject crisp Tap #1 (4 samples = 10 ms @ +2.3g), 180 ms gap, crisp Tap #2,
     * plus immediate Tap #3 150 ms later (must be blocked by 600 ms refractory!) */
    for (uint32_t chunk = 0u; chunk < 8u; chunk++) {
        for (uint32_t s = 0u; s < 40u; s++) { /* 40 * 2.5 ms = 100 ms per chunk */
            uint32_t idx = chunk * 40u + s;
            float z = 0.0f;
            if ((idx >= 20u && idx < 24u) ||   /* Tap #1 @ t=+50 ms (width 10 ms) */
                (idx >= 92u && idx < 96u) ||   /* Tap #2 @ t=+230 ms (gap = 180 ms) */
                (idx >= 152u && idx < 156u)) { /* Tap #3 @ t=+380 ms (inside 600 ms refractory) */
                z = 2.35f;
            }
            s40_imu_sim_push_head_sample(1.0f, 0.0f, z, 3.0f, 0.0f, 2.0f, true);
        }
        t_ms += 100u;
        s40_imu_poll_fifo_tick(t_ms);
    }
    TEST_ASSERT(g_cb_count == 1u && g_cb_log[0] == S40_GESTURE_DOUBLE_TAP,
                "Crisp -Z shell tap pair must fire S40_GESTURE_DOUBLE_TAP exactly once");

    printf("[PASS] test_spatial_gestures_and_rejections\n");
}

/* ==========================================================================
 * Test 4: 4-Tier Lay-Flat Progression, P11_NVRAM Sub-Mode 3B/3A & Hard-Off
 * ========================================================================== */
static void test_smart_sleep_p11_wom_and_hard_poweroff(void)
{
    /* 4A. Sub-mode 3B (Stock S40 INT1 NC): Full 4-tier lay-flat progression + P11 2Hz poll wake */
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, -1, -1);
    reset_cb_log();
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "Init Sub-mode 3B");
    TEST_ASSERT(s40_sleep_set_config(4u, 6u, 62u, S40_GESTURE_MASK_ALL) == 0,
                "Configure 4s idle->standby, 6s layflat->deep");

    uint32_t now_ms = 0u;
    /* Streaming audio holds Tier 0 indefinitely even if lying flat */
    s40_sleep_notify_audio_or_bt_activity(now_ms, true, false);
    for (uint32_t sec = 1u; sec <= 10u; sec++) {
        now_ms = sec * 1000u;
        s40_imu_sim_push_head_sample(0.05f, 0.0f, 0.99f, 0.0f, 0.0f, 0.0f, true);
        s40_imu_poll_fifo_tick(now_ms);
    }
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_ACTIVE,
                "Active audio stream must keep S40_PWR_ACTIVE");

    /* Pause audio and place headphones flat on desk (|acc_right|=0.99g > 0.75g, |acc_up|=0.04g < 0.35g) */
    s40_sleep_notify_audio_or_bt_activity(now_ms, false, false);

    /* +1.5s (> 4s/4 = 1.0s): transitions S40_PWR_ACTIVE (0) -> S40_PWR_LIGHT_IDLE (1) */
    now_ms += 1500u;
    s40_imu_sim_push_head_sample(0.04f, 0.0f, 0.99f, 0.0f, 0.0f, 0.0f, true);
    s40_imu_poll_fifo_tick(now_ms);
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_LIGHT_IDLE,
                "Must enter Tier 1 (S40_PWR_LIGHT_IDLE) after idle grace");
    TEST_ASSERT(s40_imu_sim_peek_bank0_reg(S40_ICM_REG_PWR_MGMT0) == 0x02u,
                "Tier 1 must turn Gyro OFF and run 12.5 Hz LP Accel");

    /* Feed lay-flat samples past 4s window -> S40_PWR_LAYFLAT_STANDBY (2) */
    for (uint32_t step = 0u; step < 5u; step++) {
        now_ms += 1000u;
        s40_imu_sim_push_head_sample(0.04f, 0.0f, 0.99f, 0.0f, 0.0f, 0.0f, false);
        s40_imu_poll_fifo_tick(now_ms);
    }
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_LAYFLAT_STANDBY,
                "4s lay-flat stillness must enter Tier 2 (S40_PWR_LAYFLAT_STANDBY)");
    TEST_ASSERT(s40_imu_sim_peek_bank0_reg(S40_ICM_REG_WOM_CONFIG) == 0x0Bu,
                "Tier 2 must arm hardware WOM");

    /* Advance 6s in Tier 2 -> S40_PWR_P11_DEEP_SLEEP (3) Sub-mode 3B */
    now_ms += 6500u;
    s40_imu_poll_fifo_tick(now_ms);
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_P11_DEEP_SLEEP,
                "6s unmoved in Tier 2 must enter Tier 3 (S40_PWR_P11_DEEP_SLEEP)");
    TEST_ASSERT(s40_sleep_get_deep_submode() == S40_DEEP_SUBMODE_3B_P11_I2C,
                "INT NC must select Sub-mode 3B (P11_NVRAM 2 Hz I2C poller)");
    TEST_ASSERT(lpctmu_is_sf_keep() == 1u,
                "lpctmu_is_sf_keep() must return 1 during Smart Deep Sleep");
    TEST_ASSERT(s40_imu_sim_is_pc01_high(), "PC01 must remain HIGH (2.8 V) in Smart Deep Sleep");
    TEST_ASSERT((s40_imu_sim_get_soff_protected_mask(2u) & (1u << 1)) != 0u,
                "PORT_PROTECT(IO_PORTC_01) must be registered");
    TEST_ASSERT((s40_imu_sim_get_soff_protected_mask(1u) & ((1u << 2) | (1u << 3))) ==
                ((1u << 2) | (1u << 3)),
                "PORT_PROTECT(IO_PORTB_02) & PORT_PROTECT(IO_PORTB_03) must be registered");
    TEST_ASSERT((s40_imu_sim_get_p11_pb_sel() & S40_P11_PB_I2C_MASK) == S40_P11_PB_I2C_MASK,
                "P11_PORT->PB_SEL must own PB02/PB03 in Sub-mode 3B");
    TEST_ASSERT(s40_imu_sim_get_p11_lptmr1_prd() == 25000u,
                "P11_LPTMR1 must be programmed for 2 Hz (500 ms = 25,000 LRC/4 ticks)");

    size_t q32s_code_len = 0u;
    const volatile uint8_t *q32s_code = s40_imu_sim_get_p11_nvram_code(&q32s_code_len);
    TEST_ASSERT(q32s_code_len == 572u,
                "Staged P11_NVRAM @ 0x1680 must contain 572-byte compiled ELF32-q32s ISR");
    TEST_ASSERT(q32s_code[0] == 0xE1u && q32s_code[1] == 0x01u &&
                q32s_code[2] == 0x78u && q32s_code[3] == 0xF3u,
                "q32s ISR @ 0x1680 must begin with [--sp]={psr,reti}; [--sp]={r8-r0}");
    TEST_ASSERT(q32s_code[566] == 0xA1u && q32s_code[567] == 0x01u &&
                q32s_code[568] == 0x22u && q32s_code[569] == 0x00u,
                "q32s ISR @ 0x18B6 must conclude with {psr,reti}=[sp++]; rti");

    const volatile s40_p11_wom_mailbox_t *mb = s40_p11_wom_get_mailbox();
    TEST_ASSERT(mb->magic == S40_P11_WOM_MAGIC && mb->armed == 1u,
                "P11_NVRAM mailbox @ 0x00F2165C must be staged and armed");

    /* Run two 500 ms P11 LPTMR1 ticks with subtle <30 mg desk vibration -> stays asleep! */
    s40_imu_sim_trigger_physical_motion(15.0f, 10.0f, 20.0f); /* < 62.5 mg threshold */
    now_ms += 500u;
    TEST_ASSERT(s40_p11_wom_sim_step_lptmr1(now_ms) == 0, "Sub-threshold vibration must not wake");
    now_ms += 500u;
    TEST_ASSERT(s40_p11_wom_sim_step_lptmr1(now_ms) == 0, "Idle poll #2 must stay asleep");
    TEST_ASSERT(mb->poll_count == 2u, "P11_NVRAM poll_count must track 2 Hz bit-bang reads");
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_P11_DEEP_SLEEP, "Must remain in Tier 3");

    /* User picks up headphones (+220 mg Z delta) -> next 500 ms P11 poll wakes MSYS! */
    reset_cb_log();
    s40_imu_sim_trigger_physical_motion(30.0f, 40.0f, 220.0f);
    now_ms += 500u;
    TEST_ASSERT(s40_p11_wom_sim_step_lptmr1(now_ms) == 1,
                "P11 I2C read of INT_STATUS2 (0x3B) must detect WOM and trigger P2M wake");
    TEST_ASSERT((s40_imu_sim_get_p2m_int_set() & (1u << 3)) != 0u,
                "P11 must raise P2M_INT_SET wakeup bit");
    TEST_ASSERT((s40_imu_sim_get_p11_pb_sel() & S40_P11_PB_I2C_MASK) == 0u,
                "PB02/PB03 bus ownership must be returned to MSYS on wake");
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_ACTIVE,
                "Pickup must restore S40_PWR_ACTIVE");
    TEST_ASSERT(g_cb_count == 1u && g_cb_log[0] == S40_GESTURE_PICKUP,
                "Pickup wakeup must invoke callback with S40_GESTURE_PICKUP");

    /* 4B. Sub-mode 3A (INT1 wired on PC05 = GPIO 37) + P33 hardware edge wake */
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, 37, -1);
    reset_cb_log();
    TEST_ASSERT(s40_imu_p11_init(on_test_gesture) == 0, "Init Sub-mode 3A");
    TEST_ASSERT(s40_sleep_set_config(2u, 2u, 62u, S40_GESTURE_MASK_ALL) == 0, "Fast timers");
    now_ms = 10000u;
    s40_sleep_notify_audio_or_bt_activity(now_ms, false, false);
    for (uint32_t i = 0u; i < 6u; i++) {
        now_ms += 1000u;
        s40_imu_sim_push_head_sample(0.02f, 0.0f, 0.99f, 0.0f, 0.0f, 0.0f, false);
        s40_imu_poll_fifo_tick(now_ms);
    }
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_P11_DEEP_SLEEP, "Must reach Tier 3");
    TEST_ASSERT(s40_sleep_get_deep_submode() == S40_DEEP_SUBMODE_3A_P33_INT,
                "Wired INT1 must select Sub-mode 3A (P33 edge wakeup)");
    TEST_ASSERT(s40_imu_sim_is_p33_edge_armed(37), "P33 rising-edge wakeup must be armed on PC05");
    now_ms += 50u;
    TEST_ASSERT(s40_imu_sim_fire_p33_int_edge(now_ms) == 1, "P33 edge must wake MSYS");
    TEST_ASSERT(s40_sleep_get_tier() == S40_PWR_ACTIVE, "Sub-mode 3A wake must enter Tier 0");
    TEST_ASSERT(g_cb_count == 1u && g_cb_log[0] == S40_GESTURE_PICKUP,
                "Sub-mode 3A wake must emit S40_GESTURE_PICKUP");

    /* 4C. Manual Button Hard Power-Off: PC01=LOW (0.0 uA) & lpctmu_is_sf_keep()=0 */
    TEST_ASSERT(s40_imu_enter_hard_poweroff() == 0, "Hard power-off must succeed");
    TEST_ASSERT(lpctmu_is_sf_keep() == 0u,
                "lpctmu_is_sf_keep() must return 0 on manual button hard power-off");
    TEST_ASSERT(!s40_imu_sim_is_pc01_high(),
                "s40_imu_enter_hard_poweroff() must drive PC01 LOW (0.0 uA)");
    TEST_ASSERT((s40_imu_sim_get_soff_protected_mask(2u) & (1u << 1)) == 0u,
                "Hard power-off must NOT protect PC01");
    TEST_ASSERT(!s40_imu_is_online(), "IMU must report offline when PC01 is gated LOW");

    printf("[PASS] test_smart_sleep_p11_wom_and_hard_poweroff\n");
}

int main(void)
{
    test_boot_probe_and_whoami();
    test_mreg1_wom_and_axis_transform();
    test_spatial_gestures_and_rejections();
    test_smart_sleep_p11_wom_and_hard_poweroff();
    printf("[ALL TESTS PASSED] test_imu_gestures_sleep (100%% OK)\n");
    return EXIT_SUCCESS;
}
