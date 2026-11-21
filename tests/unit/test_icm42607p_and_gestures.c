/*
 * Unit Test Suite: S40 BSP (ADKEY, LED Probe Safety, Rescue), ICM-42607-P & 3D Gestures
 */

#include "s40/bsp/board.h"
#include "s40/drivers/icm42607p.h"
#include "s40/dsp/head_gestures.h"
#include "s40/sim/sim_harness.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_PI_D 3.14159265358979323846

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static void test_bsp_adkey_rescue_and_led_probe_safety(void)
{
    s40_sim_reset_all();
    CHECK_TRUE(s40_bsp_init() == S40_OK, "s40_bsp_init OK");
    CHECK_TRUE(s40_sim_gpio_get_pc07_touch_count() == 0u, "PC07 untouched during bsp_init");
    CHECK_TRUE(s40_sim_gpio_get_mode(S40_PIN_POWER_HOLD) == S40_GPIO_OUT_HIGH, "PC03 latched HIGH");
    CHECK_TRUE(s40_sim_gpio_get_mode(S40_PIN_ADC0_ANCL_FF_P) == S40_GPIO_HIGHZ, "PA05 High-Z");
    CHECK_TRUE(s40_sim_get_charger_max_ma() == 20u, "charger <= 20 mA");

    /* 1. Safe LED probe: PC02 first, all 11 safe candidates return to HIGHZ */
    char report[96];
    for (size_t i = 0u; i < S40_LED_PROBE_CANDIDATE_COUNT; i++) {
        int pin = s40_led_probe_step(-1, report, sizeof(report));
        if (i == 0u) {
            CHECK_TRUE(pin == (int)S40_PIN_LED_CANDIDATE, "PC02 probed first");
            CHECK_TRUE(strstr(report, "PC02") != NULL, "report names PC02");
        }
        CHECK_TRUE(pin >= 0 && s40_led_probe_is_pin_safe(pin), "stepped pin is safe");
        CHECK_TRUE(s40_sim_gpio_get_mode((uint8_t)pin) == S40_GPIO_HIGHZ, "restored to HIGHZ");
    }

    /* 2. Forbidden pins MUST be rejected without ever touching hardware! */
    static const uint8_t k_forbidden[] = {
        S40_PIN_RF_CURRENT_BOND, /* PC07 */
        S40_PIN_POWER_HOLD,      /* PC03 */
        S40_PIN_IMU_VDD_EN,      /* PC01 */
        S40_PIN_EXT_WAKEUP,      /* PC04 */
        S40_PIN_ADKEY,           /* PB01 */
        S40_PIN_I2C0_SDA,        /* PB02 */
        S40_PIN_I2C0_SCL,        /* PB03 */
        S40_PIN_ADC0_ANCL_FF_P,  /* PA05 */
        S40_PIN_ADC0_ANCL_FF_N,  /* PA06 */
        S40_PIN_ADC1_ANCR_FF_P,  /* PA03 */
        S40_PIN_ADC2_TALK_P,     /* PD07 */
        S40_PIN_ADC2_TALK_BIAS,  /* PD02 */
        S40_PIN_ADC3_ANCL_FB_P,  /* PA01 */
        S40_PIN_ADC4_ANCR_FB_P,  /* PD03 */
        S40_PIN_ANC_MIC_LDO_PWR  /* PD09 */
    };
    for (size_t i = 0u; i < sizeof(k_forbidden); i++) {
        CHECK_TRUE(!s40_led_probe_is_pin_safe((int)k_forbidden[i]), "forbidden pin flagged unsafe");
        CHECK_TRUE(s40_led_probe_step((int)k_forbidden[i], report, sizeof(report)) == S40_ERR_ARG,
                   "s40_led_probe_step rejects forbidden pin");
    }
    CHECK_TRUE(s40_sim_gpio_get_pc07_touch_count() == 0u, "PC07 never touched by led_probe");

    /* 3. ADKEY decoder, 3s Power long-press & [ANC]+VBUS pre-OS DFU escape */
    CHECK_TRUE(s40_adkey_decode_raw(215u) == S40_KEY_VOL_UP, "measured Vol+");
    CHECK_TRUE(s40_adkey_decode_raw(252u) == S40_CHORD_ANC_PLUS_VOLDOWN, "measured rollback chord");
    CHECK_TRUE(s40_adkey_decode_raw(362u) == S40_KEY_VOL_DOWN, "measured Vol-");
    CHECK_TRUE(s40_adkey_decode_raw(455u) == S40_KEY_ANC, "measured ANC");
    CHECK_TRUE(s40_adkey_decode_raw(170u) == S40_KEY_NONE, "other parallel key pair is ignored");
    CHECK_TRUE(s40_adkey_decode_raw(235u) == S40_KEY_NONE, "guard between Vol+ and rollback");
    CHECK_TRUE(s40_adkey_decode_raw(408u) == S40_KEY_NONE, "guard between Vol- and ANC");
    s40_adkey_event_t evt;
    s40_sim_adc_set_adkey_raw(2u); /* Measured Power button */
    s40_adkey_scan(100u, &evt);
    CHECK_TRUE(evt.pressed_edges == S40_KEY_POWER_PLAY && !evt.power_long_3s, "Power down edge");
    s40_adkey_scan(3150u, &evt);
    CHECK_TRUE(evt.power_long_3s, "3s Power long-press fires once");
    s40_sim_adc_set_adkey_raw(1023u);
    s40_adkey_scan(3200u, &evt);
    CHECK_TRUE(evt.short_clicks == 0u, "no spurious short-click after 3s long-press");

    s40_sim_set_vbus(true);
    s40_sim_adc_set_adkey_raw(215u);
    CHECK_TRUE(s40_bsp_early_rescue_check() == S40_KEY_VOL_UP &&
               !s40_sim_did_enter_maskrom_dfu(), "Vol+ cannot trigger USB DFU");
    s40_sim_adc_set_adkey_raw(252u);
    CHECK_TRUE(s40_bsp_early_rescue_check() == S40_CHORD_ANC_PLUS_VOLDOWN &&
               !s40_sim_did_enter_maskrom_dfu(), "rollback chord takes precedence over USB DFU");
    s40_sim_adc_set_adkey_raw(455u);
    CHECK_TRUE(s40_bsp_early_rescue_check() == S40_KEY_ANC, "early check returns ANC");
    CHECK_TRUE(s40_sim_is_wdt_hw_reset_armed(), "P11_WDT 8s HW reset armed");
    CHECK_TRUE(s40_sim_did_enter_maskrom_dfu(), "[ANC]+VBUS jumped to MaskROM DFU");
}

static void test_icm42607p_probe_mreg1_wom_and_fifo(void)
{
    /* 1. Stock S40: ICM-42607-P (0x60), INT1/INT2 unconnected (NC) */
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(0x60u, -1, -1);
    CHECK_TRUE(s40_icm_init() == S40_OK, "ICM-42607-P (0x60) init OK");
    CHECK_TRUE(s40_sim_icm_is_vdd_powered(), "PC01 IMU VDD powered");
    CHECK_TRUE(s40_icm_is_online() && s40_icm_get_whoami() == 0x60u, "WHO_AM_I 0x60");
    CHECK_TRUE(s40_icm_get_detected_int_pin() == -1 && s40_icm_get_detected_int_line() == 0, "NC INT=-1");

    /* 2. ICM-42670-P (0x67) with INT1 wired to PC05 (GPIO 37) */
    const int pc05 = (int)S40_IO_PORTC(5);
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(0x67u, pc05, -1);
    CHECK_TRUE(s40_icm_init() == S40_OK, "ICM-42670-P (0x67) init OK");
    CHECK_TRUE(s40_icm_get_detected_int_pin() == pc05 && s40_icm_get_detected_int_line() == 1,
               "0b101010 auto-probe discovered INT1 on PC05");

    /* 3. INT2 wired to PD05 (GPIO 53); allocated PA05 mic pin ignored */
    const int pd05 = (int)S40_IO_PORTD(5);
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(0x60u, -1, pd05);
    CHECK_TRUE(s40_icm_init() == S40_OK && s40_icm_get_detected_int_pin() == pd05 &&
               s40_icm_get_detected_int_line() == 2, "discovered INT2 on PD05");

    s40_sim_reset_all();
    s40_sim_icm_configure_chip(0x60u, (int)S40_PIN_ADC0_ANCL_FF_P, -1);
    CHECK_TRUE(s40_icm_init() == S40_OK && s40_icm_get_detected_int_pin() == -1,
               "allocated PA05 mic pin excluded from INT probe");
    CHECK_TRUE(s40_sim_gpio_get_pc07_touch_count() == 0u, "PC07 never touched by INT probe");

    /* 4. MREG1 indirect access from sleep + 12.5 Hz differential WOM + power-down */
    CHECK_TRUE(s40_icm_sleep_reg() == S40_OK, "sleep_reg");
    CHECK_TRUE(s40_icm_write_mreg1(0x4Bu, 0x2Au) == S40_OK, "MREG1 write wakes MCLK");
    uint8_t mr = 0u;
    CHECK_TRUE(s40_icm_read_mreg1(0x4Bu, &mr) == S40_OK && mr == 0x2Au, "MREG1 readback 0x2A");

    CHECK_TRUE(s40_icm_enable_wom_lp(62u) == S40_OK, "WOM 62 mg -> 16 LSB");
    CHECK_TRUE(s40_sim_icm_peek_mreg1(S40_ICM_MREG1_ACCEL_WOM_X_THR) == 16u &&
               s40_sim_icm_peek_mreg1(S40_ICM_MREG1_ACCEL_WOM_Y_THR) == 16u &&
               s40_sim_icm_peek_mreg1(S40_ICM_MREG1_ACCEL_WOM_Z_THR) == 16u, "WOM X/Y/Z == 16");
    CHECK_TRUE(s40_sim_icm_peek_reg(S40_ICM_REG_WOM_CONFIG) == 0x0Bu, "differential OR WOM");
    CHECK_TRUE(s40_sim_icm_peek_reg(S40_ICM_REG_PWR_MGMT0) == 0x02u, "12.5 Hz LP Accel");

    CHECK_TRUE(s40_icm_power_down() == S40_OK && !s40_sim_icm_is_vdd_powered(),
               "power_down cuts PC01 VDD rail");
}

static s40_gesture_t pump_fifo_to_gestures(uint32_t now_ms)
{
    s40_icm_sample_t buf[64];
    size_t n = 0u;
    CHECK_TRUE(s40_icm_read_fifo(buf, 64u, now_ms, &n) == S40_OK, "read_fifo");
    s40_gesture_t hit = S40_GESTURE_NONE;
    for (size_t i = 0u; i < n; i++) {
        s40_gesture_t g = s40_gestures_feed_sample(
            buf[i].acc_up_g, buf[i].acc_fwd_g, buf[i].acc_right_g,
            buf[i].gyro_pitch_dps, buf[i].gyro_roll_dps, buf[i].gyro_yaw_dps,
            buf[i].timestamp_ms, buf[i].has_gyro);
        if (g != S40_GESTURE_NONE) hit = g;
    }
    return hit;
}

static void test_3d_nod_shake_and_400hz_double_tap(void)
{
    s40_sim_reset_all();
    s40_gestures_reset();
    CHECK_TRUE(s40_icm_init() == S40_OK, "init IMU");
    CHECK_TRUE(s40_icm_set_fifo_rate(false) == S40_OK, "100 Hz mode");

    uint32_t t_ms = 1000u;
    /* 1. Head Nod (+145 <-> -145 dps pitch, < 15 dps yaw) */
    for (uint32_t s = 0u; s < 50u; s++) {
        float ts = (float)s * 0.010f;
        float p  = (ts <= 0.40f) ? (145.0f * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        float y  = (ts <= 0.40f) ? (12.0f  * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, p, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == S40_GESTURE_NOD, "classify NOD");

    /* Clear 600 ms refractory + verify diagonal & one-way turn rejection */
    for (uint32_t s = 0u; s < 80u; s++) {
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true);
        t_ms += 10u;
    }
    (void)pump_fifo_to_gestures(t_ms);

    for (uint32_t s = 0u; s < 50u; s++) {
        float ts = (float)s * 0.010f;
        float p  = (ts <= 0.40f) ? (145.0f * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        float y  = (ts <= 0.40f) ? (95.0f  * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, p, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == S40_GESTURE_NONE, "reject diagonal motion");

    for (uint32_t s = 0u; s < 55u; s++) {
        float ts = (float)s * 0.010f;
        float y  = (ts <= 0.28f) ? (165.0f * (float)sin(TEST_PI_D * ts / 0.28)) : 0.0f;
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 4.0f, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == S40_GESTURE_NONE, "reject one-way head turn");

    /* 2. Head Shake (1.5-cycle alternating yaw +-155 dps) */
    for (uint32_t s = 0u; s < 70u; s++) {
        float ts = (float)s * 0.010f;
        float y  = (ts <= 0.60f) ? (155.0f * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 15.0f, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == S40_GESTURE_SHAKE, "classify SHAKE");

    /* 3. 400 Hz Shell Double-Tap (10 ms spikes 180 ms apart + refractory guard) */
    s40_gestures_reset();
    CHECK_TRUE(s40_icm_set_fifo_rate(true) == S40_OK, "400 Hz mode");
    uint32_t tap_hits = 0u;
    for (uint32_t chunk = 0u; chunk < 8u; chunk++) {
        for (uint32_t s = 0u; s < 40u; s++) {
            uint32_t idx = chunk * 40u + s;
            float z = ((idx >= 20u && idx < 24u) || (idx >= 92u && idx < 96u) ||
                       (idx >= 152u && idx < 156u)) ? 2.35f : 0.0f;
            s40_sim_icm_push_earcup_sample(1.0f, 0.0f, z, 3.0f, 0.0f, 2.0f, true);
        }
        t_ms += 100u;
        if (pump_fifo_to_gestures(t_ms) == S40_GESTURE_DOUBLE_TAP) tap_hits++;
    }
    CHECK_TRUE(tap_hits == 1u, "400 Hz DOUBLE_TAP fires once and blocks 3rd tap in refractory");
}

int main(void)
{
    test_bsp_adkey_rescue_and_led_probe_safety();
    test_icm42607p_probe_mreg1_wom_and_fifo();
    test_3d_nod_shake_and_400hz_double_tap();

    if (g_failures != 0) {
        fprintf(stderr, "[FAILED] test_icm42607p_and_gestures: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("[PASS] test_icm42607p_and_gestures\n");
    return 0;
}
