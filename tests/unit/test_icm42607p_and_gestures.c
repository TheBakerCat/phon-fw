/*
 * Unit Test Suite: S40 BSP (ADKEY, LED Probe Safety, Rescue), ICM-42607-P & 3D Gestures
 */

#include "phon/board/descriptor.h"
#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/dsp/head_gestures.h"
#include "phon/sim/sim_harness.h"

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

static void format_pin_name(uint8_t pin, char out[8])
{
    static const char k_ports[] = "ABCD";
    uint8_t port = (uint8_t)(pin / PHON_IO_GROUP_STRIDE);
    uint8_t bit  = (uint8_t)(pin % PHON_IO_GROUP_STRIDE);
    snprintf(out, 8u, "P%c%02u", (port < 4u) ? k_ports[port] : '?', (unsigned)bit);
}

static const phon_adkey_window_t *find_adkey_win(const phon_board_descriptor_t *bd, uint32_t mask)
{
    for (size_t i = 0u; i < bd->adkey_window_count; i++) {
        if (bd->adkey_windows[i].key_mask == mask) {
            return &bd->adkey_windows[i];
        }
    }
    return NULL;
}

static uint16_t adkey_mid(const phon_board_descriptor_t *bd, uint32_t mask)
{
    const phon_adkey_window_t *w = find_adkey_win(bd, mask);
    CHECK_TRUE(w != NULL, "ADKEY window present on board");
    return (w != NULL) ? (uint16_t)((w->adc_min + w->adc_max) / 2u) : 0u;
}

static int pick_nth_free_int_pin(size_t nth)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    size_t cnt = 0u;
    const uint8_t *cands = phon_led_probe_candidates(&cnt);
    size_t seen = 0u;
    for (size_t i = 0u; i < cnt; i++) {
        uint8_t p = cands[i];
        if (p != bd->pin_led_red && p != bd->pin_led_white && p != bd->pin_touch_right) {
            if (seen == nth) {
                return (int)p;
            }
            seen++;
        }
    }
    return -1;
}

static void test_bsp_adkey_rescue_and_led_probe_safety(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_sim_reset_all();
    CHECK_TRUE(phon_bsp_init() == PHON_OK, "phon_bsp_init OK");
    CHECK_TRUE(phon_sim_gpio_get_pc07_touch_count() == 0u, "PC07 untouched during bsp_init");
    if (bd->pin_power_hold != PHON_PIN_NONE) {
        CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_power_hold) == PHON_GPIO_OUT_HIGH, "power hold latched HIGH");
    }
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_led_red) == PHON_GPIO_HIGHZ, "Red LED strictly High-Z OFF");
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_led_white) == PHON_GPIO_HIGHZ, "White LED strictly High-Z OFF");
    CHECK_TRUE(phon_sim_gpio_get_mode(bd->pin_adc0_ff_p) == PHON_GPIO_HIGHZ, "ADC0 FF+ High-Z");
    CHECK_TRUE(phon_sim_get_charger_max_ma() <= bd->charger_safety_max_ma, "charger within safety ceiling");

    /* 1. Safe LED probe: primary red LED first, all safe candidates return to HIGHZ */
    char report[96];
    char red_name[8];
    format_pin_name(bd->pin_led_red, red_name);
    size_t cand_cnt = 0u;
    (void)phon_led_probe_candidates(&cand_cnt);
    CHECK_TRUE(cand_cnt > 0u, "Board has at least 1 safe LED probe candidate");
    for (size_t i = 0u; i < cand_cnt; i++) {
        int pin = phon_led_probe_step(-1, report, sizeof(report));
        if (i == 0u) {
            CHECK_TRUE(pin == (int)bd->pin_led_red, "primary LED probed first");
            CHECK_TRUE(strstr(report, red_name) != NULL, "report names primary LED pin");
        }
        CHECK_TRUE(pin >= 0 && phon_led_probe_is_pin_safe(pin), "stepped pin is safe");
        CHECK_TRUE(phon_sim_gpio_get_mode((uint8_t)pin) == PHON_GPIO_HIGHZ, "restored to HIGHZ");
    }

    /* 2. Forbidden pins MUST be rejected without ever touching hardware! */
    const uint8_t forbidden[] = {
        bd->pin_rf_bond_untouchable,
        bd->pin_power_hold,
        bd->pin_imu_vdd_en,
        bd->pin_ext_wakeup,
        bd->pin_adkey,
        bd->pin_i2c0_sda,
        bd->pin_i2c0_scl,
        bd->pin_adc0_ff_p,
        bd->pin_adc0_ff_n,
#ifdef PHON_PIN_ADC1_ANCR_FF_P
        PHON_PIN_ADC1_ANCR_FF_P,
        PHON_PIN_ADC2_TALK_P,
        PHON_PIN_ADC2_TALK_BIAS,
        PHON_PIN_ADC3_ANCL_FB_P,
        PHON_PIN_ADC4_ANCR_FB_P,
        PHON_PIN_ANC_MIC_LDO_PWR,
#endif
    };
    for (size_t i = 0u; i < sizeof(forbidden); i++) {
        if (forbidden[i] == PHON_PIN_NONE) { continue; }
        CHECK_TRUE(!phon_led_probe_is_pin_safe((int)forbidden[i]), "forbidden pin flagged unsafe");
        CHECK_TRUE(phon_led_probe_step((int)forbidden[i], report, sizeof(report)) == PHON_ERR_ARG,
                   "phon_led_probe_step rejects forbidden pin");
    }
    CHECK_TRUE(phon_sim_gpio_get_pc07_touch_count() == 0u, "PC07 never touched by led_probe");

    /* 3. ADKEY decoder, 3s Power long-press & [ANC]+VBUS pre-OS DFU escape */
    const uint16_t raw_pwr   = adkey_mid(bd, PHON_KEY_POWER_PLAY);
    const uint16_t raw_volup = adkey_mid(bd, PHON_KEY_VOL_UP);
    const uint16_t raw_chord = adkey_mid(bd, PHON_CHORD_ANC_PLUS_VOLDOWN);
    const uint16_t raw_voldn = adkey_mid(bd, PHON_KEY_VOL_DOWN);
    const uint16_t raw_anc   = adkey_mid(bd, PHON_KEY_ANC);
    const phon_adkey_window_t *w_pwr   = find_adkey_win(bd, PHON_KEY_POWER_PLAY);
    const phon_adkey_window_t *w_volup = find_adkey_win(bd, PHON_KEY_VOL_UP);
    const phon_adkey_window_t *w_chord = find_adkey_win(bd, PHON_CHORD_ANC_PLUS_VOLDOWN);
    const phon_adkey_window_t *w_voldn = find_adkey_win(bd, PHON_KEY_VOL_DOWN);
    const phon_adkey_window_t *w_anc   = find_adkey_win(bd, PHON_KEY_ANC);

    CHECK_TRUE(phon_adkey_decode_raw(raw_volup) == PHON_KEY_VOL_UP, "Vol+");
    CHECK_TRUE(phon_adkey_decode_raw(raw_chord) == PHON_CHORD_ANC_PLUS_VOLDOWN, "rollback chord");
    CHECK_TRUE(phon_adkey_decode_raw(raw_voldn) == PHON_KEY_VOL_DOWN, "Vol-");
    CHECK_TRUE(phon_adkey_decode_raw(raw_anc) == PHON_KEY_ANC, "ANC");
    if (w_pwr && w_volup && w_volup->adc_min > w_pwr->adc_max + 1u) {
        CHECK_TRUE(phon_adkey_decode_raw((uint16_t)((w_pwr->adc_max + w_volup->adc_min) / 2u)) == PHON_KEY_NONE,
                   "guard between Power and Vol+");
    }
    if (w_volup && w_chord && w_chord->adc_min > w_volup->adc_max + 1u) {
        CHECK_TRUE(phon_adkey_decode_raw((uint16_t)((w_volup->adc_max + w_chord->adc_min) / 2u)) == PHON_KEY_NONE,
                   "guard between Vol+ and rollback");
    }
    if (w_voldn && w_anc && w_anc->adc_min > w_voldn->adc_max + 1u) {
        CHECK_TRUE(phon_adkey_decode_raw((uint16_t)((w_voldn->adc_max + w_anc->adc_min) / 2u)) == PHON_KEY_NONE,
                   "guard between Vol- and ANC");
    }
    phon_adkey_event_t evt;
    phon_sim_adc_set_adkey_raw(raw_pwr);
    phon_adkey_scan(100u, &evt);
    CHECK_TRUE(evt.pressed_edges == PHON_KEY_POWER_PLAY && !evt.power_long_3s, "Power down edge");
    phon_adkey_scan(3150u, &evt);
    CHECK_TRUE(evt.power_long_3s, "3s Power long-press fires once");
    phon_sim_adc_set_adkey_raw(PHON_ADKEY_MAX_ADC);
    phon_adkey_scan(3200u, &evt);
    CHECK_TRUE(evt.short_clicks == 0u, "no spurious short-click after 3s long-press");

    phon_sim_set_vbus(true);
    phon_sim_adc_set_adkey_raw(raw_volup);
    CHECK_TRUE(phon_bsp_early_rescue_check() == PHON_KEY_VOL_UP &&
               !phon_sim_did_enter_maskrom_dfu(), "Vol+ cannot trigger USB DFU");
    phon_sim_adc_set_adkey_raw(raw_chord);
    CHECK_TRUE(phon_bsp_early_rescue_check() == PHON_CHORD_ANC_PLUS_VOLDOWN &&
               !phon_sim_did_enter_maskrom_dfu(), "rollback chord takes precedence over USB DFU");
    phon_sim_adc_set_adkey_raw(raw_anc);
    CHECK_TRUE(phon_bsp_early_rescue_check() == PHON_KEY_ANC, "early check returns ANC");
    CHECK_TRUE(phon_sim_is_wdt_hw_reset_armed(), "P11_WDT 8s HW reset armed");
    CHECK_TRUE(phon_sim_did_enter_maskrom_dfu(), "[ANC]+VBUS jumped to MaskROM DFU");
}

static void test_icm42607p_probe_mreg1_wom_and_fifo(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    /* 1. ICM-42607-P (0x60), INT1/INT2 unconnected (NC) */
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(0x60u, -1, -1);
    CHECK_TRUE(phon_icm_init() == PHON_OK, "ICM-42607-P (0x60) init OK");
    CHECK_TRUE(phon_sim_icm_is_vdd_powered(), "IMU VDD powered");
    CHECK_TRUE(phon_icm_is_online() && phon_icm_get_whoami() == 0x60u, "WHO_AM_I 0x60");
    CHECK_TRUE(phon_icm_get_detected_int_pin() == -1 && phon_icm_get_detected_int_line() == 0, "NC INT=-1");

    /* 2. ICM-42670-P (0x67) with INT1 wired to a free candidate pin */
    const int int1_pin = pick_nth_free_int_pin(0u);
    CHECK_TRUE(int1_pin >= 0, "Board has free INT1 probe candidate");
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(0x67u, int1_pin, -1);
    CHECK_TRUE(phon_icm_init() == PHON_OK, "ICM-42670-P (0x67) init OK");
    CHECK_TRUE(phon_icm_get_detected_int_pin() == int1_pin && phon_icm_get_detected_int_line() == 1,
               "0b101010 auto-probe discovered INT1");

    /* 3. INT2 wired to a second free candidate pin; allocated ADC0 mic pin ignored */
    const int int2_pin = pick_nth_free_int_pin(1u);
    CHECK_TRUE(int2_pin >= 0 && int2_pin != int1_pin, "Board has second free INT probe candidate");
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(0x60u, -1, int2_pin);
    CHECK_TRUE(phon_icm_init() == PHON_OK && phon_icm_get_detected_int_pin() == int2_pin &&
               phon_icm_get_detected_int_line() == 2, "discovered INT2");

    phon_sim_reset_all();
    phon_sim_icm_configure_chip(0x60u, (int)bd->pin_adc0_ff_p, -1);
    CHECK_TRUE(phon_icm_init() == PHON_OK && phon_icm_get_detected_int_pin() == -1,
               "allocated ADC0 mic pin excluded from INT probe");
    CHECK_TRUE(phon_sim_gpio_get_pc07_touch_count() == 0u, "PC07 never touched by INT probe");

    /* 4. MREG1 indirect access from sleep + 12.5 Hz differential WOM + power-down */
    CHECK_TRUE(phon_icm_sleep_reg() == PHON_OK, "sleep_reg");
    CHECK_TRUE(phon_icm_write_mreg1(0x4Bu, 0x2Au) == PHON_OK, "MREG1 write wakes MCLK");
    uint8_t mr = 0u;
    CHECK_TRUE(phon_icm_read_mreg1(0x4Bu, &mr) == PHON_OK && mr == 0x2Au, "MREG1 readback 0x2A");

    CHECK_TRUE(phon_icm_enable_wom_lp(62u) == PHON_OK, "WOM 62 mg -> 16 LSB");
    CHECK_TRUE(phon_sim_icm_peek_mreg1(PHON_ICM_MREG1_ACCEL_WOM_X_THR) == 16u &&
               phon_sim_icm_peek_mreg1(PHON_ICM_MREG1_ACCEL_WOM_Y_THR) == 16u &&
               phon_sim_icm_peek_mreg1(PHON_ICM_MREG1_ACCEL_WOM_Z_THR) == 16u, "WOM X/Y/Z == 16");
    CHECK_TRUE(phon_sim_icm_peek_reg(PHON_ICM_REG_WOM_CONFIG) == 0x0Bu, "differential OR WOM");
    CHECK_TRUE(phon_sim_icm_peek_reg(PHON_ICM_REG_PWR_MGMT0) == 0x02u, "12.5 Hz LP Accel");

    CHECK_TRUE(phon_icm_power_down() == PHON_OK && !phon_sim_icm_is_vdd_powered(),
               "power_down cuts PC01 VDD rail");
}

static phon_gesture_t pump_fifo_to_gestures(uint32_t now_ms)
{
    phon_icm_sample_t buf[64];
    size_t n = 0u;
    CHECK_TRUE(phon_icm_read_fifo(buf, 64u, now_ms, &n) == PHON_OK, "read_fifo");
    phon_gesture_t hit = PHON_GESTURE_NONE;
    for (size_t i = 0u; i < n; i++) {
        phon_gesture_t g = phon_gestures_feed_sample(
            buf[i].acc_up_g, buf[i].acc_fwd_g, buf[i].acc_right_g,
            buf[i].gyro_pitch_dps, buf[i].gyro_roll_dps, buf[i].gyro_yaw_dps,
            buf[i].timestamp_ms, buf[i].has_gyro);
        if (g != PHON_GESTURE_NONE) hit = g;
    }
    return hit;
}

static void test_3d_nod_shake_and_400hz_double_tap(void)
{
    phon_sim_reset_all();
    phon_gestures_reset();
    CHECK_TRUE(phon_icm_init() == PHON_OK, "init IMU");
    CHECK_TRUE(phon_icm_set_fifo_rate(false) == PHON_OK, "100 Hz mode");

    uint32_t t_ms = 1000u;
    /* 1. Head Nod (+145 <-> -145 dps pitch, < 15 dps yaw) */
    for (uint32_t s = 0u; s < 50u; s++) {
        float ts = (float)s * 0.010f;
        float p  = (ts <= 0.40f) ? (145.0f * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        float y  = (ts <= 0.40f) ? (12.0f  * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, p, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == PHON_GESTURE_NOD, "classify NOD");

    /* Clear 600 ms refractory + verify diagonal & one-way turn rejection */
    for (uint32_t s = 0u; s < 80u; s++) {
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true);
        t_ms += 10u;
    }
    (void)pump_fifo_to_gestures(t_ms);

    for (uint32_t s = 0u; s < 50u; s++) {
        float ts = (float)s * 0.010f;
        float p  = (ts <= 0.40f) ? (145.0f * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        float y  = (ts <= 0.40f) ? (95.0f  * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, p, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == PHON_GESTURE_NONE, "reject diagonal motion");

    for (uint32_t s = 0u; s < 55u; s++) {
        float ts = (float)s * 0.010f;
        float y  = (ts <= 0.28f) ? (165.0f * (float)sin(TEST_PI_D * ts / 0.28)) : 0.0f;
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 4.0f, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == PHON_GESTURE_NONE, "reject one-way head turn");

    /* 2. Head Shake (1.5-cycle alternating yaw +-155 dps) */
    for (uint32_t s = 0u; s < 70u; s++) {
        float ts = (float)s * 0.010f;
        float y  = (ts <= 0.60f) ? (155.0f * (float)sin(2.0 * TEST_PI_D * ts / 0.40)) : 0.0f;
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 15.0f, 0.0f, y, true);
        t_ms += 10u;
    }
    CHECK_TRUE(pump_fifo_to_gestures(t_ms) == PHON_GESTURE_SHAKE, "classify SHAKE");

    /* 3. 400 Hz Shell Double-Tap (10 ms spikes 180 ms apart + refractory guard) */
    phon_gestures_reset();
    CHECK_TRUE(phon_icm_set_fifo_rate(true) == PHON_OK, "400 Hz mode");
    uint32_t tap_hits = 0u;
    for (uint32_t chunk = 0u; chunk < 8u; chunk++) {
        for (uint32_t s = 0u; s < 40u; s++) {
            uint32_t idx = chunk * 40u + s;
            float z = ((idx >= 20u && idx < 24u) || (idx >= 92u && idx < 96u) ||
                       (idx >= 152u && idx < 156u)) ? 2.35f : 0.0f;
            phon_sim_icm_push_earcup_sample(1.0f, 0.0f, z, 3.0f, 0.0f, 2.0f, true);
        }
        t_ms += 100u;
        if (pump_fifo_to_gestures(t_ms) == PHON_GESTURE_DOUBLE_TAP) tap_hits++;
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
