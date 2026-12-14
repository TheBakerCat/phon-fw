/*
 * Unit Tests: 1% Battery Filter (15%/5% Low-Bat Alerts) & 4-Tier Smart Sleep
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/app/headset_app.h"
#include "phon/board/descriptor.h"
#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/battery.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/smart_anc.h"
#include "phon/services/smart_sleep.h"
#include "phon/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

extern uint32_t phon_sim_media_control_count(void);
extern phon_media_control_t phon_sim_last_media_control(void);

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
            exit(1);                                                          \
        }                                                                     \
    } while (0)

static uint16_t mv_to_vbat_raw(uint16_t mv)
{
    /* vbg_raw = 200 -> 800mV; vbat_raw = mv * 200 / 3200 = mv / 16 */
    return (uint16_t)((mv + 8u) / 16u);
}

static uint16_t mv_for_pct(const phon_board_descriptor_t *bd, uint8_t target_pct)
{
    const uint16_t *mv = bd->battery_curve_mv;
    const uint8_t  *pct = bd->battery_curve_pct;
    const size_t    n = bd->battery_curve_points;
    if (target_pct <= pct[0]) { return mv[0]; }
    if (target_pct >= pct[n - 1u]) { return mv[n - 1u]; }
    for (size_t i = 0u; i + 1u < n; i++) {
        if (target_pct >= pct[i] && target_pct <= pct[i + 1u]) {
            uint32_t dp = (uint32_t)(pct[i + 1u] - pct[i]);
            if (dp == 0u) { return mv[i]; }
            return (uint16_t)(mv[i] + (((uint32_t)(target_pct - pct[i]) *
                                        (uint32_t)(mv[i + 1u] - mv[i])) / dp));
        }
    }
    return mv[n - 1u];
}

static int pick_free_int_pin(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    size_t cnt = 0u;
    const uint8_t *cands = phon_led_probe_candidates(&cnt);
    for (size_t i = 0u; i < cnt; i++) {
        uint8_t p = cands[i];
        if (p != bd->pin_led_red && p != bd->pin_led_white && p != bd->pin_touch_right) {
            return (int)p;
        }
    }
    return -1;
}

static void test_battery_curve_hysteresis_and_low_alerts(void)
{
    phon_sim_reset_all();
    phon_battery_init();

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    for (size_t i = 0u; i < bd->battery_curve_points; i++) {
        CHECK(phon_battery_curve_lookup_1pct(bd->battery_curve_mv[i]) == bd->battery_curve_pct[i],
              "curve knot matches descriptor");
    }

    /* Seed discharging at ~22% */
    const uint16_t mv22 = mv_for_pct(bd, 22u);
    CHECK(phon_battery_feed_adc_sample(mv_to_vbat_raw(mv22), 200u, false, false) == PHON_BAT_ALERT_NONE,
          "No alert at 22%");
    uint8_t p0 = phon_battery_get_percent_1pct(NULL, NULL);
    CHECK(p0 >= 19u && p0 <= 25u, "Seeded ~22%");

    /* Monotonic discharge: brief voltage rebound must NOT tick SoC upward */
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv_for_pct(bd, 80u)), 200u, false, false);
    CHECK(phon_battery_get_percent_1pct(NULL, NULL) <= p0, "Discharge never rebounds upward");

    /* Discharge across 15% threshold -> PHON_BAT_ALERT_LOW_15PCT fires exactly once */
    const uint16_t mv12 = mv_for_pct(bd, 12u);
    bool got_15 = false;
    for (int i = 0; i < 40; i++) {
        phon_battery_alert_t a = phon_battery_feed_adc_sample(mv_to_vbat_raw(mv12), 200u, false, true);
        if (a == PHON_BAT_ALERT_LOW_15PCT) {
            CHECK(!got_15, "15% alert must fire only once");
            got_15 = true;
        }
    }
    CHECK(got_15, "15% low-battery crossing detected");

    /* Continue discharging across 5% threshold -> PHON_BAT_ALERT_CRIT_5PCT fires once */
    const uint16_t mv2 = mv_for_pct(bd, 2u);
    bool got_5 = false;
    for (int i = 0; i < 60; i++) {
        phon_battery_alert_t a = phon_battery_feed_adc_sample(mv_to_vbat_raw(mv2), 200u, false, true);
        if (a == PHON_BAT_ALERT_CRIT_5PCT) {
            CHECK(!got_5, "5% alert must fire only once");
            got_5 = true;
        }
    }
    CHECK(got_5, "5% critical-battery crossing detected");

    /* Plugging VBUS from ~4% must NOT snap to 100% in 16s even if charger terminal hits CV ceiling;
     * instead it ramps monotonically upward at <= +3 cpct/s (~1.8%/min), caps at 99% until
     * >= 98.5% + 8 ticks, and latches 100% only after sustained charge completion. */
    const uint16_t cv_full_mv = (uint16_t)(bd->vbat_full_mv + 56u);
    for (int i = 0; i < 16; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(cv_full_mv), 200u, true, false);
    }
    bool chg = false;
    uint8_t early_chg_pct = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && early_chg_pct < 10u,
          "16s at CV float from low SoC must NOT bypass slew limiter to 100%");
    for (int i = 0; i < 3500; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(cv_full_mv), 200u, true, false);
    }
    CHECK(phon_battery_get_percent_1pct(NULL, &chg) == 100u && !chg,
          "Full charge latched at 100% after sustained CV progression");
    CHECK((phon_battery_get_charging_flags() & 0x06u) == 0x06u, "VBUS + Full flags set");
}

static void test_battery_charger_plugin_spike_and_cc_cv_slew(void)
{
    phon_sim_reset_all();
    phon_battery_init();

    const phon_board_descriptor_t *bd = phon_board_descriptor();

    /* 1. Discharging at ~60% */
    const uint16_t mv60 = mv_for_pct(bd, 60u);
    for (int i = 0; i < 6; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv60), 200u, false, true);
    }
    bool chg = false;
    uint8_t pre_plug = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && pre_plug >= 57u && pre_plug <= 63u, "Steady ~60% before VBUS plug-in");

    /* 2. Plug in VBUS with a 1-tick 4260 mV charger inrush spike followed by +145 mV CC charge rise.
     *    Firmware must NOT latch 100%, must NOT contaminate reported terminal_mv with 4260 mV,
     *    and must NOT rocket to 85-97%! */
    const uint16_t cc_rise_mv = (uint16_t)(mv60 + 145u);
    uint16_t spike_mv = 0u;
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(4260u), 200u, true, true);
    uint8_t after_spike = phon_battery_get_percent_1pct(&spike_mv, &chg);
    CHECK(chg && after_spike == pre_plug && spike_mv < (uint16_t)(mv60 + 230u),
          "VBUS plug-in 4260 mV inrush spike must NOT latch 100%, contaminate terminal_mv, or jump SoC");
    CHECK((phon_battery_get_charging_flags() & PHON_BAT_FLAG_FULL_LATCHED) == 0u,
          "Full latch remains clear after transient inrush spike");

    for (int i = 0; i < 10; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(cc_rise_mv), 200u, true, true);
    }
    uint16_t settled_cc_mv = 0u;
    uint8_t after_10s_cc = phon_battery_get_percent_1pct(&settled_cc_mv, &chg);
    CHECK(chg && after_10s_cc >= pre_plug && after_10s_cc <= (uint8_t)(pre_plug + 2u),
          "10s of CC charging (+145 mV terminal rise) stays anchored within +0..+2%");
    CHECK(settled_cc_mv >= (uint16_t)(cc_rise_mv - 15u) && settled_cc_mv <= (uint16_t)(cc_rise_mv + 15u) &&
          phon_battery_get_vocv_mv() >= (uint16_t)(mv60 - 15u) &&
          phon_battery_get_vocv_mv() <= (uint16_t)(mv60 + 40u),
          "Post-settle OSR re-seed reflects true CC terminal_mv & vocv_mv without -135 mV unplugged blend dip");

    /* 3. Mid-stream single-tick RF/VBUS glitch (4280 mV) while charging must be spike-clamped */
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(4280u), 200u, true, true);
    CHECK((phon_battery_get_charging_flags() & PHON_BAT_FLAG_FULL_LATCHED) == 0u &&
          phon_battery_get_percent_1pct(NULL, NULL) <= (uint8_t)(pre_plug + 2u),
          "Single-tick 4280 mV RF/charger spike rejected without false full latch");

    /* 4. Unplugging VBUS with a 1-tick 3450 mV droop holds SoC across settle ticks, then re-seeds unplugged mv */
    uint8_t before_unplug = phon_battery_get_percent_1pct(NULL, NULL);
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(3450u), 200u, false, true);
    CHECK(phon_battery_get_percent_1pct(NULL, &chg) == before_unplug && !chg,
          "Unplug transient holds pre-unplug SoC cleanly");
    for (int i = 0; i < 3; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv60), 200u, false, true);
    }
    uint16_t settled_unplug_mv = 0u;
    (void)phon_battery_get_percent_1pct(&settled_unplug_mv, &chg);
    CHECK(!chg && settled_unplug_mv >= (uint16_t)(mv60 - 15u) &&
          settled_unplug_mv <= (uint16_t)(mv60 + 15u) &&
          phon_battery_get_vocv_mv() >= (uint16_t)(mv60 - 15u) &&
          phon_battery_get_vocv_mv() <= (uint16_t)(mv60 + 25u),
          "Post-unplug settle re-seeds OSR window without +135 mV charging hangover");

    /* 4a. High-SoC (~80%) VBUS plug-in pushing terminal into CV knee (4152 mV)
     *     must auto-calibrate base polarization across the CV knee without rapid climb or unplug drop! */
    phon_sim_reset_all();
    phon_battery_init();
    const uint16_t mv80 = mv_for_pct(bd, 80u);
    for (int i = 0; i < 6; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv80), 200u, false, false);
    }
    uint8_t hi_pre = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && hi_pre >= 78u && hi_pre <= 83u, "Steady ~80% before high-SoC VBUS plug-in");
    for (int i = 0; i < 60; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(4152u), 200u, true, false);
    }
    uint8_t hi_after_60s = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && hi_after_60s >= hi_pre && hi_after_60s <= (uint8_t)(hi_pre + 2u),
          "High-SoC CV-knee plug-in must stay anchored within +0..+2% over 60s");
    for (int i = 0; i < 10; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv80), 200u, false, false);
    }
    uint8_t hi_unplug = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && hi_unplug >= (uint8_t)(hi_pre - 1u) && hi_unplug <= hi_after_60s,
          "High-SoC unplug must NOT plummet below pre-plug SoC");

    /* 4b. Early rescue check configures pin_ext_wakeup IN_PD10K before VBUS read,
     *     and BLE beacon flags track CHARGING + TENTATIVE across VBUS transitions without wiping flags. */
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    (void)phon_bsp_early_rescue_check();
    CHECK(phon_sim_gpio_get_mode(bd->pin_ext_wakeup) == PHON_GPIO_IN_PD10K,
          "Early rescue check configures pin_ext_wakeup IN_PD10K before VBUS read");
    phon_sim_adc_set_vbat_vbg(mv_to_vbat_raw(3850u), 200u);
    phon_sim_set_vbus(false);
    CHECK(phon_app_init() == PHON_OK, "App init unplugged");
    CHECK((phon_sim_bt_get_last_beacon_flags() & PHON_BEACON_FLAG_CHARGING) == 0u,
          "Beacon CHARGING clear when unplugged");
    phon_sim_set_vbus(true);
    phon_sim_adc_set_vbat_vbg(mv_to_vbat_raw(3985u), 200u);
    phon_app_tick_at(50u);
    CHECK((phon_sim_bt_get_last_beacon_flags() & PHON_BEACON_FLAG_CHARGING) != 0u,
          "Beacon CHARGING set immediately on VBUS plug-in edge (<50 ms) even before 1000 ms battery tick");
    phon_sim_set_vbus(false);
    phon_sim_adc_set_vbat_vbg(mv_to_vbat_raw(3850u), 200u);
    phon_app_tick_at(100u);
    CHECK((phon_sim_bt_get_last_beacon_flags() & PHON_BEACON_FLAG_CHARGING) == 0u,
          "Beacon CHARGING cleared immediately on VBUS unplug edge (<50 ms)");

    /* 5. High-SoC (~80%) cell hitting 4176 mV CV ceiling immediately on plug-in
     *    must NOT snap to 100% after 10-20s, and booting on USB-C at 4135 mV (~93% CC) must NOT jump to 97-100%. */
    phon_battery_init();
    for (int i = 0; i < 6; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv80), 200u, false, false);
    }
    uint8_t p80 = phon_battery_get_percent_1pct(NULL, NULL);
    CHECK(p80 >= 78u && p80 <= 82u, "Seeded ~80% before CV plug-in");
    for (int i = 0; i < 20; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(4176u), 200u, true, false);
    }
    uint8_t p80_cv = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && p80_cv <= (uint8_t)(p80 + 3u) &&
          (phon_battery_get_charging_flags() & PHON_BAT_FLAG_FULL_LATCHED) == 0u,
          "80% cell hitting 4176 mV CV clamp must NOT snap to 100% in 20s");

    phon_battery_init();
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(4135u), 200u, true, false);
    uint8_t boot_cc_pct = phon_battery_get_percent_1pct(NULL, &chg);
    uint8_t exp_cc_pct = phon_battery_curve_lookup_1pct(3916u);
    CHECK(chg && boot_cc_pct + 3u >= exp_cc_pct && boot_cc_pct <= exp_cc_pct + 3u &&
          boot_cc_pct < 95u,
          "Booting on USB-C at 4128 mV quantized terminal subtracts CC pol, not 97-100%");

    /* 6. Booting on USB-C in CC regime (~3875 mV terminal with ~215 mV real charger polarization)
     *    must stay within +-2% immediately after unplugging (3660 mV). */
    phon_battery_init();
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(3875u), 200u, true, false);
    uint8_t usb_boot_pct = phon_battery_get_percent_1pct(NULL, &chg);
    uint8_t exp_unplug_pct = phon_battery_curve_lookup_1pct(3660u);
    CHECK(chg && usb_boot_pct + 4u >= exp_unplug_pct && usb_boot_pct <= exp_unplug_pct + 4u,
          "Booting on USB-C at 3875 mV accounts for ~220 mV CC polarization");
    for (int i = 0; i < 8; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(3660u), 200u, false, false);
    }
    uint8_t after_unplug_pct = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && after_unplug_pct >= (uint8_t)(usb_boot_pct - 2u) && after_unplug_pct <= (uint8_t)(usb_boot_pct + 1u),
          "Unplugging after USB boot stays within -2..+1% (no polarization cliff)");
}

static phon_gesture_t g_last_gesture = PHON_GESTURE_NONE;
static void on_gesture_cb(phon_gesture_t g) { g_last_gesture = g; }

static void test_smart_sleep_4tier_and_wom_pickup(void)
{
    const int int_pin = pick_free_int_pin();
    CHECK(int_pin >= 0, "Board provides a free candidate INT pin");
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    CHECK(phon_bsp_init() == 0, "BSP init");

    g_last_gesture = PHON_GESTURE_NONE;
    CHECK(phon_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep init");
    CHECK(phon_smart_sleep_get_detected_int_pin() == int_pin, "Discovered INT1 on free candidate pin");

    /* Default layflat_to_deep_sec == 0 must stay in Tier 2 LAYFLAT_STANDBY indefinitely */
    uint32_t now = 100u;
    phon_smart_sleep_notify_activity(now, false, false);
    for (int i = 0; i < 650; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_LAYFLAT_STANDBY, "Entered LAYFLAT_STANDBY with default deep=0");
    now += 3600000u;
    phon_smart_sleep_tick(now);
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_LAYFLAT_STANDBY && !phon_sim_did_enter_smart_soff(),
          "Default deep=0 never enters P11 soft_poweroff even after > 3600s");

    /* Wake back to ACTIVE and verify explicit 2s/3s test sleep timers */
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    CHECK(phon_bsp_init() == 0, "BSP re-init");
    CHECK(phon_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep re-init");
    now = 100u;
    phon_smart_sleep_notify_activity(now, false, false);

    CHECK(phon_smart_sleep_set_config(2u, 3u, 62u, PHON_GESTURE_MASK_ALL) == 0,
          "Set fast 2s/3s test sleep timers");

    /* Lay-flat desk samples (acc_right = +1.0g, acc_up = 0.0g) */
    for (int i = 0; i < 30; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_LAYFLAT_STANDBY,
          "Transitioned ACTIVE -> LIGHT_IDLE -> LAYFLAT_STANDBY");

    /* Advance 3.1s in lay-flat standby -> enters P11_DEEP_SLEEP & stages WOM */
    now += 3100u;
    phon_smart_sleep_tick(now);
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_P11_DEEP_SLEEP, "Entered P11_DEEP_SLEEP");
    CHECK(phon_sim_is_p11_wom_staged() && phon_sim_get_p11_wom_int_pin() == int_pin,
          "P11 WOM watch staged with discovered INT1 pin");
    CHECK(phon_sim_did_enter_smart_soff(), "Entered smart soft-poweroff");

    /* Trigger physical WOM pickup -> wakes back to ACTIVE and fires PHON_GESTURE_PICKUP */
    phon_sim_icm_trigger_wom(0x01u);
    now += 20u;
    phon_smart_sleep_tick(now);
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_ACTIVE, "Woke back to PHON_PWR_ACTIVE");
    CHECK(g_last_gesture == PHON_GESTURE_PICKUP, "Fired PHON_GESTURE_PICKUP on WOM wake");

    /* Hard poweroff cuts IMU rail & releases PC03 hold */
    phon_smart_sleep_hard_poweroff();
    CHECK(phon_sim_did_enter_hard_poweroff(), "Entered hard poweroff (0.0 uA)");
}

static void push_removal_handling(uint32_t *now, float zro_dps, bool streaming)
{
    /* Realistic 0.3 s removal motion taking headphones off head onto desk */
    const float poses[3][3] = {
        { 0.70f, 0.25f, 0.65f },
        { 0.35f, 0.20f, 0.92f },
        { 0.12f, 0.08f, 1.08f }
    };
    for (int i = 0; i < 3; i++) {
        phon_sim_icm_push_earcup_sample(poses[i][0], poses[i][1], poses[i][2],
                                       42.0f + zro_dps, -35.0f + zro_dps, 28.0f + zro_dps, true);
        *now += 100u;
        phon_smart_sleep_notify_activity(*now, streaming, false);
        phon_smart_sleep_tick(*now);
    }
}

static void test_wear_detection_tilt_immunity_and_flat_doff(void)
{
    const int int_pin = pick_free_int_pin();
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    CHECK(phon_bsp_init() == 0, "BSP init for wear detection");
    CHECK(phon_anc_mgr_init() == 0 && phon_anc_set_mode(PHON_ANC_ON, PHON_ANC_DEPTH_DEEP, false) == 0,
          "ANC_ON active before wear test");
    CHECK(phon_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep init for wear test");
    CHECK(phon_smart_sleep_set_imu_flags(
              PHON_IMU_FLAG_WEAR_EN | PHON_IMU_FLAG_WEAR_PAUSE |
              PHON_IMU_FLAG_WEAR_ANC | PHON_IMU_FLAG_SHAKE_SPEAK_GATE, 0u) == 0,
          "Enable wear pause + wear ANC");

    uint32_t now = 100u;
    phon_smart_sleep_notify_activity(now, true /* streaming */, false);

    /* 1. Put headphones on head (acc_up = +1.0g) -> enters PHON_WEAR_ON_HEAD in >= 350 ms */
    for (int i = 0; i < 6; i++) {
        const float sgn = ((i & 1) == 0) ? 1.0f : -1.0f;
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 0.4f * sgn, 0.2f * sgn, -0.3f * sgn, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD, "Entered PHON_WEAR_ON_HEAD after 600 ms");
    const uint32_t media_before = phon_sim_media_control_count();

    /* 2. 60-70 deg forward tilt (acc_up=0.342g, acc_fwd=0.940g) with 2.4 dps zero-mean micro-motion for 11 s */
    for (int i = 0; i < 110; i++) {
        const float sgn = ((i & 1) == 0) ? 1.0f : -1.0f;
        phon_sim_icm_push_earcup_sample(0.342f, 0.940f, 0.0f, 2.4f * sgn, 0.5f * sgn, -0.4f * sgn, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before &&
          phon_anc_get_mode() == PHON_ANC_ON,
          "70 deg forward tilt + 2-3 dps NEVER false-pauses even after 11 s");

    /* 3. 65 deg side head tilt AND 80 deg couch side-lie with 2.5 dps micro-motion at 400 Hz ODR (10.5 s) */
    for (int tick = 0; tick < 105; tick++) {
        for (int s = 0; s < 40; s++) {
            const float sgn = ((s & 4) == 0) ? 1.0f : -1.0f;
            phon_sim_icm_push_earcup_sample(0.174f, 0.0f, 0.985f, 0.4f * sgn, 2.5f * sgn, 0.3f * sgn, true);
        }
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before &&
          phon_anc_get_mode() == PHON_ANC_ON,
          "400 Hz ODR 80 deg side tilt with 2-3 dps human motion NEVER false-pauses after 10.5 s");

    /* 4. Realistic 0.3 s removal + lay flat motionless: stays ON_HEAD at 1.5 s, pauses at ~3.0 s */
    push_removal_handling(&now, 0.0f, true);
    for (int i = 0; i < 15; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before,
          "Still ON_HEAD at 1.5 s (no premature 1.2 s pause)");

    for (int i = 0; i < 16; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_DESK &&
          phon_sim_media_control_count() == media_before + 1u &&
          phon_sim_last_media_control() == PHON_MEDIA_PAUSE &&
          phon_anc_get_mode() == PHON_ANC_OFF,
          "Motionless flat on desk (~3.0 s) transitions to ON_DESK, emits explicit PHON_MEDIA_PAUSE & suspends ANC");

    /* 5a. Put-on within 1.2 s while Android AVDTP is STILL open (streaming == true) -> emits explicit PHON_MEDIA_PLAY */
    now += 800u;
    phon_smart_sleep_notify_activity(now, true /* AVDTP still open pumping silent frames! */, false);
    for (int i = 0; i < 4; i++) {
        phon_sim_icm_push_earcup_sample(0.50f, 0.20f, 0.80f, 4.0f, 1.5f, 0.8f, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before + 2u &&
          phon_sim_last_media_control() == PHON_MEDIA_PLAY &&
          phon_anc_get_mode() == PHON_ANC_ON,
          "Doff -> don within 2 s while AVDTP streaming==true emits explicit PHON_MEDIA_PLAY & restores ANC_ON");

    /* 5b. Doff -> don with USB vbus_present == true (and deferred call hold check) */
    phon_smart_sleep_set_vbus_present(true);
    push_removal_handling(&now, 0.0f, true);
    for (int i = 0; i < 31; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_DESK &&
          phon_sim_media_control_count() == media_before + 3u &&
          phon_sim_last_media_control() == PHON_MEDIA_PAUSE,
          "Doff with vbus_present==true emits PHON_MEDIA_PAUSE");

    /* AVDTP closes while on desk, VBUS stays true, put on during active call -> holds resume until call ends */
    phon_smart_sleep_notify_activity(now, false, true /* call_active */);
    for (int i = 0; i < 4; i++) {
        phon_sim_icm_push_earcup_sample(0.80f, 0.15f, 0.0f, 3.0f, 1.0f, 0.5f, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, false, true);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before + 3u,
          "Put-on during active call preserves wear_auto_paused without firing PLAY mid-call");

    /* Call ends while still ON_HEAD with vbus_present==true -> immediately emits PHON_MEDIA_PLAY */
    now += 200u;
    phon_smart_sleep_notify_activity(now, false, false);
    CHECK(phon_sim_media_control_count() == media_before + 4u &&
          phon_sim_last_media_control() == PHON_MEDIA_PLAY,
          "Doff -> don with vbus_present==true emits PHON_MEDIA_PLAY cleanly once call hold clears");

    /* VBUS present blocks idle deep sleep even when audio_streaming == false */
    CHECK(phon_smart_sleep_set_config(2u, 3u, 62u, PHON_GESTURE_MASK_ALL) == 0, "2s/3s timers with VBUS");
    for (int i = 0; i < 40; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_tier() == PHON_PWR_ACTIVE, "vbus_present==true blocks idle sleep tiers");
    phon_smart_sleep_set_vbus_present(false);
}

static void test_wear_lie_down_immunity_zro_and_supine_resume(void)
{
    const int int_pin = pick_free_int_pin();
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    CHECK(phon_bsp_init() == 0, "BSP init for lie-down immunity test");
    CHECK(phon_anc_mgr_init() == 0 && phon_anc_set_mode(PHON_ANC_ON, PHON_ANC_DEPTH_DEEP, false) == 0,
          "ANC_ON active before lie-down test");
    CHECK(phon_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep init for lie-down test");
    CHECK(phon_smart_sleep_set_imu_flags(
              PHON_IMU_FLAG_WEAR_EN | PHON_IMU_FLAG_WEAR_PAUSE |
              PHON_IMU_FLAG_WEAR_ANC | PHON_IMU_FLAG_SHAKE_SPEAK_GATE, 0u) == 0,
          "Enable wear pause + wear ANC");

    uint32_t now = 100u;
    const float zro_dps = 2.0f; /* +2.0 dps constant silicon ZRO offset */
    phon_smart_sleep_notify_activity(now, true, false);

    /* Put on head (0.5 s) -> ON_HEAD and seed ZRO bias */
    for (int i = 0; i < 6; i++) {
        phon_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD, "Entered ON_HEAD with +2.0 dps ZRO");
    const uint32_t media_before = phon_sim_media_control_count();

    /* (a) 30 s supine listening (acc_fwd_g = +1.0g, gyro_ac = 0) NEVER pauses */
    for (int i = 0; i < 300; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 1.0f, 0.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before &&
          phon_anc_get_mode() == PHON_ANC_ON,
          "(a) 30 s supine listening (acc_fwd=+1.0g, 0 dps AC) NEVER pauses");

    /* (b) 30 s side-lying on pillow with 0.35 dps 0.25 Hz breathing wave NEVER pauses */
    for (int i = 0; i < 300; i++) {
        const float t_sec = (float)i * 0.1f;
        const float breath_dps = 0.35f * sinf(2.0f * 3.14159265f * 0.25f * t_sec);
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f,
                                       zro_dps, zro_dps + breath_dps, zro_dps, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before &&
          phon_anc_get_mode() == PHON_ANC_ON,
          "(b) 30 s side-lying with 0.35 dps 0.25 Hz breathing wave NEVER pauses");

    /* (c) +2.0 dps constant ZRO gyro offset on desk pauses cleanly in ~3 s after 0.3 s removal */
    push_removal_handling(&now, zro_dps, true);
    for (int i = 0; i < 15; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before,
          "(c) +2.0 dps ZRO desk stays ON_HEAD at 1.5 s");

    for (int i = 0; i < 16; i++) {
        phon_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, true, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_DESK &&
          phon_sim_media_control_count() == media_before + 1u &&
          phon_sim_last_media_control() == PHON_MEDIA_PAUSE &&
          phon_anc_get_mode() == PHON_ANC_OFF,
          "(c) +2.0 dps constant ZRO gyro offset on desk pauses cleanly in ~3 s after removal");

    /* (d) Put-on resume while lying supine (acc_fwd_g = +0.95g) transitions ON_DESK -> ON_HEAD */
    phon_smart_sleep_notify_activity(now, false, false);
    for (int i = 0; i < 4; i++) {
        phon_sim_icm_push_earcup_sample(0.15f, 0.95f, 0.25f, zro_dps + 2.0f, zro_dps, zro_dps, true);
        now += 100u;
        phon_smart_sleep_notify_activity(now, false, false);
        phon_smart_sleep_tick(now);
    }
    CHECK(phon_smart_sleep_get_wear_state() == PHON_WEAR_ON_HEAD &&
          phon_sim_media_control_count() == media_before + 2u &&
          phon_sim_last_media_control() == PHON_MEDIA_PLAY &&
          phon_anc_get_mode() == PHON_ANC_ON,
          "(d) Put-on resume while lying supine (acc_fwd=+0.95g) resumes media & restores ANC_ON");
}

static void test_hard_poweroff_sequence_regression(void)
{
    const int int_pin = pick_free_int_pin();
    phon_sim_reset_all();
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, int_pin, -1);
    CHECK(phon_bsp_init() == 0, "BSP init for hard poweroff test");
    CHECK(phon_smart_sleep_init(on_gesture_cb) == 0, "Sleep init for hard poweroff test");
    CHECK(!phon_sim_did_enter_hard_poweroff(), "Hard poweroff initially false");
    CHECK(!phon_sim_did_enter_smart_soff(), "Smart soff initially false");

    phon_smart_sleep_hard_poweroff();
    CHECK(phon_sim_did_enter_hard_poweroff(), "Hard poweroff triggered with clean shutdown sequence");
    CHECK(phon_sim_gpio_get_mode(PHON_PIN_IMU_VDD_EN) == PHON_GPIO_OUT_LOW, "IMU VDD powered off before soff");
}

static void test_battery_high_pol_external_charger_and_unplug_stability(void)
{
    phon_sim_reset_all();
    phon_battery_init();

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint16_t mv33 = mv_for_pct(bd, 33u);

    /* 1. Steady discharging at ~33% */
    for (int i = 0; i < 6; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv33), 200u, false, false);
    }
    bool chg = false;
    uint8_t pre_plug = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && pre_plug >= 30u && pre_plug <= 36u, "Steady ~33% before USB-C plug-in");

    /* 2. External LiPo charger IC plugs in with soft-start ramp: +120 -> +210 -> +280 mV.
     *    Self-calibrating CC polarization must absorb the full +280 mV external charger IR rise
     *    so SoC does NOT rapidly climb toward ~70%! */
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw((uint16_t)(mv33 + 120u)), 200u, true, false);
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw((uint16_t)(mv33 + 210u)), 200u, true, false);
    for (int i = 0; i < 6; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw((uint16_t)(mv33 + 210u)), 200u, true, false);
    }
    for (int i = 0; i < 60; i++) {
        /* True cell OCV rises gently by +15 mV over 60 s of CC charging */
        uint16_t mv = (uint16_t)(mv33 + 280u + (uint16_t)((i * 15) / 60));
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(mv), 200u, true, false);
    }
    uint8_t after_60s_chg = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && after_60s_chg >= pre_plug && after_60s_chg <= (uint8_t)(pre_plug + 4u),
          "60s on high-polarization (+280 mV) external charger stays anchored within +0..+4%");

    /* 3. Unplug USB-C back to true cell OCV (~+15 mV): SoC must NOT drop rapidly back down! */
    for (int i = 0; i < 15; i++) {
        (void)phon_battery_feed_adc_sample(mv_to_vbat_raw((uint16_t)(mv33 + 15u)), 200u, false, false);
    }
    uint8_t after_unplug = phon_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && after_unplug >= pre_plug && after_unplug <= after_60s_chg &&
          (after_60s_chg - after_unplug) <= 2u,
          "Unplugging after high-pol CC charge stays within -2% without plunge-back");

    /* 4. Sudden low-voltage step must be slew-limited (<= 2% drop in a single tick) */
    uint8_t before_step = phon_battery_get_percent_1pct(NULL, NULL);
    (void)phon_battery_feed_adc_sample(mv_to_vbat_raw(3150u), 200u, false, false);
    uint8_t after_1tick = phon_battery_get_percent_1pct(NULL, NULL);
    CHECK(before_step - after_1tick <= 2u, "Single-tick discharge slew bounded <= 2%");
}

int main(void)
{
    test_battery_curve_hysteresis_and_low_alerts();
    test_battery_charger_plugin_spike_and_cc_cv_slew();
    test_battery_high_pol_external_charger_and_unplug_stability();
    test_smart_sleep_4tier_and_wom_pickup();
    test_wear_detection_tilt_immunity_and_flat_doff();
    test_wear_lie_down_immunity_zro_and_supine_resume();
    test_hard_poweroff_sequence_regression();
    printf("PASS: test_battery_and_sleep\n");
    return 0;
}
