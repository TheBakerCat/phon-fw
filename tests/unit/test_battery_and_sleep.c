/*
 * Unit Tests: 1% Battery Filter (15%/5% Low-Bat Alerts) & 4-Tier Smart Sleep
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/app/headset_app.h"
#include "s40/board/descriptor.h"
#include "s40/bsp/board.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/battery.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/smart_anc.h"
#include "s40/services/smart_sleep.h"
#include "s40/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

extern uint32_t s40_sim_media_control_count(void);
extern s40_media_control_t s40_sim_last_media_control(void);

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

static void test_battery_curve_hysteresis_and_low_alerts(void)
{
    s40_sim_reset_all();
    s40_battery_init();

    CHECK(s40_battery_curve_lookup_1pct(3100u) == 0u,   "3100 mV -> 0%");
    CHECK(s40_battery_curve_lookup_1pct(3200u) == 5u,   "3200 mV -> 5%");
    CHECK(s40_battery_curve_lookup_1pct(3400u) == 10u,  "3400 mV -> 10%");
    CHECK(s40_battery_curve_lookup_1pct(3710u) == 50u,  "3710 mV -> 50%");
    CHECK(s40_battery_curve_lookup_1pct(4120u) == 100u, "4120 mV -> 100%");

    /* Seed discharging at ~22% (3480 mV) */
    CHECK(s40_battery_feed_adc_sample(mv_to_vbat_raw(3480u), 200u, false, false) == S40_BAT_ALERT_NONE,
          "No alert at 22%");
    uint8_t p0 = s40_battery_get_percent_1pct(NULL, NULL);
    CHECK(p0 >= 20u && p0 <= 25u, "Seeded ~22%");

    /* Monotonic discharge: brief voltage rebound must NOT tick SoC upward */
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3900u), 200u, false, false);
    CHECK(s40_battery_get_percent_1pct(NULL, NULL) <= p0, "Discharge never rebounds upward");

    /* Discharge across 15% threshold -> S40_BAT_ALERT_LOW_15PCT fires exactly once */
    bool got_15 = false;
    for (int i = 0; i < 40; i++) {
        s40_battery_alert_t a = s40_battery_feed_adc_sample(mv_to_vbat_raw(3416u), 200u, false, true);
        if (a == S40_BAT_ALERT_LOW_15PCT) {
            CHECK(!got_15, "15% alert must fire only once");
            got_15 = true;
        }
    }
    CHECK(got_15, "15% low-battery crossing detected");

    /* Continue discharging across 5% threshold -> S40_BAT_ALERT_CRIT_5PCT fires once */
    bool got_5 = false;
    for (int i = 0; i < 60; i++) {
        s40_battery_alert_t a = s40_battery_feed_adc_sample(mv_to_vbat_raw(3152u), 200u, false, true);
        if (a == S40_BAT_ALERT_CRIT_5PCT) {
            CHECK(!got_5, "5% alert must fire only once");
            got_5 = true;
        }
    }
    CHECK(got_5, "5% critical-battery crossing detected");

    /* Plugging VBUS from ~4% must NOT snap to 100% in 16s even if charger terminal hits 4176 mV;
     * instead it ramps monotonically upward at <= +3 cpct/s (~1.8%/min), caps at 99% until
     * >= 98.5% + 8 ticks, and latches 100% only after sustained charge completion. */
    for (int i = 0; i < 16; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4176u), 200u, true, false);
    }
    bool chg = false;
    uint8_t early_chg_pct = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && early_chg_pct < 10u,
          "16s at 4176 mV from low SoC must NOT bypass slew limiter to 100%");
    for (int i = 0; i < 3500; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4176u), 200u, true, false);
    }
    CHECK(s40_battery_get_percent_1pct(NULL, &chg) == 100u && !chg,
          "Full charge latched at 100% after sustained CV progression");
    CHECK((s40_battery_get_charging_flags() & 0x06u) == 0x06u, "VBUS + Full flags set");
}

static void test_battery_charger_plugin_spike_and_cc_cv_slew(void)
{
    s40_sim_reset_all();
    s40_battery_init();

    /* 1. Discharging at ~60% (3770 mV terminal) */
    for (int i = 0; i < 6; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3770u), 200u, false, true);
    }
    bool chg = false;
    uint8_t pre_plug = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && pre_plug >= 57u && pre_plug <= 63u, "Steady ~60% before VBUS plug-in");

    /* 2. Plug in VBUS with a 1-tick 4260 mV charger inrush spike followed by +145 mV CC charge rise (3915 mV).
     *    Firmware must NOT latch 100%, must NOT contaminate reported terminal_mv with 4260 mV,
     *    and must NOT rocket to 85-97%! */
    uint16_t spike_mv = 0u;
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4260u), 200u, true, true);
    uint8_t after_spike = s40_battery_get_percent_1pct(&spike_mv, &chg);
    CHECK(chg && after_spike == pre_plug && spike_mv < 4000u,
          "VBUS plug-in 4260 mV inrush spike must NOT latch 100%, contaminate terminal_mv, or jump SoC");
    CHECK((s40_battery_get_charging_flags() & S40_BAT_FLAG_FULL_LATCHED) == 0u,
          "Full latch remains clear after transient inrush spike");

    for (int i = 0; i < 10; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3915u), 200u, true, true);
    }
    uint16_t settled_cc_mv = 0u;
    uint8_t after_10s_cc = s40_battery_get_percent_1pct(&settled_cc_mv, &chg);
    CHECK(chg && after_10s_cc >= pre_plug && after_10s_cc <= (uint8_t)(pre_plug + 2u),
          "10s of CC charging (+145 mV terminal rise) stays anchored within +0..+2%");
    CHECK(settled_cc_mv >= 3900u && settled_cc_mv <= 3930u &&
          s40_battery_get_vocv_mv() >= 3755u && s40_battery_get_vocv_mv() <= 3810u,
          "Post-settle OSR re-seed reflects true CC terminal_mv & vocv_mv without -135 mV unplugged blend dip");

    /* 3. Mid-stream single-tick RF/VBUS glitch (4280 mV) while charging must be spike-clamped */
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4280u), 200u, true, true);
    CHECK((s40_battery_get_charging_flags() & S40_BAT_FLAG_FULL_LATCHED) == 0u &&
          s40_battery_get_percent_1pct(NULL, NULL) <= (uint8_t)(pre_plug + 2u),
          "Single-tick 4280 mV RF/charger spike rejected without false full latch");

    /* 4. Unplugging VBUS with a 1-tick 3450 mV droop holds SoC across settle ticks, then re-seeds unplugged mv */
    uint8_t before_unplug = s40_battery_get_percent_1pct(NULL, NULL);
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3450u), 200u, false, true);
    CHECK(s40_battery_get_percent_1pct(NULL, &chg) == before_unplug && !chg,
          "Unplug transient holds pre-unplug SoC cleanly");
    for (int i = 0; i < 3; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3770u), 200u, false, true);
    }
    uint16_t settled_unplug_mv = 0u;
    (void)s40_battery_get_percent_1pct(&settled_unplug_mv, &chg);
    CHECK(!chg && settled_unplug_mv >= 3755u && settled_unplug_mv <= 3785u &&
          s40_battery_get_vocv_mv() >= 3755u && s40_battery_get_vocv_mv() <= 3795u,
          "Post-unplug settle re-seeds OSR window without +135 mV charging hangover");

    /* 4a. High-SoC (~80%, 3900 mV) VBUS plug-in pushing terminal into CV knee (4152 mV, +252 mV)
     *     must auto-calibrate base polarization across the CV knee without rapid climb or unplug drop! */
    s40_sim_reset_all();
    s40_battery_init();
    for (int i = 0; i < 6; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3900u), 200u, false, false);
    }
    uint8_t hi_pre = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && hi_pre >= 78u && hi_pre <= 83u, "Steady ~80% before high-SoC VBUS plug-in");
    for (int i = 0; i < 60; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4152u), 200u, true, false);
    }
    uint8_t hi_after_60s = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && hi_after_60s >= hi_pre && hi_after_60s <= (uint8_t)(hi_pre + 2u),
          "High-SoC CV-knee plug-in (+252 mV) must stay anchored within +0..+2% over 60s");
    for (int i = 0; i < 10; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3900u), 200u, false, false);
    }
    uint8_t hi_unplug = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && hi_unplug >= (uint8_t)(hi_pre - 1u) && hi_unplug <= hi_after_60s,
          "High-SoC unplug must NOT plummet below pre-plug SoC");

    /* 4b. Early rescue check configures PC04 (pin_ext_wakeup) IN_PD10K before VBUS read,
     *     and BLE beacon flags track CHARGING + TENTATIVE across VBUS transitions without wiping flags. */
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(1u);
    const s40_board_descriptor_t *bd = s40_board_descriptor();
    (void)s40_bsp_early_rescue_check();
    CHECK(s40_sim_gpio_get_mode(bd->pin_ext_wakeup) == S40_GPIO_IN_PD10K,
          "Early rescue check configures PC04 IN_PD10K before VBUS read");
    s40_sim_adc_set_vbat_vbg(mv_to_vbat_raw(3850u), 200u);
    s40_sim_set_vbus(false);
    CHECK(s40_app_init() == S40_OK, "App init unplugged");
    CHECK((s40_sim_bt_get_last_beacon_flags() & PHON_BEACON_FLAG_CHARGING) == 0u,
          "Beacon CHARGING clear when unplugged");
    s40_sim_set_vbus(true);
    s40_sim_adc_set_vbat_vbg(mv_to_vbat_raw(3985u), 200u);
    s40_app_tick_at(50u);
    CHECK((s40_sim_bt_get_last_beacon_flags() & PHON_BEACON_FLAG_CHARGING) != 0u,
          "Beacon CHARGING set immediately on VBUS plug-in edge (<50 ms) even before 1000 ms battery tick");
    s40_sim_set_vbus(false);
    s40_sim_adc_set_vbat_vbg(mv_to_vbat_raw(3850u), 200u);
    s40_app_tick_at(100u);
    CHECK((s40_sim_bt_get_last_beacon_flags() & PHON_BEACON_FLAG_CHARGING) == 0u,
          "Beacon CHARGING cleared immediately on VBUS unplug edge (<50 ms)");

    /* 5. High-SoC (~80%, 3890 mV OCV) cell hitting 4176 mV CV ceiling immediately on plug-in
     *    must NOT snap to 100% after 10-20s, and booting on USB-C at 4135 mV (~93% CC) must NOT jump to 97-100%. */
    s40_battery_init();
    for (int i = 0; i < 6; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3890u), 200u, false, false);
    }
    uint8_t p80 = s40_battery_get_percent_1pct(NULL, NULL);
    CHECK(p80 >= 78u && p80 <= 82u, "Seeded ~80% before CV plug-in");
    for (int i = 0; i < 20; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4176u), 200u, true, false);
    }
    uint8_t p80_cv = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && p80_cv <= (uint8_t)(p80 + 3u) &&
          (s40_battery_get_charging_flags() & S40_BAT_FLAG_FULL_LATCHED) == 0u,
          "80% cell hitting 4176 mV CV clamp must NOT snap to 100% in 20s");

    s40_battery_init();
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4135u), 200u, true, false);
    uint8_t boot_cc_pct = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && boot_cc_pct >= 83u && boot_cc_pct <= 88u,
          "Booting on USB-C at 4128 mV quantized terminal reports ~85% (3916 mV OCV), not 97-100%");

    /* 6. Booting on USB-C in CC regime (~3875 mV terminal with ~215 mV real charger polarization)
     *    must report ~44% on charger and stay within +-2% immediately after unplugging (3660 mV). */
    s40_battery_init();
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3875u), 200u, true, false);
    uint8_t usb_boot_pct = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && usb_boot_pct >= 42u && usb_boot_pct <= 47u,
          "Booting on USB-C at 3875 mV accounts for ~220 mV CC polarization (~44%, not 55%)");
    for (int i = 0; i < 8; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3660u), 200u, false, false);
    }
    uint8_t after_unplug_pct = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && after_unplug_pct >= (uint8_t)(usb_boot_pct - 2u) && after_unplug_pct <= usb_boot_pct,
          "Unplugging after USB boot stays within -2..0% (no 55%->44% cliff)");
}

static s40_gesture_t g_last_gesture = S40_GESTURE_NONE;
static void on_gesture_cb(s40_gesture_t g) { g_last_gesture = g; }

static void test_smart_sleep_4tier_and_wom_pickup(void)
{
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37 /* PC05 */, -1);
    CHECK(s40_bsp_init() == 0, "BSP init");

    g_last_gesture = S40_GESTURE_NONE;
    CHECK(s40_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep init");
    CHECK(s40_smart_sleep_get_detected_int_pin() == 37, "Discovered INT1 on PC05 (37)");

    /* Default layflat_to_deep_sec == 0 must stay in Tier 2 LAYFLAT_STANDBY indefinitely */
    uint32_t now = 100u;
    s40_smart_sleep_notify_activity(now, false, false);
    for (int i = 0; i < 650; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_LAYFLAT_STANDBY, "Entered LAYFLAT_STANDBY with default deep=0");
    now += 3600000u;
    s40_smart_sleep_tick(now);
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_LAYFLAT_STANDBY && !s40_sim_did_enter_smart_soff(),
          "Default deep=0 never enters P11 soft_poweroff even after > 3600s");

    /* Wake back to ACTIVE and verify explicit 2s/3s test sleep timers */
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37 /* PC05 */, -1);
    CHECK(s40_bsp_init() == 0, "BSP re-init");
    CHECK(s40_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep re-init");
    now = 100u;
    s40_smart_sleep_notify_activity(now, false, false);

    CHECK(s40_smart_sleep_set_config(2u, 3u, 62u, S40_GESTURE_MASK_ALL) == 0,
          "Set fast 2s/3s test sleep timers");

    /* Lay-flat desk samples (acc_right = +1.0g, acc_up = 0.0g) */
    for (int i = 0; i < 30; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_LAYFLAT_STANDBY,
          "Transitioned ACTIVE -> LIGHT_IDLE -> LAYFLAT_STANDBY");

    /* Advance 3.1s in lay-flat standby -> enters P11_DEEP_SLEEP & stages WOM */
    now += 3100u;
    s40_smart_sleep_tick(now);
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_P11_DEEP_SLEEP, "Entered P11_DEEP_SLEEP");
    CHECK(s40_sim_is_p11_wom_staged() && s40_sim_get_p11_wom_int_pin() == 37,
          "P11 WOM watch staged with INT1 pin 37");
    CHECK(s40_sim_did_enter_smart_soff(), "Entered smart soft-poweroff");

    /* Trigger physical WOM pickup -> wakes back to ACTIVE and fires S40_GESTURE_PICKUP */
    s40_sim_icm_trigger_wom(0x01u);
    now += 20u;
    s40_smart_sleep_tick(now);
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_ACTIVE, "Woke back to S40_PWR_ACTIVE");
    CHECK(g_last_gesture == S40_GESTURE_PICKUP, "Fired S40_GESTURE_PICKUP on WOM wake");

    /* Hard poweroff cuts IMU rail & releases PC03 hold */
    s40_smart_sleep_hard_poweroff();
    CHECK(s40_sim_did_enter_hard_poweroff(), "Entered hard poweroff (0.0 uA)");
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
        s40_sim_icm_push_earcup_sample(poses[i][0], poses[i][1], poses[i][2],
                                       42.0f + zro_dps, -35.0f + zro_dps, 28.0f + zro_dps, true);
        *now += 100u;
        s40_smart_sleep_notify_activity(*now, streaming, false);
        s40_smart_sleep_tick(*now);
    }
}

static void test_wear_detection_tilt_immunity_and_flat_doff(void)
{
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37 /* PC05 */, -1);
    CHECK(s40_bsp_init() == 0, "BSP init for wear detection");
    CHECK(s40_anc_mgr_init() == 0 && s40_anc_set_mode(S40_ANC_ON, S40_ANC_DEPTH_DEEP, false) == 0,
          "ANC_ON active before wear test");
    CHECK(s40_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep init for wear test");
    CHECK(s40_smart_sleep_set_imu_flags(
              S40_IMU_FLAG_WEAR_EN | S40_IMU_FLAG_WEAR_PAUSE |
              S40_IMU_FLAG_WEAR_ANC | S40_IMU_FLAG_SHAKE_SPEAK_GATE, 0u) == 0,
          "Enable wear pause + wear ANC");

    uint32_t now = 100u;
    s40_smart_sleep_notify_activity(now, true /* streaming */, false);

    /* 1. Put headphones on head (acc_up = +1.0g) -> enters S40_WEAR_ON_HEAD in >= 350 ms */
    for (int i = 0; i < 6; i++) {
        const float sgn = ((i & 1) == 0) ? 1.0f : -1.0f;
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, 0.4f * sgn, 0.2f * sgn, -0.3f * sgn, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD, "Entered S40_WEAR_ON_HEAD after 600 ms");
    const uint32_t media_before = s40_sim_media_control_count();

    /* 2. 60-70 deg forward tilt (acc_up=0.342g, acc_fwd=0.940g) with 2.4 dps zero-mean micro-motion for 11 s */
    for (int i = 0; i < 110; i++) {
        const float sgn = ((i & 1) == 0) ? 1.0f : -1.0f;
        s40_sim_icm_push_earcup_sample(0.342f, 0.940f, 0.0f, 2.4f * sgn, 0.5f * sgn, -0.4f * sgn, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before &&
          s40_anc_get_mode() == S40_ANC_ON,
          "70 deg forward tilt + 2-3 dps NEVER false-pauses even after 11 s");

    /* 3. 65 deg side head tilt AND 80 deg couch side-lie with 2.5 dps micro-motion at 400 Hz ODR (10.5 s) */
    for (int tick = 0; tick < 105; tick++) {
        for (int s = 0; s < 40; s++) {
            const float sgn = ((s & 4) == 0) ? 1.0f : -1.0f;
            s40_sim_icm_push_earcup_sample(0.174f, 0.0f, 0.985f, 0.4f * sgn, 2.5f * sgn, 0.3f * sgn, true);
        }
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before &&
          s40_anc_get_mode() == S40_ANC_ON,
          "400 Hz ODR 80 deg side tilt with 2-3 dps human motion NEVER false-pauses after 10.5 s");

    /* 4. Realistic 0.3 s removal + lay flat motionless: stays ON_HEAD at 1.5 s, pauses at ~3.0 s */
    push_removal_handling(&now, 0.0f, true);
    for (int i = 0; i < 15; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before,
          "Still ON_HEAD at 1.5 s (no premature 1.2 s pause)");

    for (int i = 0; i < 16; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_DESK &&
          s40_sim_media_control_count() == media_before + 1u &&
          s40_sim_last_media_control() == S40_MEDIA_PAUSE &&
          s40_anc_get_mode() == S40_ANC_OFF,
          "Motionless flat on desk (~3.0 s) transitions to ON_DESK, emits explicit S40_MEDIA_PAUSE & suspends ANC");

    /* 5a. Put-on within 1.2 s while Android AVDTP is STILL open (streaming == true) -> emits explicit S40_MEDIA_PLAY */
    now += 800u;
    s40_smart_sleep_notify_activity(now, true /* AVDTP still open pumping silent frames! */, false);
    for (int i = 0; i < 4; i++) {
        s40_sim_icm_push_earcup_sample(0.50f, 0.20f, 0.80f, 4.0f, 1.5f, 0.8f, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before + 2u &&
          s40_sim_last_media_control() == S40_MEDIA_PLAY &&
          s40_anc_get_mode() == S40_ANC_ON,
          "Doff -> don within 2 s while AVDTP streaming==true emits explicit S40_MEDIA_PLAY & restores ANC_ON");

    /* 5b. Doff -> don with USB vbus_present == true (and deferred call hold check) */
    s40_smart_sleep_set_vbus_present(true);
    push_removal_handling(&now, 0.0f, true);
    for (int i = 0; i < 31; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_DESK &&
          s40_sim_media_control_count() == media_before + 3u &&
          s40_sim_last_media_control() == S40_MEDIA_PAUSE,
          "Doff with vbus_present==true emits S40_MEDIA_PAUSE");

    /* AVDTP closes while on desk, VBUS stays true, put on during active call -> holds resume until call ends */
    s40_smart_sleep_notify_activity(now, false, true /* call_active */);
    for (int i = 0; i < 4; i++) {
        s40_sim_icm_push_earcup_sample(0.80f, 0.15f, 0.0f, 3.0f, 1.0f, 0.5f, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, false, true);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before + 3u,
          "Put-on during active call preserves wear_auto_paused without firing PLAY mid-call");

    /* Call ends while still ON_HEAD with vbus_present==true -> immediately emits S40_MEDIA_PLAY */
    now += 200u;
    s40_smart_sleep_notify_activity(now, false, false);
    CHECK(s40_sim_media_control_count() == media_before + 4u &&
          s40_sim_last_media_control() == S40_MEDIA_PLAY,
          "Doff -> don with vbus_present==true emits S40_MEDIA_PLAY cleanly once call hold clears");

    /* VBUS present blocks idle deep sleep even when audio_streaming == false */
    CHECK(s40_smart_sleep_set_config(2u, 3u, 62u, S40_GESTURE_MASK_ALL) == 0, "2s/3s timers with VBUS");
    for (int i = 0; i < 40; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, true);
        now += 100u;
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_tier() == S40_PWR_ACTIVE, "vbus_present==true blocks idle sleep tiers");
    s40_smart_sleep_set_vbus_present(false);
}

static void test_wear_lie_down_immunity_zro_and_supine_resume(void)
{
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37 /* PC05 */, -1);
    CHECK(s40_bsp_init() == 0, "BSP init for lie-down immunity test");
    CHECK(s40_anc_mgr_init() == 0 && s40_anc_set_mode(S40_ANC_ON, S40_ANC_DEPTH_DEEP, false) == 0,
          "ANC_ON active before lie-down test");
    CHECK(s40_smart_sleep_init(on_gesture_cb) == 0, "Smart sleep init for lie-down test");
    CHECK(s40_smart_sleep_set_imu_flags(
              S40_IMU_FLAG_WEAR_EN | S40_IMU_FLAG_WEAR_PAUSE |
              S40_IMU_FLAG_WEAR_ANC | S40_IMU_FLAG_SHAKE_SPEAK_GATE, 0u) == 0,
          "Enable wear pause + wear ANC");

    uint32_t now = 100u;
    const float zro_dps = 2.0f; /* +2.0 dps constant silicon ZRO offset */
    s40_smart_sleep_notify_activity(now, true, false);

    /* Put on head (0.5 s) -> ON_HEAD and seed ZRO bias */
    for (int i = 0; i < 6; i++) {
        s40_sim_icm_push_earcup_sample(1.0f, 0.0f, 0.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD, "Entered ON_HEAD with +2.0 dps ZRO");
    const uint32_t media_before = s40_sim_media_control_count();

    /* (a) 30 s supine listening (acc_fwd_g = +1.0g, gyro_ac = 0) NEVER pauses */
    for (int i = 0; i < 300; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 1.0f, 0.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before &&
          s40_anc_get_mode() == S40_ANC_ON,
          "(a) 30 s supine listening (acc_fwd=+1.0g, 0 dps AC) NEVER pauses");

    /* (b) 30 s side-lying on pillow with 0.35 dps 0.25 Hz breathing wave NEVER pauses */
    for (int i = 0; i < 300; i++) {
        const float t_sec = (float)i * 0.1f;
        const float breath_dps = 0.35f * sinf(2.0f * 3.14159265f * 0.25f * t_sec);
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f,
                                       zro_dps, zro_dps + breath_dps, zro_dps, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before &&
          s40_anc_get_mode() == S40_ANC_ON,
          "(b) 30 s side-lying with 0.35 dps 0.25 Hz breathing wave NEVER pauses");

    /* (c) +2.0 dps constant ZRO gyro offset on desk pauses cleanly in ~3 s after 0.3 s removal */
    push_removal_handling(&now, zro_dps, true);
    for (int i = 0; i < 15; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before,
          "(c) +2.0 dps ZRO desk stays ON_HEAD at 1.5 s");

    for (int i = 0; i < 16; i++) {
        s40_sim_icm_push_earcup_sample(0.0f, 0.0f, 1.0f, zro_dps, zro_dps, zro_dps, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, true, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_DESK &&
          s40_sim_media_control_count() == media_before + 1u &&
          s40_sim_last_media_control() == S40_MEDIA_PAUSE &&
          s40_anc_get_mode() == S40_ANC_OFF,
          "(c) +2.0 dps constant ZRO gyro offset on desk pauses cleanly in ~3 s after removal");

    /* (d) Put-on resume while lying supine (acc_fwd_g = +0.95g) transitions ON_DESK -> ON_HEAD */
    s40_smart_sleep_notify_activity(now, false, false);
    for (int i = 0; i < 4; i++) {
        s40_sim_icm_push_earcup_sample(0.15f, 0.95f, 0.25f, zro_dps + 2.0f, zro_dps, zro_dps, true);
        now += 100u;
        s40_smart_sleep_notify_activity(now, false, false);
        s40_smart_sleep_tick(now);
    }
    CHECK(s40_smart_sleep_get_wear_state() == S40_WEAR_ON_HEAD &&
          s40_sim_media_control_count() == media_before + 2u &&
          s40_sim_last_media_control() == S40_MEDIA_PLAY &&
          s40_anc_get_mode() == S40_ANC_ON,
          "(d) Put-on resume while lying supine (acc_fwd=+0.95g) resumes media & restores ANC_ON");
}

static void test_hard_poweroff_sequence_regression(void)
{
    s40_sim_reset_all();
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37 /* PC05 */, -1);
    CHECK(s40_bsp_init() == 0, "BSP init for hard poweroff test");
    CHECK(s40_smart_sleep_init(on_gesture_cb) == 0, "Sleep init for hard poweroff test");
    CHECK(!s40_sim_did_enter_hard_poweroff(), "Hard poweroff initially false");
    CHECK(!s40_sim_did_enter_smart_soff(), "Smart soff initially false");

    s40_smart_sleep_hard_poweroff();
    CHECK(s40_sim_did_enter_hard_poweroff(), "Hard poweroff triggered with clean shutdown sequence");
    CHECK(s40_sim_gpio_get_mode(S40_PIN_IMU_VDD_EN) == S40_GPIO_OUT_LOW, "IMU VDD powered off before soff");
}

static void test_battery_high_pol_external_charger_and_unplug_stability(void)
{
    s40_sim_reset_all();
    s40_battery_init();

    /* 1. Steady discharging at ~33% (3590 mV terminal) */
    for (int i = 0; i < 6; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3590u), 200u, false, false);
    }
    bool chg = false;
    uint8_t pre_plug = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && pre_plug >= 31u && pre_plug <= 35u, "Steady ~33% before USB-C plug-in");

    /* 2. External LiPo charger IC plugs in with soft-start ramp: +120 -> +210 -> +280 mV (3870 mV).
     *    Self-calibrating CC polarization must absorb the full +280 mV external charger IR rise
     *    so SoC does NOT rapidly climb from 33% toward ~70%! */
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3710u), 200u, true, false);
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3800u), 200u, true, false);
    for (int i = 0; i < 6; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3800u), 200u, true, false);
    }
    for (int i = 0; i < 60; i++) {
        /* True cell OCV rises gently by +15 mV over 60 s of CC charging (3870 -> 3885 mV) */
        uint16_t mv = (uint16_t)(3870u + (uint16_t)((i * 15) / 60));
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(mv), 200u, true, false);
    }
    uint8_t after_60s_chg = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(chg && after_60s_chg >= pre_plug && after_60s_chg <= (uint8_t)(pre_plug + 4u),
          "60s on high-polarization (+280 mV) external charger stays anchored within +0..+4%");

    /* 3. Unplug USB-C back to true cell OCV (~3605 mV): SoC must NOT drop rapidly back down! */
    for (int i = 0; i < 15; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3605u), 200u, false, false);
    }
    uint8_t after_unplug = s40_battery_get_percent_1pct(NULL, &chg);
    CHECK(!chg && after_unplug >= pre_plug && after_unplug <= after_60s_chg &&
          (after_60s_chg - after_unplug) <= 2u,
          "Unplugging after high-pol CC charge stays within -2% without plunge-back");

    /* 4. Sudden low-voltage step must be slew-limited (<= 2% drop in a single tick) */
    uint8_t before_step = s40_battery_get_percent_1pct(NULL, NULL);
    (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(3150u), 200u, false, false);
    uint8_t after_1tick = s40_battery_get_percent_1pct(NULL, NULL);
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
