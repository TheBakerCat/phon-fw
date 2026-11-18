/*
 * Unit Tests: 1% Battery Filter (15%/5% Low-Bat Alerts) & 4-Tier Smart Sleep
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/bsp/board.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/battery.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/smart_sleep.h"
#include "s40/sim/sim_harness.h"

#include <stdio.h>
#include <stdlib.h>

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

    /* Plugging VBUS charges monotonically upward and latches 100% at >= 4155 mV */
    for (int i = 0; i < 16; i++) {
        (void)s40_battery_feed_adc_sample(mv_to_vbat_raw(4176u), 200u, true, false);
    }
    bool chg = true;
    CHECK(s40_battery_get_percent_1pct(NULL, &chg) == 100u && !chg,
          "Full charge latched at 100%");
    CHECK((s40_battery_get_charging_flags() & 0x06u) == 0x06u, "VBUS + Full flags set");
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
    CHECK(s40_smart_sleep_set_config(2u, 3u, 62u, S40_GESTURE_MASK_ALL) == 0,
          "Set fast 2s/3s test sleep timers");

    /* Lay-flat desk samples (acc_right = +1.0g, acc_up = 0.0g) */
    uint32_t now = 100u;
    s40_smart_sleep_notify_activity(now, false, false);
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

int main(void)
{
    test_battery_curve_hysteresis_and_low_alerts();
    test_smart_sleep_4tier_and_wom_pickup();
    printf("PASS: test_battery_and_sleep\n");
    return 0;
}
