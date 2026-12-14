/*
 * Phon S40 Firmware — Top-Level Headset Application
 *
 * Orchestrates early rescue checks, subsystem bring-up (BSP, USB-C CLI,
 * 24-bit Audio/DAC/ANC/PEQ/Cues, ICM-42607-P/Gestures/P11 Sleep, BT/GATT),
 * PB01 button actions, audio cues, 20 ms IMU ticks, and 1 s battery ticks.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/app/headset_app.h"
#include "s40/bsp/board.h"
#include "s40/proto/gatt_router.h"
#include "phon/proto/smart_anc_wire.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/battery.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/ecosystem.h"
#include "s40/services/led_mgr.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_anc.h"
#include "s40/services/smart_sleep.h"
#include "s40/services/touch_mgr.h"
#include "s40/services/usb_console.h"
#include "s40/hal/adc.h"
#include "s40/hal/flash.h"
#include "s40/hal/gpio.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#define S40_IMU_TICK_ACTIVE_MS          100u /* 10 Hz active IMU poll (low jitter during LDAC) */
#define S40_IMU_TICK_LIGHT_IDLE_MS      200u /* 5 Hz IMU poll in LIGHT_IDLE (12.5 Hz LP accel) */
#define S40_IMU_TICK_WOM_WAKE_MS        20u  /* Fast 1-byte WOM check only in standby/deep sleep */
#define S40_TOUCH_TICK_ACTIVE_MS        40u  /* 25 Hz right-cup LPCTM0 poll in ACTIVE */
#define S40_TOUCH_TICK_LIGHT_IDLE_MS    120u /* ~8.3 Hz LPCTM0 poll in LIGHT_IDLE */
#define S40_TOUCH_TICK_STANDBY_MS       250u /* 4 Hz LPCTM0 poll in LAYFLAT_STANDBY / DEEP_SLEEP */
#define S40_LED_TICK_INTERVAL_MS        20u  /* 50 Hz silky-smooth hardware PWM LED engine */
#define S40_BATTERY_TICK_INTERVAL_MS    1000u
static uint32_t g_last_imu_tick_ms   = 0u;
static uint32_t g_last_touch_tick_ms = 0u;
static uint32_t g_last_led_tick_ms   = 0u;
static uint32_t g_last_bat_tick_ms   = 0u;
static bool     g_boot_pwr_held      = false;
static bool     g_bat_seeded         = false;
static bool     g_last_vbus_state    = false;

static void sync_ble_beacon_status(void)
{
    bool is_charging = false;
    uint8_t bat_pct = s40_battery_get_percent_1pct(NULL, &is_charging);
    uint8_t flags = PHON_BEACON_FLAG_CONNECTABLE;
    if (is_charging) {
        flags |= PHON_BEACON_FLAG_CHARGING;
    }
    if (s40_tentative_is_pending()) {
        flags |= PHON_BEACON_FLAG_TENTATIVE;
    }
    s40_hal_bt_update_beacon_status(bat_pct, flags);
}

static void notify_smart_anc_state(void)
{
    s40_smart_anc_telem_t t;
    uint8_t pl[PHON_SMART_ANC_TELEM_WIRE_BYTES];
    s40_smart_anc_get_telem(&t);
    s40_wire_wr_le16(&pl[0], t.eff_ff_q14);
    s40_wire_wr_le16(&pl[2], t.eff_fb_q14);
    pl[4] = (uint8_t)t.ambient_lf_db;
    pl[5] = (uint8_t)t.ambient_hf_db;
    pl[6] = t.wind_level_pct;
    pl[7] = t.hood_level_pct;
    s40_wire_wr_le16(&pl[8], t.hum_freq_hz);
    pl[10] = t.hum_prominence_db_x10;
    pl[11] = t.state_flags;
    pl[12] = t.seal_l_pct;
    pl[13] = t.seal_r_pct;
    s40_wire_wr_le16(&pl[14], (uint16_t)t.leak_l_db_x10);
    s40_wire_wr_le16(&pl[16], (uint16_t)t.leak_r_db_x10);
    pl[18] = t.fit_comp_l_db_x10;
    pl[19] = t.fit_comp_r_db_x10;
    s40_wire_wr_le32(&pl[20], t.dma_frames);
    s40_gatt_notify_event((uint8_t)PHON_EVT_SMART_ANC_STATE, pl, sizeof(pl));
}

static void on_head_gesture(s40_gesture_t gesture)
{
    if (gesture == S40_GESTURE_NONE) { return; }
    (void)s40_cues_play(S40_CUE_GESTURE_TICK, false);
    uint8_t payload[1] = { (uint8_t)gesture };
    s40_gatt_notify_event((uint8_t)PHON_EVT_GESTURE_DETECTED, payload, 1u);
    s40_log("[APP] Head gesture=%u\n", (unsigned)gesture);
}

static void on_touch_event(s40_touch_evt_t evt)
{
    if (evt == S40_TOUCH_EVT_SHORT_TAP) {
        (void)s40_cues_play(S40_CUE_GESTURE_TICK, false);
        s40_hal_bt_media_control(S40_MEDIA_PLAY_PAUSE);
    } else if (evt == S40_TOUCH_EVT_LONG_HOLD) {
        (void)s40_cues_play(S40_CUE_GESTURE_TICK, false);
    }
    s40_log("[APP] Touch evt=%u\n", (unsigned)evt);
}

static void cycle_anc_with_cue(void)
{
    s40_anc_mode_t cur = s40_anc_get_mode();
    s40_anc_mode_t next = S40_ANC_ON;
    s40_cue_id_t cue = S40_CUE_ANC_ON;

    if (cur == S40_ANC_OFF) {
        next = S40_ANC_ON;
        cue  = S40_CUE_ANC_ON;
    } else if (cur == S40_ANC_ON) {
        next = S40_ANC_TRANSPARENCY;
        cue  = S40_CUE_ANC_TRANSPARENCY;
    } else if (cur == S40_ANC_TRANSPARENCY) {
        next = S40_ANC_ADAPTIVE;
        cue  = S40_CUE_ANC_ADAPTIVE;
    } else {
        next = S40_ANC_OFF;
        cue  = S40_CUE_ANC_OFF;
    }

    s40_anc_depth_t depth = s40_anc_get_depth();
    bool wind = s40_anc_get_wind_noise_cancel();
    if (s40_anc_set_mode(next, depth, wind) == 0) {
        (void)s40_cues_play(cue, false);
        uint8_t evt[3] = {(uint8_t)next, (uint8_t)depth, wind ? 1u : 0u};
        s40_gatt_notify_event((uint8_t)PHON_EVT_ANC_MODE_CHANGED, evt, sizeof(evt));
        notify_smart_anc_state();
        s40_log("[APP] ANC mode=%u\n", (unsigned)next);
    }
}

void s40_app_enter_maskrom_dfu(void)
{
    s40_log("[APP] Jumping to MaskROM USB DFU\n");
    s40_proto_kv_flush_now();
    (void)s40_cues_play(S40_CUE_DFU_OR_OTA, true);
    s40_hal_pm_reboot_maskrom_dfu();
}

void s40_early_boot(void)
{
    s40_hal_ota_job_init();
    uint32_t keys = s40_bsp_early_rescue_check();
    if (keys == S40_CHORD_ANC_PLUS_VOLDOWN) {
        (void)s40_ota_force_rollback();
    }
    (void)s40_tentative_early_boot_guard();
}

int s40_app_init(void)
{
    int rc = s40_bsp_init();
    if (rc != 0) {
        return rc;
    }
    s40_led_mgr_init(); /* Enforce PC03 (Red) & PB04 (White) strictly OFF High-Z */

    /* Bring up USB-C CDC + Custom HID FIRST so host rescue console is live immediately */
    (void)s40_usb_console_init();
    s40_usb_console_poll(s40_hal_pm_is_vbus_present());

    /* Fault-isolate upper Audio/ANC, IMU, and BT bring-up so USB-C stays alive on any error */
    int aud_rc = s40_audio_router_init();
    if (aud_rc != 0) {
        s40_log("[APP] audio_router_init warn=%d\n", aud_rc);
    }
    s40_touch_mgr_init(on_touch_event);

    int imu_rc = s40_smart_sleep_init(on_head_gesture);
    if (imu_rc != 0) {
        s40_log("[APP] smart_sleep_init warn=%d\n", imu_rc);
    }

    s40_gatt_router_reset();
    s40_proto_restore_saved_device_name();
    int bt_rc = s40_bt_audio_mgr_init(s40_gatt_handle_packet, s40_gatt_handle_ota_stream);
    if (bt_rc != 0) {
        s40_log("[APP] bt_audio_mgr_init warn=%d\n", bt_rc);
    } else {
        uint8_t saved_bt_mode = S40_BT_MODE_CLASSIC_LDAC;
        if (s40_proto_get_saved_bt_mode(&saved_bt_mode) &&
            saved_bt_mode != S40_BT_MODE_CLASSIC_LDAC) {
            (void)s40_bt_audio_restore_boot_mode(saved_bt_mode);
        }
    }

    g_bat_seeded = false;
    const bool boot_vbus = s40_hal_pm_is_vbus_present();
    g_last_vbus_state = boot_vbus;
    uint16_t init_vbg = 0u;
    for (unsigned s = 0u; s < 4u; ++s) {
        const uint16_t vbg = s40_hal_adc_read_vbg_raw();
        if (vbg != 0u) {
            init_vbg = vbg;
            (void)s40_battery_feed_adc_sample(s40_hal_adc_read_vbat_raw(),
                                              vbg,
                                              boot_vbus,
                                              false);
        }
    }
    if (init_vbg != 0u) {
        g_bat_seeded = true;
        sync_ble_beacon_status();
    }
    s40_adkey_reset();
    g_boot_pwr_held = ((s40_adkey_read_mask() & S40_KEY_POWER_PLAY) != 0u);

    uint32_t now = s40_hal_uptime_ms();
    g_last_imu_tick_ms   = now;
    g_last_touch_tick_ms = now;
    g_last_led_tick_ms   = now;
    g_last_bat_tick_ms   = now;

    (void)s40_ecosystem_init();
    if (!s40_ecosystem_findmy_is_burst_active()) {
        s40_led_mgr_trigger_fx(S40_LED_FX_POWER_ON);
        (void)s40_cues_play(S40_CUE_POWER_ON, false);
        s40_log("[APP] Phon S40 ready\n");
    } else {
        s40_log("[APP] Phon S40 silent Find-My wake\n");
    }
    return S40_OK;
}

void s40_app_tick_at(uint32_t now_ms)
{
    s40_hal_wdt_kick();
    s40_gatt_ota_prepare_poll();
    const bool ota_was_busy = (s40_ota_finalize_status() == S40_ERR_BUSY);
    s40_ota_finalize_poll();
    if (ota_was_busy && s40_ota_finalize_status() == S40_OK) {
        s40_proto_kv_flush_now();
    }
    (void)s40_tentative_check_timeout(now_ms);

    bool vbus = s40_hal_pm_is_vbus_present();
    const bool vbus_edge = (vbus != g_last_vbus_state);
    if (g_bat_seeded && !vbus_edge) {
        sync_ble_beacon_status();
    }
    s40_smart_sleep_set_vbus_present(vbus);
    s40_usb_console_poll(vbus);

    if (s40_smart_anc_tick(now_ms)) {
        notify_smart_anc_state();
    }

    s40_adkey_event_t key_evt;
    s40_adkey_scan(now_ms, &key_evt);
    if (g_boot_pwr_held) {
        key_evt.short_clicks &= ~(uint32_t)S40_KEY_POWER_PLAY;
        if ((key_evt.held_mask & S40_KEY_POWER_PLAY) == 0u) {
            g_boot_pwr_held = false;
        }
        key_evt.power_long_3s = false;
    }

    if (key_evt.power_long_3s) {
        s40_log("[APP] Power 3s hold -> POWER_OFF cue + hard poweroff\n");
        /* Clear visual feedback immediately while user holds Power button */
        s40_hal_led_set_raw(true, false);
        s40_hal_bt_prepare_poweroff();
        (void)s40_cues_play(S40_CUE_POWER_OFF, true);
        s40_proto_kv_flush_now();
        s40_smart_sleep_hard_poweroff();
        return;
    }
    if (!key_evt.rescue_chord) {
        if ((key_evt.short_clicks & S40_KEY_ANC) != 0u) {
            cycle_anc_with_cue();
        } else if ((key_evt.short_clicks & S40_KEY_POWER_PLAY) != 0u) {
            s40_hal_bt_media_control(S40_MEDIA_PLAY_PAUSE);
        } else if ((key_evt.short_clicks & (S40_KEY_VOL_UP | S40_KEY_VOL_DOWN)) != 0u) {
            s40_hal_bt_step_media_volume((key_evt.short_clicks & S40_KEY_VOL_UP) != 0u);
        } else if ((key_evt.volume_long_presses & (S40_KEY_VOL_UP | S40_KEY_VOL_DOWN)) != 0u) {
            s40_hal_bt_media_control((key_evt.volume_long_presses & S40_KEY_VOL_UP) != 0u
                                     ? S40_MEDIA_NEXT : S40_MEDIA_PREVIOUS);
        }
    }

    s40_power_tier_t tier = s40_smart_sleep_get_tier();
    uint32_t imu_iv = (tier == S40_PWR_LAYFLAT_STANDBY || tier == S40_PWR_P11_DEEP_SLEEP)
                          ? S40_IMU_TICK_WOM_WAKE_MS
                          : ((tier == S40_PWR_LIGHT_IDLE) ? S40_IMU_TICK_LIGHT_IDLE_MS : S40_IMU_TICK_ACTIVE_MS);
    if ((now_ms - g_last_imu_tick_ms) >= imu_iv) {
        g_last_imu_tick_ms = now_ms;
        s40_smart_sleep_tick(now_ms);
    }
    tier = s40_smart_sleep_get_tier();
    uint32_t touch_iv = (tier == S40_PWR_LAYFLAT_STANDBY || tier == S40_PWR_P11_DEEP_SLEEP)
                            ? S40_TOUCH_TICK_STANDBY_MS
                            : ((tier == S40_PWR_LIGHT_IDLE) ? S40_TOUCH_TICK_LIGHT_IDLE_MS : S40_TOUCH_TICK_ACTIVE_MS);
    if ((now_ms - g_last_touch_tick_ms) >= touch_iv) {
        g_last_touch_tick_ms = now_ms;
        (void)s40_touch_mgr_tick(now_ms);
    }
    if ((now_ms - g_last_led_tick_ms) >= S40_LED_TICK_INTERVAL_MS) {
        g_last_led_tick_ms = now_ms;
        s40_led_mgr_tick(now_ms);
    }

    uint32_t bat_iv = g_bat_seeded ? S40_BATTERY_TICK_INTERVAL_MS : 200u;
    if (vbus_edge || (now_ms - g_last_bat_tick_ms) >= bat_iv) {
        g_last_bat_tick_ms = now_ms;
        g_last_vbus_state  = vbus;
        bool streaming = s40_bt_audio_is_streaming();
        bool in_call   = s40_bt_audio_is_in_call();
        uint16_t vbg   = s40_hal_adc_read_vbg_raw();
        s40_battery_alert_t alert = s40_battery_feed_adc_sample(
            s40_hal_adc_read_vbat_raw(), vbg, vbus, streaming || in_call);
        uint8_t bat_pct = s40_battery_get_percent_1pct(NULL, NULL);
        if (vbg != 0u) {
            g_bat_seeded = true;
            sync_ble_beacon_status();
        }
        bool full = (s40_battery_get_charging_flags() & S40_BAT_FLAG_FULL_LATCHED) != 0u;
        s40_led_mgr_set_charging(vbus, full, now_ms);
        s40_led_mgr_set_low_battery((bat_pct <= S40_BAT_CRIT_WARN_5PCT) ? 2u :
                                    ((bat_pct <= S40_BAT_LOW_WARN_15PCT) ? 1u : 0u));
        if (alert != S40_BAT_ALERT_NONE) {
            (void)s40_cues_play(S40_CUE_LOW_BATTERY, false);
        }
        s40_smart_sleep_notify_activity(now_ms, streaming, in_call);
    }
}

void s40_app_tick(void)
{
    s40_app_tick_at(s40_hal_uptime_ms());
}
