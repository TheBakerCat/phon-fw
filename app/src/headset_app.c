/*
 * Phon S40 Firmware — Top-Level Headset Application
 *
 * Orchestrates early rescue checks, subsystem bring-up (BSP, USB-C CLI,
 * 24-bit Audio/DAC/ANC/PEQ/Cues, ICM-42607-P/Gestures/P11 Sleep, BT/GATT),
 * PB01 button actions, audio cues, 20 ms IMU ticks, and 1 s battery ticks.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/app/headset_app.h"
#include "phon/board/descriptor.h"
#include "phon/bsp/board.h"
#include "phon/proto/gatt_router.h"
#include "phon/proto/smart_anc_wire.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/battery.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/ecosystem.h"
#include "phon/services/led_mgr.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/smart_anc.h"
#include "phon/services/smart_sleep.h"
#include "phon/services/touch_mgr.h"
#include "phon/services/usb_console.h"
#include "phon/hal/adc.h"
#include "phon/hal/flash.h"
#include "phon/hal/gpio.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#define PHON_IMU_TICK_ACTIVE_MS          100u /* 10 Hz active IMU poll (low jitter during LDAC) */
#define PHON_IMU_TICK_LIGHT_IDLE_MS      200u /* 5 Hz IMU poll in LIGHT_IDLE (12.5 Hz LP accel) */
#define PHON_IMU_TICK_WOM_WAKE_MS        20u  /* Fast 1-byte WOM check only in standby/deep sleep */
#define PHON_TOUCH_TICK_ACTIVE_MS        40u  /* 25 Hz right-cup LPCTM0 poll in ACTIVE */
#define PHON_TOUCH_TICK_LIGHT_IDLE_MS    120u /* ~8.3 Hz LPCTM0 poll in LIGHT_IDLE */
#define PHON_TOUCH_TICK_STANDBY_MS       250u /* 4 Hz LPCTM0 poll in LAYFLAT_STANDBY / DEEP_SLEEP */
#define PHON_LED_TICK_INTERVAL_MS        20u  /* 50 Hz silky-smooth hardware PWM LED engine */
#define PHON_BATTERY_TICK_INTERVAL_MS    1000u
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
    uint8_t bat_pct = phon_battery_get_percent_1pct(NULL, &is_charging);
    uint8_t flags = PHON_BEACON_FLAG_CONNECTABLE;
    if (is_charging) {
        flags |= PHON_BEACON_FLAG_CHARGING;
    }
    if (phon_tentative_is_pending()) {
        flags |= PHON_BEACON_FLAG_TENTATIVE;
    }
    phon_hal_bt_update_beacon_status(bat_pct, flags);
}

static void notify_smart_anc_state(void)
{
    phon_smart_anc_telem_t t;
    uint8_t pl[PHON_SMART_ANC_TELEM_WIRE_BYTES];
    phon_smart_anc_get_telem(&t);
    phon_wire_wr_le16(&pl[0], t.eff_ff_q14);
    phon_wire_wr_le16(&pl[2], t.eff_fb_q14);
    pl[4] = (uint8_t)t.ambient_lf_db;
    pl[5] = (uint8_t)t.ambient_hf_db;
    pl[6] = t.wind_level_pct;
    pl[7] = t.hood_level_pct;
    phon_wire_wr_le16(&pl[8], t.hum_freq_hz);
    pl[10] = t.hum_prominence_db_x10;
    pl[11] = t.state_flags;
    pl[12] = t.seal_l_pct;
    pl[13] = t.seal_r_pct;
    phon_wire_wr_le16(&pl[14], (uint16_t)t.leak_l_db_x10);
    phon_wire_wr_le16(&pl[16], (uint16_t)t.leak_r_db_x10);
    pl[18] = t.fit_comp_l_db_x10;
    pl[19] = t.fit_comp_r_db_x10;
    phon_wire_wr_le32(&pl[20], t.dma_frames);
    phon_gatt_notify_event((uint8_t)PHON_EVT_SMART_ANC_STATE, pl, sizeof(pl));
}

static void on_head_gesture(phon_gesture_t gesture)
{
    if (gesture == PHON_GESTURE_NONE) { return; }
    (void)phon_cues_play(PHON_CUE_GESTURE_TICK, false);
    uint8_t payload[1] = { (uint8_t)gesture };
    phon_gatt_notify_event((uint8_t)PHON_EVT_GESTURE_DETECTED, payload, 1u);
    phon_log("[APP] Head gesture=%u\n", (unsigned)gesture);
}

static void on_touch_event(phon_touch_evt_t evt)
{
    if (evt == PHON_TOUCH_EVT_SHORT_TAP) {
        (void)phon_cues_play(PHON_CUE_GESTURE_TICK, false);
        phon_hal_bt_media_control(PHON_MEDIA_PLAY_PAUSE);
    } else if (evt == PHON_TOUCH_EVT_LONG_HOLD) {
        (void)phon_cues_play(PHON_CUE_GESTURE_TICK, false);
    }
    phon_log("[APP] Touch evt=%u\n", (unsigned)evt);
}

static void cycle_anc_with_cue(void)
{
    phon_anc_mode_t cur = phon_anc_get_mode();
    phon_anc_mode_t next = PHON_ANC_ON;
    phon_cue_id_t cue = PHON_CUE_ANC_ON;

    if (cur == PHON_ANC_OFF) {
        next = PHON_ANC_ON;
        cue  = PHON_CUE_ANC_ON;
    } else if (cur == PHON_ANC_ON) {
        next = PHON_ANC_TRANSPARENCY;
        cue  = PHON_CUE_ANC_TRANSPARENCY;
    } else if (cur == PHON_ANC_TRANSPARENCY) {
        next = PHON_ANC_ADAPTIVE;
        cue  = PHON_CUE_ANC_ADAPTIVE;
    } else {
        next = PHON_ANC_OFF;
        cue  = PHON_CUE_ANC_OFF;
    }

    phon_anc_depth_t depth = phon_anc_get_depth();
    bool wind = phon_anc_get_wind_noise_cancel();
    if (phon_anc_set_mode(next, depth, wind) == 0) {
        (void)phon_cues_play(cue, false);
        uint8_t evt[3] = {(uint8_t)next, (uint8_t)depth, wind ? 1u : 0u};
        phon_gatt_notify_event((uint8_t)PHON_EVT_ANC_MODE_CHANGED, evt, sizeof(evt));
        notify_smart_anc_state();
        phon_log("[APP] ANC mode=%u\n", (unsigned)next);
    }
}

void phon_app_enter_maskrom_dfu(void)
{
    phon_log("[APP] Jumping to MaskROM USB DFU\n");
    phon_proto_kv_flush_now();
    (void)phon_cues_play(PHON_CUE_DFU_OR_OTA, true);
    phon_hal_pm_reboot_maskrom_dfu();
}

void phon_early_boot(void)
{
    phon_hal_ota_job_init();
    uint32_t keys = phon_bsp_early_rescue_check();
    if (keys == PHON_CHORD_ANC_PLUS_VOLDOWN) {
        (void)phon_ota_force_rollback();
    }
    (void)phon_tentative_early_boot_guard();
}

int phon_app_init(void)
{
    int rc = phon_bsp_init();
    if (rc != 0) {
        return rc;
    }
    phon_led_mgr_init(); /* Enforce PC03 (Red) & PB04 (White) strictly OFF High-Z */

    /* Bring up USB-C CDC + Custom HID FIRST so host rescue console is live immediately */
    (void)phon_usb_console_init();
    phon_usb_console_poll(phon_hal_pm_is_vbus_present());

    /* Fault-isolate upper Audio/ANC, IMU, and BT bring-up so USB-C stays alive on any error */
    int aud_rc = phon_audio_router_init();
    if (aud_rc != 0) {
        phon_log("[APP] audio_router_init warn=%d\n", aud_rc);
    }
    phon_touch_mgr_init(on_touch_event);

    int imu_rc = phon_smart_sleep_init(on_head_gesture);
    if (imu_rc != 0) {
        phon_log("[APP] smart_sleep_init warn=%d\n", imu_rc);
    }

    phon_gatt_router_reset();
    phon_usb_console_set_pnp_save_cb(phon_proto_kv_mark_pnp_dirty);
    phon_proto_restore_saved_device_name();
    phon_proto_restore_saved_pnp_id();
    int bt_rc = phon_bt_audio_mgr_init(phon_gatt_handle_packet, phon_gatt_handle_ota_stream);
    if (bt_rc != 0) {
        phon_log("[APP] bt_audio_mgr_init warn=%d\n", bt_rc);
    } else {
        uint8_t saved_bt_mode = PHON_BT_MODE_CLASSIC_LDAC;
        if (phon_proto_get_saved_bt_mode(&saved_bt_mode) &&
            saved_bt_mode != PHON_BT_MODE_CLASSIC_LDAC) {
            (void)phon_bt_audio_restore_boot_mode(saved_bt_mode);
        }
    }

    g_bat_seeded = false;
    const bool boot_vbus = phon_hal_pm_is_vbus_present();
    g_last_vbus_state = boot_vbus;
    uint16_t init_vbg = 0u;
    for (unsigned s = 0u; s < 4u; ++s) {
        const uint16_t vbg = phon_hal_adc_read_vbg_raw();
        if (vbg != 0u) {
            init_vbg = vbg;
            (void)phon_battery_feed_adc_sample(phon_hal_adc_read_vbat_raw(),
                                              vbg,
                                              boot_vbus,
                                              false);
        }
    }
    if (init_vbg != 0u) {
        g_bat_seeded = true;
        sync_ble_beacon_status();
    }
    phon_adkey_reset();
    g_boot_pwr_held = ((phon_adkey_read_mask() & PHON_KEY_POWER_PLAY) != 0u);

    uint32_t now = phon_hal_uptime_ms();
    g_last_imu_tick_ms   = now;
    g_last_touch_tick_ms = now;
    g_last_led_tick_ms   = now;
    g_last_bat_tick_ms   = now;

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const char *label = (bd != NULL && bd->model_name != NULL) ? bd->model_name : "Phon";
    (void)phon_ecosystem_init();
    if (!phon_ecosystem_findmy_is_burst_active()) {
        phon_led_mgr_trigger_fx(PHON_LED_FX_POWER_ON);
        (void)phon_cues_play(PHON_CUE_POWER_ON, false);
        phon_log("[APP] %s ready (%s)\n", label, (bd != NULL && bd->board_name != NULL) ? bd->board_name : "unknown");
    } else {
        phon_log("[APP] %s silent Find-My wake\n", label);
    }
    return PHON_OK;
}

void phon_app_tick_at(uint32_t now_ms)
{
    phon_hal_wdt_kick();
    phon_gatt_ota_prepare_poll();
    const bool ota_was_busy = (phon_ota_finalize_status() == PHON_ERR_BUSY);
    phon_ota_finalize_poll();
    if (ota_was_busy && phon_ota_finalize_status() == PHON_OK) {
        phon_proto_kv_flush_now();
    }
    (void)phon_tentative_check_timeout(now_ms);

    bool vbus = phon_hal_pm_is_vbus_present();
    const bool vbus_edge = (vbus != g_last_vbus_state);
    if (g_bat_seeded && !vbus_edge) {
        sync_ble_beacon_status();
    }
    phon_smart_sleep_set_vbus_present(vbus);
    phon_usb_console_poll(vbus);

    if (phon_smart_anc_tick(now_ms)) {
        notify_smart_anc_state();
    }

    phon_adkey_event_t key_evt;
    phon_adkey_scan(now_ms, &key_evt);
    if (g_boot_pwr_held) {
        key_evt.short_clicks &= ~(uint32_t)PHON_KEY_POWER_PLAY;
        if ((key_evt.held_mask & PHON_KEY_POWER_PLAY) == 0u) {
            g_boot_pwr_held = false;
        }
        key_evt.power_long_3s = false;
    }

    if (key_evt.power_long_3s) {
        phon_log("[APP] Power 3s hold -> POWER_OFF cue + hard poweroff\n");
        /* Clear visual feedback immediately while user holds Power button */
        phon_hal_led_set_raw(true, false);
        phon_hal_bt_prepare_poweroff();
        (void)phon_cues_play(PHON_CUE_POWER_OFF, true);
        phon_proto_kv_flush_now();
        phon_smart_sleep_hard_poweroff();
        return;
    }
    if (!key_evt.rescue_chord) {
        if ((key_evt.short_clicks & PHON_KEY_ANC) != 0u) {
            cycle_anc_with_cue();
        } else if ((key_evt.short_clicks & PHON_KEY_POWER_PLAY) != 0u) {
            phon_hal_bt_media_control(PHON_MEDIA_PLAY_PAUSE);
        } else if ((key_evt.short_clicks & (PHON_KEY_VOL_UP | PHON_KEY_VOL_DOWN)) != 0u) {
            phon_hal_bt_step_media_volume((key_evt.short_clicks & PHON_KEY_VOL_UP) != 0u);
        } else if ((key_evt.volume_long_presses & (PHON_KEY_VOL_UP | PHON_KEY_VOL_DOWN)) != 0u) {
            phon_hal_bt_media_control((key_evt.volume_long_presses & PHON_KEY_VOL_UP) != 0u
                                     ? PHON_MEDIA_NEXT : PHON_MEDIA_PREVIOUS);
        }
    }

    phon_power_tier_t tier = phon_smart_sleep_get_tier();
    uint32_t imu_iv = (tier == PHON_PWR_LAYFLAT_STANDBY || tier == PHON_PWR_P11_DEEP_SLEEP)
                          ? PHON_IMU_TICK_WOM_WAKE_MS
                          : ((tier == PHON_PWR_LIGHT_IDLE) ? PHON_IMU_TICK_LIGHT_IDLE_MS : PHON_IMU_TICK_ACTIVE_MS);
    if ((now_ms - g_last_imu_tick_ms) >= imu_iv) {
        g_last_imu_tick_ms = now_ms;
        phon_smart_sleep_tick(now_ms);
    }
    tier = phon_smart_sleep_get_tier();
    uint32_t touch_iv = (tier == PHON_PWR_LAYFLAT_STANDBY || tier == PHON_PWR_P11_DEEP_SLEEP)
                            ? PHON_TOUCH_TICK_STANDBY_MS
                            : ((tier == PHON_PWR_LIGHT_IDLE) ? PHON_TOUCH_TICK_LIGHT_IDLE_MS : PHON_TOUCH_TICK_ACTIVE_MS);
    if ((now_ms - g_last_touch_tick_ms) >= touch_iv) {
        g_last_touch_tick_ms = now_ms;
        (void)phon_touch_mgr_tick(now_ms);
    }
    if ((now_ms - g_last_led_tick_ms) >= PHON_LED_TICK_INTERVAL_MS) {
        g_last_led_tick_ms = now_ms;
        phon_led_mgr_tick(now_ms);
    }

    uint32_t bat_iv = g_bat_seeded ? PHON_BATTERY_TICK_INTERVAL_MS : 200u;
    if (vbus_edge || (now_ms - g_last_bat_tick_ms) >= bat_iv) {
        g_last_bat_tick_ms = now_ms;
        g_last_vbus_state  = vbus;
        bool streaming = phon_bt_audio_is_streaming();
        bool in_call   = phon_bt_audio_is_in_call();
        uint16_t vbg   = phon_hal_adc_read_vbg_raw();
        phon_battery_alert_t alert = phon_battery_feed_adc_sample(
            phon_hal_adc_read_vbat_raw(), vbg, vbus, streaming || in_call);
        uint8_t bat_pct = phon_battery_get_percent_1pct(NULL, NULL);
        if (vbg != 0u) {
            g_bat_seeded = true;
            sync_ble_beacon_status();
        }
        bool full = (phon_battery_get_charging_flags() & PHON_BAT_FLAG_FULL_LATCHED) != 0u;
        phon_led_mgr_set_charging(vbus, full, now_ms);
        phon_led_mgr_set_low_battery((bat_pct <= PHON_BAT_CRIT_WARN_5PCT) ? 2u :
                                    ((bat_pct <= PHON_BAT_LOW_WARN_15PCT) ? 1u : 0u));
        if (alert != PHON_BAT_ALERT_NONE) {
            (void)phon_cues_play(PHON_CUE_LOW_BATTERY, false);
        }
        phon_smart_sleep_notify_activity(now_ms, streaming, in_call);
    }
}

void phon_app_tick(void)
{
    phon_app_tick_at(phon_hal_uptime_ms());
}
