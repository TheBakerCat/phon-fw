/*
 * Phon S40 Firmware — Bluetooth Audio Transport Manager
 *
 * Implements zero-reboot runtime mode switching (CLASSIC_LDAC, CLASSIC_AAC_SBC,
 * LE_UNICAST_CIS, AURACAST_BIS), clean Classic <-> CIS/BIS handover, BT/mode
 * audio cues, and tentative OTA bank confirmation after Classic + GATT ready.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/auracast_mgr.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/battery.h"
#include "phon/services/led_mgr.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/smart_sleep.h"
#include "phon/services/usb_console.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_CODEC_ID_LC3_CIS     4u
#define PHON_CODEC_ID_LC3_BIS     5u
#define PHON_CODEC_ID_UAC_PCM     7u
#define PHON_EVT_ID_AUDIO_MODE    0x04u
#define PHON_MODE_SWITCH_QUIET_MS  8000u

extern void phon_auracast_mgr_reset(bool initialized);

typedef struct {
    bool              initialized;
    bool              ota_confirmed;
    volatile bool     streaming;
    volatile bool     in_call;
    volatile bool     uac_active;
    uint8_t           mode;
    volatile uint8_t  codec;
    volatile uint32_t sample_rate_hz;
    volatile uint32_t uac_rate_hz;
    bool              mode_switch_quiet;
    uint32_t          mode_switch_quiet_until_ms;
} phon_bt_core_t;

static phon_bt_core_t g_bt = {
    .mode           = PHON_BT_MODE_CLASSIC_LDAC,
    .codec          = PHON_BT_A2DP_CODEC_LDAC,
    .sample_rate_hz = 96000u
};

static bool phon_bt_in_mode_switch_quiet_window(void)
{
    if (!g_bt.mode_switch_quiet) { return false; }
    if ((int32_t)(phon_hal_uptime_ms() - g_bt.mode_switch_quiet_until_ms) >= 0) {
        g_bt.mode_switch_quiet = false;
        return false;
    }
    return true;
}

static uint8_t phon_bt_bat_pct_cb(void)
{
    return phon_battery_get_percent_1pct(NULL, NULL);
}

static void emit_audio_mode_notify(void)
{
    const uint32_t rate = phon_bt_audio_get_sample_rate_hz();
    uint8_t evt[6] = {
        g_bt.mode, phon_bt_audio_get_active_codec(),
        (uint8_t)(rate & 0xFFu),
        (uint8_t)((rate >> 8u) & 0xFFu),
        (uint8_t)((rate >> 16u) & 0xFFu),
        (uint8_t)((rate >> 24u) & 0xFFu)
    };
    (void)phon_hal_gatt_notify_telemetry(PHON_EVT_ID_AUDIO_MODE, evt, sizeof(evt));
}

static void phon_bt_on_hal_event(phon_bt_event_id_t evt, uint32_t arg)
{
    const bool quiet = phon_bt_in_mode_switch_quiet_window();
    if (evt == PHON_BT_EVT_PAIRING_STARTED) {
        phon_led_mgr_set_pairing(true);
        if (!quiet) {
            (void)phon_cues_play(PHON_CUE_BT_PAIRING, false);
        }
    } else if (evt == PHON_BT_EVT_CONNECTED) {
        phon_led_mgr_set_pairing(false);
        phon_led_mgr_set_connected(true);
        if (!quiet) {
            phon_led_mgr_trigger_fx(PHON_LED_FX_CONNECTED);
            (void)phon_cues_play(PHON_CUE_BT_CONNECTED, false);
        }
    } else if (evt == PHON_BT_EVT_DISCONNECTED) {
        g_bt.streaming = false;
        g_bt.in_call   = false;
        phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), false, false);
        phon_led_mgr_set_pairing(false);
        phon_led_mgr_set_connected(false);
        if (!quiet) {
            phon_led_mgr_trigger_fx(PHON_LED_FX_DISCONNECTED);
            (void)phon_cues_play(PHON_CUE_BT_DISCONNECTED, false);
        }
    } else if (evt == PHON_BT_EVT_A2DP_STREAMING) {
        bool active = (arg != 0u);
        /* Keep explicit LE_UNICAST_CIS mode locked against stray Classic A2DP probes
         * so Android cannot silently kick the headset back to Classic & kill LE adv. */
        if (g_bt.mode == PHON_BT_MODE_LE_UNICAST_CIS) {
            return;
        }
        if (active && g_bt.mode == PHON_BT_MODE_AURACAST_BIS) {
            uint8_t target = (g_bt.codec == PHON_BT_A2DP_CODEC_AAC || g_bt.codec == PHON_BT_A2DP_CODEC_SBC)
                           ? PHON_BT_MODE_CLASSIC_AAC_SBC : PHON_BT_MODE_CLASSIC_LDAC;
            (void)phon_bt_audio_set_mode(target);
        }
        g_bt.streaming = active;
        phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), active, g_bt.in_call);
    } else if (evt == PHON_BT_EVT_HFP_AUDIO) {
        bool call_on = (arg != 0u);
        g_bt.in_call = call_on;
        phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), g_bt.streaming, call_on);
        if (call_on) {
            uint8_t st = phon_bt_auracast_get_state(NULL);
            if (st == PHON_AURA_STATE_BIG_SYNCED || st == PHON_AURA_STATE_PA_SYNCED) {
                (void)phon_bt_auracast_stop(true);
            }
        } else {
            (void)phon_bt_auracast_recover_after_call();
        }
    } else if (evt == PHON_BT_EVT_READY) {
        g_bt.ota_confirmed = phon_tentative_confirm_running_bank() == PHON_OK;
        phon_log("[BT] Classic and GATT ready bank_ok=%u\n", (unsigned)g_bt.ota_confirmed);
    } else if (evt == PHON_BT_EVT_A2DP_FORMAT) {
        const uint32_t rate = arg & 0xffffffu;
        const uint8_t codec = (uint8_t)(arg >> 24u);
        if (rate >= 8000u && rate <= 192000u &&
            (g_bt.codec != codec || g_bt.sample_rate_hz != rate)) {
            g_bt.codec          = codec;
            g_bt.sample_rate_hz = rate;
            emit_audio_mode_notify();
        }
    }
}

void phon_bt_lea_on_unicast_event(uint8_t unicast_evt, uint32_t sample_rate_hz, uint8_t channels)
{
    (void)channels;
    if (unicast_evt == PHON_LEA_UNICAST_EVT_STREAM_START) {
        uint32_t rate = (sample_rate_hz >= 8000u && sample_rate_hz <= 96000u) ? sample_rate_hz : 48000u;
        if (g_bt.mode != PHON_BT_MODE_LE_UNICAST_CIS) {
            if (g_bt.mode == PHON_BT_MODE_AURACAST_BIS) { (void)phon_bt_auracast_stop(false); }
            else { phon_hal_bt_pause_a2dp(); }
            g_bt.mode           = PHON_BT_MODE_LE_UNICAST_CIS;
            g_bt.codec          = PHON_CODEC_ID_LC3_CIS;
            g_bt.sample_rate_hz = rate;
            (void)phon_audio_router_open_stream(PHON_STREAM_LE_CIS, rate, 24u);
            emit_audio_mode_notify();
        } else if (g_bt.sample_rate_hz != rate) {
            g_bt.sample_rate_hz = rate;
            emit_audio_mode_notify();
        }
        g_bt.streaming = true;
        phon_led_mgr_set_pairing(false);
        phon_led_mgr_set_connected(true);
        phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), true, g_bt.in_call);
    } else if (unicast_evt == PHON_LEA_UNICAST_EVT_STREAM_STOP) {
        if (g_bt.mode == PHON_BT_MODE_LE_UNICAST_CIS) {
            g_bt.streaming = false;
            phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), false, g_bt.in_call);
        }
    } else if (unicast_evt == PHON_LEA_UNICAST_EVT_ACL_CONNECTED) {
        const bool quiet = phon_bt_in_mode_switch_quiet_window();
        phon_led_mgr_set_pairing(false);
        phon_led_mgr_set_connected(true);
        if (!quiet) {
            phon_led_mgr_trigger_fx(PHON_LED_FX_CONNECTED);
            (void)phon_cues_play(PHON_CUE_BT_CONNECTED, false);
        }
    } else if (unicast_evt == PHON_LEA_UNICAST_EVT_ACL_DISCONNECTED) {
        if (g_bt.mode == PHON_BT_MODE_LE_UNICAST_CIS) {
            const bool quiet = phon_bt_in_mode_switch_quiet_window();
            g_bt.streaming = false;
            phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), false, g_bt.in_call);
            phon_led_mgr_set_pairing(false);
            phon_led_mgr_set_connected(false);
            if (!quiet) {
                phon_led_mgr_trigger_fx(PHON_LED_FX_DISCONNECTED);
                (void)phon_cues_play(PHON_CUE_BT_DISCONNECTED, false);
            }
        }
    }
}

int phon_bt_audio_mgr_init(phon_hal_gatt_cmd_cb_t gatt_cmd_cb, phon_hal_gatt_ota_cb_t gatt_ota_cb)
{
    g_bt.initialized    = false;
    g_bt.ota_confirmed  = false;
    g_bt.streaming      = false;
    g_bt.in_call        = false;
    g_bt.uac_active     = false;
    g_bt.mode           = PHON_BT_MODE_CLASSIC_LDAC;
    g_bt.codec          = PHON_BT_A2DP_CODEC_LDAC;
    g_bt.sample_rate_hz = 96000u;
    g_bt.uac_rate_hz               = 0u;
    g_bt.mode_switch_quiet         = false;
    g_bt.mode_switch_quiet_until_ms = 0u;
    phon_auracast_mgr_reset(false);

    phon_battery_init();
    int rc = phon_hal_bt_init(phon_bt_on_hal_event, gatt_cmd_cb, gatt_ota_cb, phon_bt_bat_pct_cb);
    if (rc != 0) { return rc; }

    (void)phon_hal_bt_set_ldac_enabled(true);
    /* Keep LE Audio CIS disarmed at boot so Classic A2DP / AVRCP stays isolated;
     * user enables CIS explicitly via GATT 0x03 mode=2 (LE_UNICAST_CIS). */
    (void)phon_hal_bt_set_lea_cis_enabled(false);
    (void)phon_audio_router_open_stream(PHON_STREAM_A2DP, 96000u, 24u);

    g_bt.initialized = true;
    phon_auracast_mgr_reset(true);
    return PHON_OK;
}

int phon_bt_audio_restore_boot_mode(uint8_t mode)
{
    if (mode > PHON_BT_MODE_AURACAST_BIS) { return PHON_ERR_ARG; }
    if (mode == PHON_BT_MODE_CLASSIC_LDAC) {
        (void)phon_hal_bt_set_ldac_enabled(true);
        (void)phon_hal_bt_set_lea_cis_enabled(false);
        g_bt.codec          = PHON_BT_A2DP_CODEC_LDAC;
        g_bt.sample_rate_hz = 96000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_A2DP, 96000u, 24u);
    } else if (mode == PHON_BT_MODE_CLASSIC_AAC_SBC) {
        (void)phon_hal_bt_set_ldac_enabled(false);
        (void)phon_hal_bt_set_lea_cis_enabled(false);
        g_bt.codec          = PHON_BT_A2DP_CODEC_AAC;
        g_bt.sample_rate_hz = 48000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_A2DP, 48000u, 24u);
    } else if (mode == PHON_BT_MODE_LE_UNICAST_CIS) {
        (void)phon_hal_bt_set_lea_cis_enabled(true);
        g_bt.codec          = PHON_CODEC_ID_LC3_CIS;
        g_bt.sample_rate_hz = 48000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_LE_CIS, 48000u, 24u);
    } else {
        (void)phon_hal_bt_set_lea_cis_enabled(false);
        g_bt.codec          = PHON_CODEC_ID_LC3_BIS;
        g_bt.sample_rate_hz = 48000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_AURACAST_BIS, 48000u, 24u);
    }
    g_bt.mode = mode;
    return PHON_OK;
}

int phon_bt_audio_set_mode(uint8_t mode)
{
    if (mode > PHON_BT_MODE_AURACAST_BIS) { return PHON_ERR_ARG; }
    uint8_t prev = g_bt.mode;
    if (mode == prev) {
        emit_audio_mode_notify();
        return PHON_OK;
    }
    /* Suppress noisy intermediate DISCONNECTED / PAIRING / per-host CONNECTED chimes & LED
     * flashes during transport handover so switching modes produces one clean audio cue. */
    g_bt.mode_switch_quiet = true;
    g_bt.mode_switch_quiet_until_ms = phon_hal_uptime_ms() + PHON_MODE_SWITCH_QUIET_MS;

    const bool leaving_lea = (prev == PHON_BT_MODE_LE_UNICAST_CIS && mode != PHON_BT_MODE_LE_UNICAST_CIS);
    if (prev == PHON_BT_MODE_AURACAST_BIS && mode != PHON_BT_MODE_AURACAST_BIS) {
        (void)phon_bt_auracast_stop(false);
    }
    if (leaving_lea) {
        (void)phon_hal_bt_set_lea_cis_enabled(false);
        g_bt.streaming = false;
    }

    if (mode == PHON_BT_MODE_CLASSIC_LDAC) {
        (void)phon_hal_bt_set_ldac_enabled(true);
        if (!leaving_lea) { (void)phon_hal_bt_set_lea_cis_enabled(false); }
        if (leaving_lea) { phon_hal_bt_reconnect_last_classic(); }
        g_bt.codec          = PHON_BT_A2DP_CODEC_LDAC;
        g_bt.sample_rate_hz = 96000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_A2DP, 96000u, 24u);
        (void)phon_cues_play(PHON_CUE_MODE_LDAC, false);
    } else if (mode == PHON_BT_MODE_CLASSIC_AAC_SBC) {
        (void)phon_hal_bt_set_ldac_enabled(false);
        if (!leaving_lea) { (void)phon_hal_bt_set_lea_cis_enabled(false); }
        if (leaving_lea) { phon_hal_bt_reconnect_last_classic(); }
        g_bt.codec          = PHON_BT_A2DP_CODEC_AAC;
        g_bt.sample_rate_hz = 48000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_A2DP, 48000u, 24u);
        (void)phon_cues_play(PHON_CUE_MODE_LDAC, false);
    } else if (mode == PHON_BT_MODE_LE_UNICAST_CIS) {
        phon_hal_bt_disconnect_classic_all();
        (void)phon_hal_bt_set_lea_cis_enabled(true);
        g_bt.codec          = PHON_CODEC_ID_LC3_CIS;
        g_bt.sample_rate_hz = 48000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_LE_CIS, 48000u, 24u);
        (void)phon_cues_play(PHON_CUE_MODE_LE_AUDIO, false);
    } else {
        phon_hal_bt_pause_a2dp();
        if (!leaving_lea) { (void)phon_hal_bt_set_lea_cis_enabled(false); }
        g_bt.codec          = PHON_CODEC_ID_LC3_BIS;
        g_bt.sample_rate_hz = 48000u;
        (void)phon_audio_router_open_stream(PHON_STREAM_AURACAST_BIS, 48000u, 24u);
        (void)phon_cues_play(PHON_CUE_MODE_AURACAST, false);
    }

    g_bt.mode = mode;
    phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), g_bt.streaming, g_bt.in_call);
    emit_audio_mode_notify();
    return PHON_OK;
}

uint8_t phon_bt_audio_get_mode(void)           { return g_bt.mode; }
uint8_t phon_bt_audio_get_active_codec(void)   { return g_bt.uac_active ? PHON_CODEC_ID_UAC_PCM : g_bt.codec; }
uint32_t phon_bt_audio_get_sample_rate_hz(void){ return g_bt.uac_active ? g_bt.uac_rate_hz : g_bt.sample_rate_hz; }
bool phon_bt_audio_is_ota_confirmed(void)      { return g_bt.ota_confirmed; }
bool phon_bt_audio_is_in_call(void)            { return g_bt.in_call; }
bool phon_bt_audio_is_streaming(void)
{
    return g_bt.uac_active || g_bt.streaming || (phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_BIG_SYNCED);
}
void phon_bt_audio_set_streaming(bool streaming) { g_bt.streaming = streaming; }
void phon_bt_audio_set_uac_active(bool active, uint32_t sample_rate_hz)
{
    g_bt.uac_active = active;
    g_bt.uac_rate_hz = (active && sample_rate_hz >= 8000u) ? sample_rate_hz : 48000u;
    phon_smart_sleep_notify_activity(phon_hal_uptime_ms(), phon_bt_audio_is_streaming(), g_bt.in_call);
    emit_audio_mode_notify();
}
