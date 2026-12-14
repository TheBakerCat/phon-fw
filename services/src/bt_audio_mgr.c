/*
 * Phon S40 Firmware — Bluetooth Audio Transport Manager
 *
 * Implements zero-reboot runtime mode switching (CLASSIC_LDAC, CLASSIC_AAC_SBC,
 * LE_UNICAST_CIS, AURACAST_BIS), clean Classic <-> CIS/BIS handover, BT/mode
 * audio cues, and tentative OTA bank confirmation after Classic + GATT ready.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/services/auracast_mgr.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/battery.h"
#include "s40/services/led_mgr.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_sleep.h"
#include "s40/services/usb_console.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

#define PHON_CODEC_ID_LC3_CIS     4u
#define PHON_CODEC_ID_LC3_BIS     5u
#define PHON_CODEC_ID_UAC_PCM     7u
#define PHON_EVT_ID_AUDIO_MODE    0x04u
#define S40_MODE_SWITCH_QUIET_MS  8000u

extern void s40_auracast_mgr_reset(bool initialized);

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
} s40_bt_core_t;

static s40_bt_core_t g_bt = {
    .mode           = S40_BT_MODE_CLASSIC_LDAC,
    .codec          = S40_BT_A2DP_CODEC_LDAC,
    .sample_rate_hz = 96000u
};

static bool s40_bt_in_mode_switch_quiet_window(void)
{
    if (!g_bt.mode_switch_quiet) { return false; }
    if ((int32_t)(s40_hal_uptime_ms() - g_bt.mode_switch_quiet_until_ms) >= 0) {
        g_bt.mode_switch_quiet = false;
        return false;
    }
    return true;
}

static uint8_t s40_bt_bat_pct_cb(void)
{
    return s40_battery_get_percent_1pct(NULL, NULL);
}

static void emit_audio_mode_notify(void)
{
    const uint32_t rate = s40_bt_audio_get_sample_rate_hz();
    uint8_t evt[6] = {
        g_bt.mode, s40_bt_audio_get_active_codec(),
        (uint8_t)(rate & 0xFFu),
        (uint8_t)((rate >> 8u) & 0xFFu),
        (uint8_t)((rate >> 16u) & 0xFFu),
        (uint8_t)((rate >> 24u) & 0xFFu)
    };
    (void)s40_hal_gatt_notify_telemetry(PHON_EVT_ID_AUDIO_MODE, evt, sizeof(evt));
}

static void s40_bt_on_hal_event(s40_bt_event_id_t evt, uint32_t arg)
{
    const bool quiet = s40_bt_in_mode_switch_quiet_window();
    if (evt == S40_BT_EVT_PAIRING_STARTED) {
        s40_led_mgr_set_pairing(true);
        if (!quiet) {
            (void)s40_cues_play(S40_CUE_BT_PAIRING, false);
        }
    } else if (evt == S40_BT_EVT_CONNECTED) {
        s40_led_mgr_set_pairing(false);
        s40_led_mgr_set_connected(true);
        if (!quiet) {
            s40_led_mgr_trigger_fx(S40_LED_FX_CONNECTED);
            (void)s40_cues_play(S40_CUE_BT_CONNECTED, false);
        }
    } else if (evt == S40_BT_EVT_DISCONNECTED) {
        g_bt.streaming = false;
        g_bt.in_call   = false;
        s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), false, false);
        s40_led_mgr_set_pairing(false);
        s40_led_mgr_set_connected(false);
        if (!quiet) {
            s40_led_mgr_trigger_fx(S40_LED_FX_DISCONNECTED);
            (void)s40_cues_play(S40_CUE_BT_DISCONNECTED, false);
        }
    } else if (evt == S40_BT_EVT_A2DP_STREAMING) {
        bool active = (arg != 0u);
        /* Keep explicit LE_UNICAST_CIS mode locked against stray Classic A2DP probes
         * so Android cannot silently kick the headset back to Classic & kill LE adv. */
        if (g_bt.mode == S40_BT_MODE_LE_UNICAST_CIS) {
            return;
        }
        if (active && g_bt.mode == S40_BT_MODE_AURACAST_BIS) {
            uint8_t target = (g_bt.codec == S40_BT_A2DP_CODEC_AAC || g_bt.codec == S40_BT_A2DP_CODEC_SBC)
                           ? S40_BT_MODE_CLASSIC_AAC_SBC : S40_BT_MODE_CLASSIC_LDAC;
            (void)s40_bt_audio_set_mode(target);
        }
        g_bt.streaming = active;
        s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), active, g_bt.in_call);
    } else if (evt == S40_BT_EVT_HFP_AUDIO) {
        bool call_on = (arg != 0u);
        g_bt.in_call = call_on;
        s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), g_bt.streaming, call_on);
        if (call_on) {
            uint8_t st = s40_bt_auracast_get_state(NULL);
            if (st == S40_AURA_STATE_BIG_SYNCED || st == S40_AURA_STATE_PA_SYNCED) {
                (void)s40_bt_auracast_stop(true);
            }
        } else {
            (void)s40_bt_auracast_recover_after_call();
        }
    } else if (evt == S40_BT_EVT_READY) {
        g_bt.ota_confirmed = s40_tentative_confirm_running_bank() == S40_OK;
        s40_log("[BT] Classic and GATT ready bank_ok=%u\n", (unsigned)g_bt.ota_confirmed);
    } else if (evt == S40_BT_EVT_A2DP_FORMAT) {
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

void s40_bt_lea_on_unicast_event(uint8_t unicast_evt, uint32_t sample_rate_hz, uint8_t channels)
{
    (void)channels;
    if (unicast_evt == S40_LEA_UNICAST_EVT_STREAM_START) {
        uint32_t rate = (sample_rate_hz >= 8000u && sample_rate_hz <= 96000u) ? sample_rate_hz : 48000u;
        if (g_bt.mode != S40_BT_MODE_LE_UNICAST_CIS) {
            if (g_bt.mode == S40_BT_MODE_AURACAST_BIS) { (void)s40_bt_auracast_stop(false); }
            else { s40_hal_bt_pause_a2dp(); }
            g_bt.mode           = S40_BT_MODE_LE_UNICAST_CIS;
            g_bt.codec          = PHON_CODEC_ID_LC3_CIS;
            g_bt.sample_rate_hz = rate;
            (void)s40_audio_router_open_stream(S40_STREAM_LE_CIS, rate, 24u);
            emit_audio_mode_notify();
        } else if (g_bt.sample_rate_hz != rate) {
            g_bt.sample_rate_hz = rate;
            emit_audio_mode_notify();
        }
        g_bt.streaming = true;
        s40_led_mgr_set_pairing(false);
        s40_led_mgr_set_connected(true);
        s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), true, g_bt.in_call);
    } else if (unicast_evt == S40_LEA_UNICAST_EVT_STREAM_STOP) {
        if (g_bt.mode == S40_BT_MODE_LE_UNICAST_CIS) {
            g_bt.streaming = false;
            s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), false, g_bt.in_call);
        }
    } else if (unicast_evt == S40_LEA_UNICAST_EVT_ACL_CONNECTED) {
        const bool quiet = s40_bt_in_mode_switch_quiet_window();
        s40_led_mgr_set_pairing(false);
        s40_led_mgr_set_connected(true);
        if (!quiet) {
            s40_led_mgr_trigger_fx(S40_LED_FX_CONNECTED);
            (void)s40_cues_play(S40_CUE_BT_CONNECTED, false);
        }
    } else if (unicast_evt == S40_LEA_UNICAST_EVT_ACL_DISCONNECTED) {
        if (g_bt.mode == S40_BT_MODE_LE_UNICAST_CIS) {
            const bool quiet = s40_bt_in_mode_switch_quiet_window();
            g_bt.streaming = false;
            s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), false, g_bt.in_call);
            s40_led_mgr_set_pairing(false);
            s40_led_mgr_set_connected(false);
            if (!quiet) {
                s40_led_mgr_trigger_fx(S40_LED_FX_DISCONNECTED);
                (void)s40_cues_play(S40_CUE_BT_DISCONNECTED, false);
            }
        }
    }
}

int s40_bt_audio_mgr_init(s40_hal_gatt_cmd_cb_t gatt_cmd_cb, s40_hal_gatt_ota_cb_t gatt_ota_cb)
{
    g_bt.initialized    = false;
    g_bt.ota_confirmed  = false;
    g_bt.streaming      = false;
    g_bt.in_call        = false;
    g_bt.uac_active     = false;
    g_bt.mode           = S40_BT_MODE_CLASSIC_LDAC;
    g_bt.codec          = S40_BT_A2DP_CODEC_LDAC;
    g_bt.sample_rate_hz = 96000u;
    g_bt.uac_rate_hz               = 0u;
    g_bt.mode_switch_quiet         = false;
    g_bt.mode_switch_quiet_until_ms = 0u;
    s40_auracast_mgr_reset(false);

    s40_battery_init();
    int rc = s40_hal_bt_init(s40_bt_on_hal_event, gatt_cmd_cb, gatt_ota_cb, s40_bt_bat_pct_cb);
    if (rc != 0) { return rc; }

    (void)s40_hal_bt_set_ldac_enabled(true);
    /* Keep LE Audio CIS disarmed at boot so Classic A2DP / AVRCP stays isolated;
     * user enables CIS explicitly via GATT 0x03 mode=2 (LE_UNICAST_CIS). */
    (void)s40_hal_bt_set_lea_cis_enabled(false);
    (void)s40_audio_router_open_stream(S40_STREAM_A2DP, 96000u, 24u);

    g_bt.initialized = true;
    s40_auracast_mgr_reset(true);
    return S40_OK;
}

int s40_bt_audio_restore_boot_mode(uint8_t mode)
{
    if (mode > S40_BT_MODE_AURACAST_BIS) { return S40_ERR_ARG; }
    if (mode == S40_BT_MODE_CLASSIC_LDAC) {
        (void)s40_hal_bt_set_ldac_enabled(true);
        (void)s40_hal_bt_set_lea_cis_enabled(false);
        g_bt.codec          = S40_BT_A2DP_CODEC_LDAC;
        g_bt.sample_rate_hz = 96000u;
        (void)s40_audio_router_open_stream(S40_STREAM_A2DP, 96000u, 24u);
    } else if (mode == S40_BT_MODE_CLASSIC_AAC_SBC) {
        (void)s40_hal_bt_set_ldac_enabled(false);
        (void)s40_hal_bt_set_lea_cis_enabled(false);
        g_bt.codec          = S40_BT_A2DP_CODEC_AAC;
        g_bt.sample_rate_hz = 48000u;
        (void)s40_audio_router_open_stream(S40_STREAM_A2DP, 48000u, 24u);
    } else if (mode == S40_BT_MODE_LE_UNICAST_CIS) {
        (void)s40_hal_bt_set_lea_cis_enabled(true);
        g_bt.codec          = PHON_CODEC_ID_LC3_CIS;
        g_bt.sample_rate_hz = 48000u;
        (void)s40_audio_router_open_stream(S40_STREAM_LE_CIS, 48000u, 24u);
    } else {
        (void)s40_hal_bt_set_lea_cis_enabled(false);
        g_bt.codec          = PHON_CODEC_ID_LC3_BIS;
        g_bt.sample_rate_hz = 48000u;
        (void)s40_audio_router_open_stream(S40_STREAM_AURACAST_BIS, 48000u, 24u);
    }
    g_bt.mode = mode;
    return S40_OK;
}

int s40_bt_audio_set_mode(uint8_t mode)
{
    if (mode > S40_BT_MODE_AURACAST_BIS) { return S40_ERR_ARG; }
    uint8_t prev = g_bt.mode;
    if (mode == prev) {
        emit_audio_mode_notify();
        return S40_OK;
    }
    /* Suppress noisy intermediate DISCONNECTED / PAIRING / per-host CONNECTED chimes & LED
     * flashes during transport handover so switching modes produces one clean audio cue. */
    g_bt.mode_switch_quiet = true;
    g_bt.mode_switch_quiet_until_ms = s40_hal_uptime_ms() + S40_MODE_SWITCH_QUIET_MS;

    const bool leaving_lea = (prev == S40_BT_MODE_LE_UNICAST_CIS && mode != S40_BT_MODE_LE_UNICAST_CIS);
    if (prev == S40_BT_MODE_AURACAST_BIS && mode != S40_BT_MODE_AURACAST_BIS) {
        (void)s40_bt_auracast_stop(false);
    }
    if (leaving_lea) {
        (void)s40_hal_bt_set_lea_cis_enabled(false);
        g_bt.streaming = false;
    }

    if (mode == S40_BT_MODE_CLASSIC_LDAC) {
        (void)s40_hal_bt_set_ldac_enabled(true);
        if (!leaving_lea) { (void)s40_hal_bt_set_lea_cis_enabled(false); }
        if (leaving_lea) { s40_hal_bt_reconnect_last_classic(); }
        g_bt.codec          = S40_BT_A2DP_CODEC_LDAC;
        g_bt.sample_rate_hz = 96000u;
        (void)s40_audio_router_open_stream(S40_STREAM_A2DP, 96000u, 24u);
        (void)s40_cues_play(S40_CUE_MODE_LDAC, false);
    } else if (mode == S40_BT_MODE_CLASSIC_AAC_SBC) {
        (void)s40_hal_bt_set_ldac_enabled(false);
        if (!leaving_lea) { (void)s40_hal_bt_set_lea_cis_enabled(false); }
        if (leaving_lea) { s40_hal_bt_reconnect_last_classic(); }
        g_bt.codec          = S40_BT_A2DP_CODEC_AAC;
        g_bt.sample_rate_hz = 48000u;
        (void)s40_audio_router_open_stream(S40_STREAM_A2DP, 48000u, 24u);
        (void)s40_cues_play(S40_CUE_MODE_LDAC, false);
    } else if (mode == S40_BT_MODE_LE_UNICAST_CIS) {
        s40_hal_bt_disconnect_classic_all();
        (void)s40_hal_bt_set_lea_cis_enabled(true);
        g_bt.codec          = PHON_CODEC_ID_LC3_CIS;
        g_bt.sample_rate_hz = 48000u;
        (void)s40_audio_router_open_stream(S40_STREAM_LE_CIS, 48000u, 24u);
        (void)s40_cues_play(S40_CUE_MODE_LE_AUDIO, false);
    } else {
        s40_hal_bt_pause_a2dp();
        if (!leaving_lea) { (void)s40_hal_bt_set_lea_cis_enabled(false); }
        g_bt.codec          = PHON_CODEC_ID_LC3_BIS;
        g_bt.sample_rate_hz = 48000u;
        (void)s40_audio_router_open_stream(S40_STREAM_AURACAST_BIS, 48000u, 24u);
        (void)s40_cues_play(S40_CUE_MODE_AURACAST, false);
    }

    g_bt.mode = mode;
    s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), g_bt.streaming, g_bt.in_call);
    emit_audio_mode_notify();
    return S40_OK;
}

uint8_t s40_bt_audio_get_mode(void)           { return g_bt.mode; }
uint8_t s40_bt_audio_get_active_codec(void)   { return g_bt.uac_active ? PHON_CODEC_ID_UAC_PCM : g_bt.codec; }
uint32_t s40_bt_audio_get_sample_rate_hz(void){ return g_bt.uac_active ? g_bt.uac_rate_hz : g_bt.sample_rate_hz; }
bool s40_bt_audio_is_ota_confirmed(void)      { return g_bt.ota_confirmed; }
bool s40_bt_audio_is_in_call(void)            { return g_bt.in_call; }
bool s40_bt_audio_is_streaming(void)
{
    return g_bt.uac_active || g_bt.streaming || (s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_BIG_SYNCED);
}
void s40_bt_audio_set_streaming(bool streaming) { g_bt.streaming = streaming; }
void s40_bt_audio_set_uac_active(bool active, uint32_t sample_rate_hz)
{
    g_bt.uac_active = active;
    g_bt.uac_rate_hz = (active && sample_rate_hz >= 8000u) ? sample_rate_hz : 48000u;
    s40_smart_sleep_notify_activity(s40_hal_uptime_ms(), s40_bt_audio_is_streaming(), g_bt.in_call);
    emit_audio_mode_notify();
}
