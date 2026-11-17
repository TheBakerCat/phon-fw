/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Module: Bluetooth 5.4 LE Audio Unicast (2-CIS) & Auracast Broadcast Sink
 *         (2-BIS + BASS 0x184F Scan Delegator) Controller
 *         (s40_le_audio_auracast.c)
 *
 * Implements single-SoC stereo over-ear headphone LE Audio & Auracast:
 *   1. Stereo 2-CIS Unicast Sink (UNICAST_SINK_CIS_NUMS = 2, Audio_Channel_Allocation
 *      = FL | FR, LC3 16_2..48_6 at 7.5/10 ms, plus bidirectional 32 kHz CIS call).
 *   2. Stereo 2-BIS Auracast Broadcast Sink (AURACAST_SINK_BIS_NUMS = 2,
 *      AURACAST_SINK_API_VERSION = 20260408) with 16-byte AES-CCM Broadcast_Code.
 *   3. Full coexistence between standard Bluetooth SIG BASS (0x184F Scan Delegator
 *      for Android 14+ Broadcast Assistant) and Custom GATT S40_OP_AURACAST_CONTROL
 *      (for iOS, macOS, Windows, Linux, and WebBluetooth companion apps).
 *   4. Automatic Auracast BIG preemption & recovery across incoming voice calls.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_gatt_proto.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__has_include)
#if __has_include("s40/s40_ota_rescue.h")
#include "s40/s40_ota_rescue.h"
#define S40_LEA_HAS_OTA_H 1
#endif
#endif

#ifndef S40_LEA_HAS_OTA_H
extern void s40_log(const char *fmt, ...);
#endif

/* ==========================================================================
 * Single-SoC Stereo Over-Ear Constants & BASS 0x184F Definitions
 * ========================================================================== */
#define S40_UNICAST_SINK_CIS_NUMS           2U      /* FL (0x01) + FR (0x02) */
#define S40_AURACAST_SINK_BIS_NUMS          2U      /* Stereo 2-BIS subevents */
#define S40_BROADCAST_ID_MAX                0x00FFFFFFUL /* 24-bit BT SIG ID */
#define S40_AURACAST_MAX_DISCOVERED         8U
#define S40_JL_AURACAST_API_VER             20260408UL

/* BASS Server Events (matching SDK interface/btstack/le/auracast_sink_api.h) */
#define S40_BASS_EVT_SCAN_STOPPED           0x00U
#define S40_BASS_EVT_SCAN_STARTED           0x01U
#define S40_BASS_EVT_SOURCE_ADDED           0x02U
#define S40_BASS_EVT_SOURCE_MODIFIED        0x03U
#define S40_BASS_EVT_SOURCE_DELETED         0x04U
#define S40_BASS_EVT_BROADCAST_CODE         0x05U

/* BASS PA Sync & Encryption State Values */
#define S40_BASS_PA_NOT_SYNCED              0x00U
#define S40_BASS_PA_SYNCED                  0x02U
#define S40_BASS_ENC_NOT_ENCRYPTED          0x00U
#define S40_BASS_ENC_CODE_REQUIRED          0x01U
#define S40_BASS_ENC_DECRYPTING             0x02U
#define S40_BASS_BIS_SYNC_STEREO_MASK       0x00000003UL /* BIS index 1 (FL) | 2 (FR) */

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
/* Target br50 le_audio_profile.a symbols (auracast_sink_api.h) */
typedef struct {
    uint8_t  source_mac_addr[6];
    uint8_t  broadcast_name[33];
    uint8_t  Address_Type;
    uint8_t  Advertising_SID;
    uint8_t  feature;
    uint16_t con_handle;
    uint32_t broadcast_id;
    int16_t  sdu_period;
    int16_t  frame_len;
    uint8_t  enc;
    int      sample_rate;
    int      bit_rate;
    uint8_t  frame_duration;
    uint8_t  BIG_Handle;
    uint8_t  Num_BIS;
    uint8_t  BIS[8];
    uint8_t  BIS_CODEC_TRACK[8];
    uint8_t  BIS_id;
    uint16_t Connection_Handle[2];
    uint32_t presentation_delay_us;
    uint8_t  bn;
    uint8_t  broadcast_code[16];
    uint16_t adv_data_len;
} s40_jl_auracast_source_info_t;

typedef struct {
    uint32_t broadcast_id;
    uint8_t  address[6];
    uint8_t  source_id;
    uint8_t  sid;
    uint32_t bis_sync_state;
    uint8_t  pa_sync;
} s40_jl_bass_add_source_t;

typedef void (*s40_jl_auracast_evt_cb_t)(uint16_t event, uint8_t *packet, uint16_t length);
typedef int  (*s40_jl_bass_evt_cb_t)(uint8_t event, uint8_t *packet, uint16_t size);

extern int  auracast_sink_init(uint32_t version);
extern int  auracast_sink_scan_start(void);
extern int  auracast_sink_scan_stop(void);
extern int  auracast_sink_big_sync_create(s40_jl_auracast_source_info_t *param);
extern int  auracast_sink_big_sync_terminate(void);
extern void auracast_sink_set_broadcast_code(uint8_t *key);
extern void auracast_sink_event_callback_register(s40_jl_auracast_evt_cb_t callback);
extern void le_audio_bass_event_callback_register(s40_jl_bass_evt_cb_t callback);
extern void app_le_audio_bass_notify_pa_sync_state(uint8_t pa_sync_state,
                                                   uint8_t big_encryption,
                                                   uint32_t bis_sync_state);
#endif /* CONFIG_CPU_BR50 && !S40_HOST_TEST */

/* ==========================================================================
 * Internal LE Audio & Auracast Controller Context
 * ========================================================================== */
typedef struct {
    bool                        initialized;
    bool                        cis_enabled;
    bool                        cis_streaming;
    bool                        scanning;
    bool                        encrypted;
    bool                        has_broadcast_code;
    bool                        recover_pending;
    s40_auracast_state_t        state;
    uint32_t                    active_broadcast_id;
    uint8_t                     broadcast_code[16];
    uint32_t                    recover_broadcast_id;
    bool                        recover_encrypted;
    uint8_t                     recover_code[16];
    uint8_t                     bass_pa_sync_state;
    uint8_t                     bass_enc_state;
    uint32_t                    bass_bis_sync_mask;
    uint8_t                     discovered_count;
    s40_auracast_source_entry_t discovered[S40_AURACAST_MAX_DISCOVERED];
} s40_lea_ctx_t;

static s40_lea_ctx_t g_lea;

static void s40_auracast_emit_state_notify(void)
{
    uint8_t payload[7];
    payload[0] = (uint8_t)g_lea.state;
    payload[1] = (uint8_t)(g_lea.active_broadcast_id & 0xFFU);
    payload[2] = (uint8_t)((g_lea.active_broadcast_id >> 8U) & 0xFFU);
    payload[3] = (uint8_t)((g_lea.active_broadcast_id >> 16U) & 0xFFU);
    payload[4] = (uint8_t)((g_lea.active_broadcast_id >> 24U) & 0xFFU);
    payload[5] = g_lea.encrypted ? 1U : 0U;
    payload[6] = g_lea.bass_enc_state;

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    app_le_audio_bass_notify_pa_sync_state(g_lea.bass_pa_sync_state,
                                           g_lea.bass_enc_state,
                                           g_lea.bass_bis_sync_mask);
#endif

    s40_gatt_notify_gesture_or_state((uint8_t)S40_EVT_AURACAST_STATE,
                                     payload, sizeof(payload));
}

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
static void s40_jl_auracast_sink_event_cb(uint16_t event, uint8_t *packet, uint16_t length)
{
    (void)length;
    /* Event 0: AURACAST_SINK_SOURCE_INFO_REPORT_EVENT */
    if (event == 0U && packet != NULL) {
        const s40_jl_auracast_source_info_t *info =
            (const s40_jl_auracast_source_info_t *)(const void *)packet;
        s40_auracast_inject_discovered_source(info->broadcast_id & S40_BROADCAST_ID_MAX,
                                              -55,
                                              info->enc != 0U,
                                              (const char *)info->broadcast_name);
    } else if (event == 2U) {
        /* AURACAST_SINK_BIG_SYNC_CREATE_EVENT */
        g_lea.state              = S40_AURACAST_STATE_BIG_SYNCED;
        g_lea.bass_pa_sync_state = S40_BASS_PA_SYNCED;
        g_lea.bass_bis_sync_mask = S40_BASS_BIS_SYNC_STEREO_MASK;
        s40_auracast_emit_state_notify();
    } else if (event == 3U || event == 4U) {
        /* BIG_SYNC_TERMINATE / BIG_SYNC_LOST */
        g_lea.state              = S40_AURACAST_STATE_IDLE;
        g_lea.bass_pa_sync_state = S40_BASS_PA_NOT_SYNCED;
        g_lea.bass_bis_sync_mask = 0U;
        s40_auracast_emit_state_notify();
    }
}

static int s40_jl_bass_server_event_cb(uint8_t event, uint8_t *packet, uint16_t size)
{
    return s40_auracast_on_bass_write(event, packet, size);
}
#endif

/* ==========================================================================
 * Public LE Audio (2-CIS) & Auracast (2-BIS + BASS 0x184F) APIs
 * ========================================================================== */

int s40_le_audio_auracast_init(void)
{
    memset(&g_lea, 0, sizeof(g_lea));
    g_lea.initialized = true;
    g_lea.cis_enabled = true;
    g_lea.state       = S40_AURACAST_STATE_IDLE;

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    int rc = auracast_sink_init(S40_JL_AURACAST_API_VER);
    if (rc != 0) {
        s40_log("[LEA] auracast_sink_init failed: %d\n", rc);
        return rc;
    }
    auracast_sink_event_callback_register(s40_jl_auracast_sink_event_cb);
    le_audio_bass_event_callback_register(s40_jl_bass_server_event_cb);
#endif
    return 0;
}

int s40_lea_cis_set_enabled(bool enable)
{
    g_lea.cis_enabled = enable;
    if (!enable) {
        g_lea.cis_streaming = false;
    }
    return 0;
}

bool s40_lea_cis_is_streaming(void)
{
    return g_lea.cis_enabled &&
           (s40_bt_get_audio_mode() == S40_AUDIO_MODE_LE_UNICAST_CIS || g_lea.cis_streaming);
}

int s40_auracast_scan_control(bool start_scan)
{
    if (!g_lea.initialized) {
        return -EPERM;
    }

    if (start_scan) {
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        int rc = auracast_sink_scan_start();
        if (rc != 0) {
            return rc;
        }
#endif
        g_lea.scanning = true;
        if (g_lea.state == S40_AURACAST_STATE_IDLE) {
            g_lea.state = S40_AURACAST_STATE_SCANNING;
        }
    } else {
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
        (void)auracast_sink_scan_stop();
#endif
        g_lea.scanning = false;
        if (g_lea.state == S40_AURACAST_STATE_SCANNING) {
            g_lea.state = S40_AURACAST_STATE_IDLE;
        }
    }

    s40_auracast_emit_state_notify();
    return 0;
}

int s40_auracast_join_broadcast(uint32_t broadcast_id,
                                const uint8_t broadcast_code[16],
                                bool encrypted)
{
    if (broadcast_id == 0U || broadcast_id > S40_BROADCAST_ID_MAX) {
        return -EINVAL;
    }
    if (encrypted && broadcast_code == NULL) {
        return -EINVAL;
    }

    /* Switch active audio pipeline to Auracast 2-BIS (zero reboot, frees LDAC/CIS) */
    if (s40_bt_get_audio_mode() != S40_AUDIO_MODE_AURACAST_BIS) {
        int mode_rc = s40_bt_set_audio_mode(S40_AUDIO_MODE_AURACAST_BIS);
        if (mode_rc != 0) {
            return mode_rc;
        }
    }

    g_lea.scanning            = false;
    g_lea.active_broadcast_id = broadcast_id;
    g_lea.encrypted           = encrypted;
    if (encrypted) {
        memcpy(g_lea.broadcast_code, broadcast_code, 16U);
        g_lea.has_broadcast_code = true;
        g_lea.bass_enc_state     = S40_BASS_ENC_DECRYPTING;
    } else {
        memset(g_lea.broadcast_code, 0, 16U);
        g_lea.has_broadcast_code = false;
        g_lea.bass_enc_state     = S40_BASS_ENC_NOT_ENCRYPTED;
    }

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    (void)auracast_sink_scan_stop();
    s40_jl_auracast_source_info_t sync_param;
    memset(&sync_param, 0, sizeof(sync_param));
    sync_param.broadcast_id = broadcast_id;
    sync_param.enc          = encrypted ? 1U : 0U;
    sync_param.Num_BIS      = S40_AURACAST_SINK_BIS_NUMS;
    sync_param.BIS[0]       = 1U; /* Front Left */
    sync_param.BIS[1]       = 2U; /* Front Right */
    sync_param.sample_rate  = 48000;
    if (encrypted) {
        memcpy(sync_param.broadcast_code, broadcast_code, 16U);
        auracast_sink_set_broadcast_code(sync_param.broadcast_code);
    }
    int rc = auracast_sink_big_sync_create(&sync_param);
    if (rc != 0) {
        return rc;
    }
#endif

    g_lea.state              = S40_AURACAST_STATE_BIG_SYNCED;
    g_lea.bass_pa_sync_state = S40_BASS_PA_SYNCED;
    g_lea.bass_bis_sync_mask = S40_BASS_BIS_SYNC_STEREO_MASK;
    s40_auracast_emit_state_notify();
    return 0;
}

int s40_auracast_stop_and_leave(bool need_recover_after_call)
{
    if (need_recover_after_call && g_lea.state == S40_AURACAST_STATE_BIG_SYNCED) {
        g_lea.recover_pending      = true;
        g_lea.recover_broadcast_id = g_lea.active_broadcast_id;
        g_lea.recover_encrypted    = g_lea.encrypted;
        memcpy(g_lea.recover_code, g_lea.broadcast_code, 16U);
    } else if (!need_recover_after_call) {
        g_lea.recover_pending = false;
    }

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    (void)auracast_sink_scan_stop();
    (void)auracast_sink_big_sync_terminate();
#endif

    g_lea.scanning            = false;
    g_lea.state               = S40_AURACAST_STATE_IDLE;
    g_lea.active_broadcast_id = 0U;
    g_lea.encrypted           = false;
    g_lea.has_broadcast_code  = false;
    memset(g_lea.broadcast_code, 0, 16U);
    g_lea.bass_pa_sync_state  = S40_BASS_PA_NOT_SYNCED;
    g_lea.bass_enc_state      = S40_BASS_ENC_NOT_ENCRYPTED;
    g_lea.bass_bis_sync_mask  = 0U;
    s40_auracast_emit_state_notify();
    return 0;
}

int s40_auracast_recover_after_call(void)
{
    if (!g_lea.recover_pending || g_lea.recover_broadcast_id == 0U) {
        return -ENOENT;
    }
    uint32_t bid = g_lea.recover_broadcast_id;
    bool enc     = g_lea.recover_encrypted;
    uint8_t code[16];
    memcpy(code, g_lea.recover_code, 16U);
    g_lea.recover_pending = false;
    return s40_auracast_join_broadcast(bid, enc ? code : NULL, enc);
}

/* ==========================================================================
 * Native Bluetooth SIG BASS (0x184F) Scan Delegator Event Handler
 * Coexists seamlessly with Custom GATT S40_OP_AURACAST_CONTROL!
 * ========================================================================== */
int s40_auracast_on_bass_write(uint8_t bass_event, const uint8_t *packet, uint16_t size)
{
    switch (bass_event) {
    case S40_BASS_EVT_SCAN_STARTED:
        return s40_auracast_scan_control(true);

    case S40_BASS_EVT_SCAN_STOPPED:
        return s40_auracast_scan_control(false);

    case S40_BASS_EVT_SOURCE_ADDED:
    case S40_BASS_EVT_SOURCE_MODIFIED: {
        if (packet == NULL || size < 6U) {
            return -EINVAL;
        }
        /* Extract 24-bit/32-bit Broadcast_ID (LE) + pa_sync + encryption hint */
        uint32_t bid = ((uint32_t)packet[0]) |
                       ((uint32_t)packet[1] << 8U) |
                       ((uint32_t)packet[2] << 16U);
        uint8_t pa_sync      = packet[4];
        bool    enc_required = (packet[5] != 0U);

        if (pa_sync == 0U) {
            return s40_auracast_stop_and_leave(false);
        }
        if (bid == 0U) {
            return -EINVAL;
        }
        if (enc_required && !g_lea.has_broadcast_code) {
            if (s40_bt_get_audio_mode() != S40_AUDIO_MODE_AURACAST_BIS) {
                (void)s40_bt_set_audio_mode(S40_AUDIO_MODE_AURACAST_BIS);
            }
            g_lea.active_broadcast_id = bid;
            g_lea.encrypted           = true;
            g_lea.state               = S40_AURACAST_STATE_CODE_REQ;
            g_lea.bass_pa_sync_state  = S40_BASS_PA_SYNCED;
            g_lea.bass_enc_state      = S40_BASS_ENC_CODE_REQUIRED;
            g_lea.bass_bis_sync_mask  = 0U;
            s40_auracast_emit_state_notify();
            return 0;
        }
        return s40_auracast_join_broadcast(bid,
                                           enc_required ? g_lea.broadcast_code : NULL,
                                           enc_required);
    }

    case S40_BASS_EVT_SOURCE_DELETED:
        return s40_auracast_stop_and_leave(false);

    case S40_BASS_EVT_BROADCAST_CODE:
        /* Packet layout: [source_id:u8, broadcast_code:u8[16]] (17 bytes) */
        if (packet == NULL || size < 17U || g_lea.active_broadcast_id == 0U) {
            return -EINVAL;
        }
        return s40_auracast_join_broadcast(g_lea.active_broadcast_id, &packet[1], true);

    default:
        return -ENOTSUP;
    }
}

s40_auracast_state_t s40_auracast_get_state(uint32_t *out_broadcast_id)
{
    if (out_broadcast_id != NULL) {
        *out_broadcast_id = g_lea.active_broadcast_id;
    }
    return g_lea.state;
}

void s40_auracast_inject_discovered_source(uint32_t broadcast_id, int8_t rssi_dbm,
                                           bool encrypted, const char *name)
{
    if (broadcast_id == 0U || broadcast_id > S40_BROADCAST_ID_MAX) {
        return;
    }

    /* Update in-place if Broadcast_ID already discovered */
    for (uint8_t i = 0U; i < g_lea.discovered_count; i++) {
        if (g_lea.discovered[i].broadcast_id == broadcast_id) {
            g_lea.discovered[i].rssi_dbm  = rssi_dbm;
            g_lea.discovered[i].encrypted = encrypted ? 1U : 0U;
            if (name != NULL) {
                strncpy(g_lea.discovered[i].broadcast_name, name,
                        sizeof(g_lea.discovered[i].broadcast_name) - 1U);
                g_lea.discovered[i].broadcast_name[
                    sizeof(g_lea.discovered[i].broadcast_name) - 1U] = '\0';
            }
            return;
        }
    }

    if (g_lea.discovered_count < S40_AURACAST_MAX_DISCOVERED) {
        s40_auracast_source_entry_t *dst = &g_lea.discovered[g_lea.discovered_count++];
        memset(dst, 0, sizeof(*dst));
        dst->broadcast_id = broadcast_id;
        dst->rssi_dbm     = rssi_dbm;
        dst->encrypted    = encrypted ? 1U : 0U;
        if (name != NULL) {
            strncpy(dst->broadcast_name, name, sizeof(dst->broadcast_name) - 1U);
            dst->broadcast_name[sizeof(dst->broadcast_name) - 1U] = '\0';
        }
    }
}

uint8_t s40_auracast_get_discovered_sources(s40_auracast_source_entry_t *out_list,
                                            uint8_t max_entries)
{
    if (out_list == NULL || max_entries == 0U) {
        return g_lea.discovered_count;
    }
    uint8_t n = (g_lea.discovered_count < max_entries) ? g_lea.discovered_count : max_entries;
    memcpy(out_list, g_lea.discovered, (size_t)n * sizeof(s40_auracast_source_entry_t));
    return n;
}
