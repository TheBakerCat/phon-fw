/*
 * Phon S40 Firmware — Auracast 2-BIS & BASS 0x184F Manager
 *
 * Manages Auracast broadcast source discovery, 2-BIS encrypted/open sync, call
 * preemption recovery, and Bluetooth SIG BASS Scan Delegator events over HAL.
 * PHON_AURA_STATE_BIG_SYNCED is published strictly on real BIG_SYNC_CREATE +
 * 0x99AA LE_Audio_Sink0 stream open.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/auracast_mgr.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_BROADCAST_ID_MAX      0x00FFFFFFu
#define PHON_AURA_MAX_DISCOVERED   8u
#define PHON_EVT_ID_AURACAST_STATE 0x05u
#define PHON_BIS_ERR_BAD_CODE      0x3Du

typedef struct {
    bool                initialized;
    uint8_t             state;
    bool                encrypted;
    bool                has_code;
    uint8_t             bass_enc_state;
    uint32_t            active_bcast_id;
    uint8_t             bcast_code[16];
    bool                recover_pending;
    uint32_t            recover_bcast_id;
    bool                recover_encrypted;
    uint8_t             recover_code[16];
    uint8_t             discovered_count;
    phon_auracast_item_t discovered[PHON_AURA_MAX_DISCOVERED];
} phon_aura_mgr_t;

static phon_aura_mgr_t g_aura;

void phon_auracast_mgr_reset(bool initialized)
{
    memset(&g_aura, 0, sizeof(g_aura));
    g_aura.initialized = initialized;
}

static void emit_aura_notify(void)
{
    uint8_t p[7] = {
        g_aura.state,
        (uint8_t)(g_aura.active_bcast_id & 0xFFu),
        (uint8_t)((g_aura.active_bcast_id >> 8u) & 0xFFu),
        (uint8_t)((g_aura.active_bcast_id >> 16u) & 0xFFu),
        (uint8_t)((g_aura.active_bcast_id >> 24u) & 0xFFu),
        g_aura.encrypted ? 1u : 0u,
        g_aura.bass_enc_state
    };
    (void)phon_hal_gatt_notify_telemetry(PHON_EVT_ID_AURACAST_STATE, p, sizeof(p));
}

int phon_bt_auracast_scan_control(bool start_scan)
{
    if (!g_aura.initialized) { return PHON_ERR_STATE; }
    int rc = phon_hal_bt_auracast_scan(start_scan);
    if (rc != 0) { return rc; }
    if (start_scan && g_aura.state == PHON_AURA_STATE_IDLE) {
        g_aura.state = PHON_AURA_STATE_SCANNING;
    } else if (!start_scan && g_aura.state == PHON_AURA_STATE_SCANNING) {
        g_aura.state = PHON_AURA_STATE_IDLE;
    }
    emit_aura_notify();
    return PHON_OK;
}

int phon_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted)
{
    if (broadcast_id == 0u || broadcast_id > PHON_BROADCAST_ID_MAX ||
        (encrypted && code16 == NULL)) {
        return PHON_ERR_ARG;
    }
    if (phon_bt_audio_get_mode() != PHON_BT_MODE_AURACAST_BIS) {
        int mrc = phon_bt_audio_set_mode(PHON_BT_MODE_AURACAST_BIS);
        if (mrc != 0) { return mrc; }
    }
    int rc = phon_hal_bt_auracast_join(broadcast_id, code16, encrypted);
    if (rc != 0) { return rc; }

    g_aura.active_bcast_id = broadcast_id;
    g_aura.encrypted       = encrypted;
    g_aura.has_code        = encrypted;
    g_aura.bass_enc_state  = encrypted ? PHON_BASS_BIG_ENC_DECRYPTING : PHON_BASS_BIG_ENC_NOT_ENCRYPTED;
    if (encrypted) { memcpy(g_aura.bcast_code, code16, 16u); }
    else { memset(g_aura.bcast_code, 0, 16u); }
    /* Gate BIG_SYNCED strictly on AURACAST_SINK_BIG_SYNC_CREATE_EVENT + LE_Audio_Sink0 open. */
    g_aura.state = PHON_AURA_STATE_PA_SYNCED;
    emit_aura_notify();
    return PHON_OK;
}

int phon_bt_auracast_stop(bool recover_after_call)
{
    if (recover_after_call &&
        (g_aura.state == PHON_AURA_STATE_BIG_SYNCED || g_aura.state == PHON_AURA_STATE_PA_SYNCED)) {
        g_aura.recover_pending   = true;
        g_aura.recover_bcast_id  = g_aura.active_bcast_id;
        g_aura.recover_encrypted = g_aura.encrypted;
        memcpy(g_aura.recover_code, g_aura.bcast_code, 16u);
    } else if (!recover_after_call) {
        g_aura.recover_pending = false;
    }
    (void)phon_hal_bt_auracast_leave();
    phon_bt_audio_set_streaming(false);
    g_aura.state           = PHON_AURA_STATE_IDLE;
    g_aura.active_bcast_id = 0u;
    g_aura.encrypted       = false;
    g_aura.has_code        = false;
    g_aura.bass_enc_state  = PHON_BASS_BIG_ENC_NOT_ENCRYPTED;
    memset(g_aura.bcast_code, 0, 16u);
    emit_aura_notify();
    return PHON_OK;
}

int phon_bt_auracast_recover_after_call(void)
{
    if (!g_aura.recover_pending || g_aura.recover_bcast_id == 0u) { return PHON_ERR_STATE; }
    uint32_t bid = g_aura.recover_bcast_id;
    bool enc = g_aura.recover_encrypted;
    uint8_t code[16];
    memcpy(code, g_aura.recover_code, 16u);
    g_aura.recover_pending = false;
    return phon_bt_auracast_join(bid, enc ? code : NULL, enc);
}

uint8_t phon_bt_auracast_get_state(uint32_t *out_broadcast_id)
{
    if (out_broadcast_id != NULL) { *out_broadcast_id = g_aura.active_bcast_id; }
    return g_aura.state;
}

bool phon_bt_auracast_has_broadcast_code(uint8_t out_code16[16])
{
    if (!g_aura.has_code) { return false; }
    if (out_code16 != NULL) { memcpy(out_code16, g_aura.bcast_code, 16u); }
    return true;
}

uint8_t phon_bt_auracast_get_bass_enc_state(void)
{
    return g_aura.bass_enc_state;
}

void phon_bt_auracast_on_sink_event(uint8_t sink_evt, uint32_t broadcast_id, uint8_t status_or_open)
{
    if (sink_evt == PHON_AURA_SINK_EVT_BIG_SYNC_CREATE) {
        if (status_or_open == 0u) {
            /* BIG sync created without LE_Audio_Sink0 0x99AA stream open: do NOT publish BIG_SYNCED. */
            if (g_aura.state == PHON_AURA_STATE_BIG_SYNCED) { g_aura.state = PHON_AURA_STATE_PA_SYNCED; }
            phon_bt_audio_set_streaming(false);
            emit_aura_notify();
            return;
        }
        if (broadcast_id != 0u) { g_aura.active_bcast_id = broadcast_id; }
        g_aura.state = PHON_AURA_STATE_BIG_SYNCED;
        g_aura.bass_enc_state = g_aura.encrypted ? PHON_BASS_BIG_ENC_DECRYPTING : PHON_BASS_BIG_ENC_NOT_ENCRYPTED;
        phon_bt_audio_set_streaming(true);
        emit_aura_notify();
        return;
    }

    phon_bt_audio_set_streaming(false);
    if ((sink_evt == PHON_AURA_SINK_EVT_BIG_SYNC_FAIL || sink_evt == PHON_AURA_SINK_EVT_BIG_SYNC_LOST) &&
        status_or_open == PHON_BIS_ERR_BAD_CODE && g_aura.active_bcast_id != 0u) {
        g_aura.state          = PHON_AURA_STATE_CODE_REQ;
        g_aura.encrypted      = true;
        g_aura.has_code       = false;
        g_aura.bass_enc_state = PHON_BASS_BIG_ENC_BAD_CODE;
        memset(g_aura.bcast_code, 0, 16u);
        emit_aura_notify();
        return;
    }

    g_aura.state          = PHON_AURA_STATE_IDLE;
    g_aura.active_bcast_id = 0u;
    g_aura.bass_enc_state = PHON_BASS_BIG_ENC_NOT_ENCRYPTED;
    emit_aura_notify();
}

void phon_bt_auracast_inject_source(uint32_t broadcast_id, int8_t rssi_dbm,
                                   bool encrypted, const char *name)
{
    if (broadcast_id == 0u || broadcast_id > PHON_BROADCAST_ID_MAX) { return; }
    phon_auracast_item_t *dst = NULL;
    for (uint8_t i = 0u; i < g_aura.discovered_count; i++) {
        if (g_aura.discovered[i].broadcast_id == broadcast_id) { dst = &g_aura.discovered[i]; break; }
    }
    if (dst == NULL && g_aura.discovered_count < PHON_AURA_MAX_DISCOVERED) {
        dst = &g_aura.discovered[g_aura.discovered_count++];
        memset(dst, 0, sizeof(*dst));
        dst->broadcast_id = broadcast_id;
    }
    if (dst != NULL) {
        dst->rssi_dbm  = rssi_dbm;
        dst->encrypted = encrypted ? 1u : 0u;
        if (name != NULL) {
            strncpy(dst->broadcast_name, name, sizeof(dst->broadcast_name) - 1u);
            dst->broadcast_name[sizeof(dst->broadcast_name) - 1u] = '\0';
        }
    }
}

uint8_t phon_bt_auracast_get_sources(phon_auracast_item_t *out_list, uint8_t max_entries)
{
    if (out_list == NULL || max_entries == 0u) { return g_aura.discovered_count; }
    uint8_t n = (g_aura.discovered_count < max_entries) ? g_aura.discovered_count : max_entries;
    memcpy(out_list, g_aura.discovered, (size_t)n * sizeof(phon_auracast_item_t));
    return n;
}

int phon_bt_auracast_on_bass_write(uint8_t bass_event, const uint8_t *packet, uint16_t size)
{
    if (bass_event == PHON_BASS_EVT_SCAN_STARTED) { return phon_bt_auracast_scan_control(true); }
    if (bass_event == PHON_BASS_EVT_SCAN_STOPPED) { return phon_bt_auracast_scan_control(false); }
    if (bass_event == PHON_BASS_EVT_SOURCE_DELETED) { return phon_bt_auracast_stop(false); }
    if (bass_event == PHON_BASS_EVT_SOURCE_ADDED || bass_event == PHON_BASS_EVT_SOURCE_MODIFIED) {
        if (packet == NULL || size < 6u) { return PHON_ERR_ARG; }
        uint32_t bid = (uint32_t)packet[0] | ((uint32_t)packet[1] << 8u) | ((uint32_t)packet[2] << 16u);
        if (packet[4] == 0u) { return phon_bt_auracast_stop(false); }
        if (bid == 0u) { return PHON_ERR_ARG; }
        bool enc_req = (packet[5] != 0u);
        if (enc_req && !g_aura.has_code) {
            if (phon_bt_audio_get_mode() != PHON_BT_MODE_AURACAST_BIS) {
                (void)phon_bt_audio_set_mode(PHON_BT_MODE_AURACAST_BIS);
            }
            g_aura.active_bcast_id = bid;
            g_aura.encrypted       = true;
            g_aura.state           = PHON_AURA_STATE_CODE_REQ;
            g_aura.bass_enc_state  = PHON_BASS_BIG_ENC_CODE_REQUIRED;
            emit_aura_notify();
            return PHON_OK;
        }
        return phon_bt_auracast_join(bid, enc_req ? g_aura.bcast_code : NULL, enc_req);
    }
    if (bass_event == PHON_BASS_EVT_BROADCAST_CODE) {
        if (packet == NULL || (size != 16u && size < 17u) || g_aura.active_bcast_id == 0u) {
            return PHON_ERR_ARG;
        }
        const uint8_t *code16 = (size == 16u) ? packet : &packet[1];
        return phon_bt_auracast_join(g_aura.active_bcast_id, code16, true);
    }
    return PHON_ERR_NOSUP;
}
