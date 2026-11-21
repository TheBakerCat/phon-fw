/*
 * JL7083F6 (br50) Phase A Auracast 2-BIS Sink & BASS (0x184F) Integration
 *
 * Manages auracast_sink_init, BIG sync creation -> 0x99AA LE_Audio_Sink0 stream,
 * ISO RX forwarding, 16-byte Broadcast_Code decryption, and BASS control-point
 * event forwarding to s40_bt_auracast_on_bass_write().
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lea_audio.h"
#include "s40/hal/bt_radio.h"
#include "s40/hal/types.h"

#include <string.h>

#include "app_config.h"
#include "btctrler/ble/hci_ll.h"
#include "btstack/avctp_user.h"
#include "btstack/le/auracast_sink_api.h"
#include "system/includes.h"

#define S40_BIS_ERR_BAD_CODE  0x3Du

extern int s40_bt_auracast_on_bass_write(uint8_t bass_event, const uint8_t *packet, uint16_t size);
extern void s40_bt_auracast_inject_source(uint32_t broadcast_id, int8_t rssi_dbm,
                                          bool encrypted, const char *name);
extern void s40_bt_auracast_on_sink_event(uint8_t sink_evt, uint32_t broadcast_id, uint8_t status_or_open);
extern bool s40_bt_auracast_has_broadcast_code(uint8_t out_code16[16]);

static uint32_t g_target_bcast;
static uint8_t  g_bcast_code[16];
static bool     g_bcast_enc;
static bool     g_auracast_ready;
static uint8_t  g_bis_num;
static uint16_t g_bis_handles[2];

static void bis_handle_iso_rx(uint8_t *packet, uint16_t length)
{
    if (packet == NULL || length < 4u || g_bis_num == 0u) { return; }
    hci_iso_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    ll_iso_unpack_hdr(packet, &hdr);
    for (uint8_t i = 0u; i < g_bis_num && i < 2u; ++i) {
        if (hdr.handle == g_bis_handles[i]) {
            if (hdr.packet_status_flag == 0u && hdr.iso_sdu != NULL && hdr.iso_sdu_length > 0u) {
                (void)s40_br50_lea_push_lc3_frame(true, hdr.iso_sdu, hdr.iso_sdu_length, hdr.time_stamp);
            }
            break;
        }
    }
}

static void s40_auracast_sink_evt_cb(uint16_t event, uint8_t *packet, uint16_t length)
{
    if (event == AURACAST_SINK_ISO_RX_CALLBACK_EVENT) {
        bis_handle_iso_rx(packet, length);
        return;
    }
    if (event == AURACAST_SINK_SOURCE_INFO_REPORT_EVENT &&
        packet != NULL && length >= sizeof(auracast_sink_source_info_t)) {
        auracast_sink_source_info_t *src = (auracast_sink_source_info_t *)(uintptr_t)packet;
        s40_bt_auracast_inject_source(src->broadcast_id, -50, src->enc != 0u,
                                      (const char *)src->broadcast_name);
        if (g_target_bcast == 0u || src->broadcast_id == g_target_bcast) {
            uint8_t code[16];
            if (src->enc != 0u && s40_bt_auracast_has_broadcast_code(code)) {
                memcpy(g_bcast_code, code, 16u);
                g_bcast_enc = true;
                auracast_sink_set_broadcast_code(g_bcast_code);
            } else if (g_bcast_enc) {
                auracast_sink_set_broadcast_code(g_bcast_code);
            }
            (void)auracast_sink_scan_stop();
            (void)auracast_sink_big_sync_create(src);
        }
    } else if (event == AURACAST_SINK_BIG_INFO_REPORT_EVENT && packet != NULL && length >= 1u) {
        if (packet[0] != 0u) { g_bcast_enc = true; }
    } else if (event == AURACAST_SINK_BIG_SYNC_CREATE_EVENT) {
        auracast_sink_source_info_t *info = (packet != NULL && length >= sizeof(*info))
            ? (auracast_sink_source_info_t *)(uintptr_t)packet
            : auracast_sink_listening_source_info_get();
        uint32_t rate = (info != NULL && info->sample_rate > 0) ? (uint32_t)info->sample_rate : 48000u;
        uint8_t dms = (info != NULL && info->frame_duration == FRAME_DURATION_7_5) ? 75u : 100u;
        uint8_t nch = (info != NULL && info->Num_BIS >= 2u) ? 2u : 1u;
        uint32_t br = (info != NULL && info->bit_rate > 0) ? (uint32_t)info->bit_rate : 96000u;
        g_bis_num = (info != NULL && info->Num_BIS <= 2u) ? info->Num_BIS : 2u;
        if (info != NULL) {
            g_bis_handles[0] = info->Connection_Handle[0];
            g_bis_handles[1] = info->Connection_Handle[1];
        }
        bool open_ok = (s40_br50_lea_open_sink_stream(true, rate, dms, nch, br) == S40_OK);
        if (open_ok) {
            app_le_audio_bass_notify_pa_sync_state(
                BASS_PA_SYNC_STATE_SYNCHRONIZED_TO_PA,
                g_bcast_enc ? BASS_BIG_ENCRYPTION_DECRYPTING : BASS_BIG_ENCRYPTION_NOT_ENCRYPTED,
                (g_bis_num >= 2u) ? 0x03u : 0x01u);
            s40_bt_auracast_on_sink_event(1u, (info != NULL) ? info->broadcast_id : g_target_bcast, 1u);
        } else {
            (void)auracast_sink_big_sync_terminate();
            s40_bt_auracast_on_sink_event(2u, g_target_bcast, 0u);
        }
    } else if (event == AURACAST_SINK_BIG_SYNC_FAIL_EVENT ||
               event == AURACAST_SINK_BIG_SYNC_LOST_EVENT ||
               event == AURACAST_SINK_BIG_SYNC_TERMINATE_EVENT) {
        uint8_t err = (packet != NULL && length > 0u) ? packet[0] : 0u;
        g_bis_num = 0u;
        s40_br50_lea_close_sink_stream(true);
        app_le_audio_bass_notify_pa_sync_state(
            BASS_PA_SYNC_STATE_NOT_SYNCHRONIZED_TO_PA,
            (err == S40_BIS_ERR_BAD_CODE) ? BASS_BIG_ENCRYPTION_BAD_CODE : BASS_BIG_ENCRYPTION_NOT_ENCRYPTED,
            0u);
        uint8_t evt = (event == AURACAST_SINK_BIG_SYNC_FAIL_EVENT) ? 2u
                    : ((event == AURACAST_SINK_BIG_SYNC_TERMINATE_EVENT) ? 4u : 3u);
        s40_bt_auracast_on_sink_event(evt, g_target_bcast, err);
    }
}

static int s40_bass_server_evt_cb(u8 event, u8 *packet, u16 size)
{
    if (event == BASS_SERVER_EVENT_SCAN_STARTED || event == BASS_SERVER_EVENT_SCAN_STOPPED) {
        (void)s40_bt_auracast_on_bass_write(event, packet, size);
        return 0;
    }
    if ((event == BASS_SERVER_EVENT_SOURCE_ADDED || event == BASS_SERVER_EVENT_SOURCE_MODIFIED) &&
        packet != NULL && size >= sizeof(struct le_audio_bass_add_source_info_t)) {
        const struct le_audio_bass_add_source_info_t *info =
            (const struct le_audio_bass_add_source_info_t *)(const void *)packet;
        uint8_t norm[6] = {
            (uint8_t)(info->broadcast_id & 0xFFu),
            (uint8_t)((info->broadcast_id >> 8u) & 0xFFu),
            (uint8_t)((info->broadcast_id >> 16u) & 0xFFu),
            info->source_id, info->pa_sync, g_bcast_enc ? 1u : 0u
        };
        (void)s40_bt_auracast_on_bass_write(event, norm, sizeof(norm));
    } else if (event == BASS_SERVER_EVENT_SOURCE_DELETED) {
        (void)s40_bt_auracast_on_bass_write(0x04u, packet, size);
    } else if (event == BASS_SERVER_EVENT_BROADCAST_CODE && packet != NULL && size >= 16u) {
        uint8_t code_pkt[17];
        if (size >= 17u) {
            memcpy(code_pkt, packet, 17u);
        } else {
            code_pkt[0] = 0u;
            memcpy(&code_pkt[1], packet, 16u);
        }
        memcpy(g_bcast_code, &code_pkt[1], 16u);
        g_bcast_enc = true;
        auracast_sink_set_broadcast_code(g_bcast_code);
        (void)s40_bt_auracast_on_bass_write(0x05u, code_pkt, sizeof(code_pkt));
    }
    return 0;
}

int s40_br50_lea_on_bass_cp_write(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u) { return S40_ERR_ARG; }
    uint8_t op = buf[0];
    if (op == 0x04u && len >= 18u) {
        uint8_t code_pkt[17];
        code_pkt[0] = buf[1];
        memcpy(&code_pkt[1], &buf[2], 16u);
        memcpy(g_bcast_code, &code_pkt[1], 16u);
        g_bcast_enc = true;
        auracast_sink_set_broadcast_code(g_bcast_code);
        return s40_bt_auracast_on_bass_write(0x05u, code_pkt, sizeof(code_pkt));
    }
    if (op == 0x05u) { return s40_bt_auracast_on_bass_write(0x04u, &buf[1], (uint16_t)(len - 1u)); }
    if ((op == 0x02u || op == 0x03u) && len >= 7u) {
        return s40_bt_auracast_on_bass_write(op, &buf[1], (uint16_t)(len - 1u));
    }
    return s40_bt_auracast_on_bass_write(op, (len > 1u) ? &buf[1] : NULL, (uint16_t)(len - 1u));
}

void s40_br50_lea_auracast_init(void)
{
    if (g_auracast_ready) { return; }
    g_auracast_ready = true;
    (void)auracast_sink_init(AURACAST_SINK_API_VERSION);
    auracast_sink_event_callback_register(s40_auracast_sink_evt_cb);
    le_audio_bass_event_callback_register(s40_bass_server_evt_cb);
}

int s40_hal_bt_auracast_scan(bool en)
{
    s40_br50_lea_auracast_init();
    return ((en ? auracast_sink_scan_start() : auracast_sink_scan_stop()) == 0) ? S40_OK : S40_ERR_IO;
}

int s40_hal_bt_auracast_join(uint32_t broadcast_id, const uint8_t code16[16], bool encrypted)
{
    if (encrypted && code16 == NULL) { return S40_ERR_ARG; }
    s40_br50_lea_auracast_init();
    g_target_bcast = broadcast_id;
    g_bcast_enc    = encrypted;
    if (encrypted) {
        memcpy(g_bcast_code, code16, 16u);
        auracast_sink_set_broadcast_code(g_bcast_code);
    } else {
        memset(g_bcast_code, 0, 16u);
    }
    (void)bt_cmd_prepare(USER_CTRL_AVCTP_OPID_PAUSE, 0, NULL);
    return (auracast_sink_scan_start() == 0) ? S40_OK : S40_ERR_IO;
}

int s40_hal_bt_auracast_leave(void)
{
    g_target_bcast = 0u;
    g_bis_num = 0u;
    (void)auracast_sink_scan_stop();
    const int rc = auracast_sink_big_sync_terminate();
    s40_br50_lea_close_sink_stream(true);
    return (rc == 0) ? S40_OK : S40_ERR_IO;
}
