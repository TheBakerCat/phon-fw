/*
 * Haylou S40 Clean-Slate Open Firmware — GATT Frame Codec & 4 KB OTA Stream
 *
 * Implements CRC-16/CCITT-FALSE ("S4" v1 framing), unsolicited 0x7F telemetry
 * frame formatting + HAL dispatch, and the 4 KB sliding-window OTA stream.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "gatt_ops_priv.h"
#include "s40/services/ota_dualbank.h"
#include "s40/hal/bt_radio.h"
#include "s40/hal/flash.h"
#include "s40/hal/types.h"

#include <string.h>

typedef struct {
    bool     ota_active;
    uint32_t ota_total_size;
    uint32_t ota_rx_offset;
    uint32_t ota_window_accum;
    uint8_t  notify_seq;
    uint32_t notify_count;
    uint16_t last_notify_len;
    uint8_t  last_notify_buf[S40_GATT_MAX_FRAME_SIZE];
} s40_gatt_stream_state_t;

static s40_gatt_stream_state_t g_stream;

uint16_t s40_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    if (data == NULL) {
        return crc;
    }
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);
        for (uint8_t b = 0u; b < 8u; b++) {
            crc = ((crc & 0x8000u) != 0u)
                      ? (uint16_t)((crc << 1u) ^ 0x1021u)
                      : (uint16_t)(crc << 1u);
        }
    }
    return crc;
}

int s40_gatt_build_frame(uint8_t seq, uint8_t opcode, const uint8_t *payload,
                         uint16_t payload_len, uint8_t *out_frame, uint16_t out_cap)
{
    if (out_frame == NULL || payload_len > S40_GATT_MAX_PAYLOAD ||
        (payload_len > 0u && payload == NULL)) {
        return S40_ERR_ARG;
    }
    uint32_t total = (uint32_t)S40_GATT_HEADER_SIZE + (uint32_t)payload_len +
                     (uint32_t)S40_GATT_CRC_SIZE;
    if (total > (uint32_t)out_cap) {
        return S40_ERR_ARG;
    }

    out_frame[0] = S40_GATT_MAGIC_0;
    out_frame[1] = S40_GATT_MAGIC_1;
    out_frame[2] = S40_GATT_PROTO_VERSION;
    out_frame[3] = seq;
    out_frame[4] = opcode;
    s40_wire_wr_le16(&out_frame[5], payload_len);
    if (payload_len > 0u && payload != &out_frame[S40_GATT_HEADER_SIZE]) {
        memmove(&out_frame[S40_GATT_HEADER_SIZE], payload, payload_len);
    }

    uint16_t crc = s40_crc16_ccitt(out_frame, (size_t)S40_GATT_HEADER_SIZE + payload_len);
    s40_wire_wr_le16(&out_frame[S40_GATT_HEADER_SIZE + payload_len], crc);
    return (int)total;
}

s40_gatt_status_t s40_gatt_parse_frame(const uint8_t *rx, uint16_t rx_len,
                                       s40_gatt_parsed_frame_t *out_parsed)
{
    if (rx == NULL || out_parsed == NULL ||
        rx_len < S40_GATT_OVERHEAD_SIZE || rx_len > S40_GATT_MAX_FRAME_SIZE) {
        return S40_GATT_STATUS_ERR_BAD_LEN;
    }
    if (rx[0] != S40_GATT_MAGIC_0 || rx[1] != S40_GATT_MAGIC_1) {
        return S40_GATT_STATUS_ERR_BAD_MAGIC;
    }
    if (rx[2] != S40_GATT_PROTO_VERSION) {
        return S40_GATT_STATUS_ERR_BAD_VERSION;
    }

    uint16_t plen = s40_wire_rd_le16(&rx[5]);
    if ((uint32_t)S40_GATT_HEADER_SIZE + (uint32_t)plen + (uint32_t)S40_GATT_CRC_SIZE !=
        (uint32_t)rx_len) {
        return S40_GATT_STATUS_ERR_BAD_LEN;
    }

    uint16_t expected_crc = s40_crc16_ccitt(rx, (size_t)S40_GATT_HEADER_SIZE + plen);
    uint16_t packet_crc   = s40_wire_rd_le16(&rx[S40_GATT_HEADER_SIZE + plen]);
    if (expected_crc != packet_crc) {
        return S40_GATT_STATUS_ERR_BAD_CRC;
    }

    out_parsed->seq         = rx[3];
    out_parsed->opcode      = rx[4];
    out_parsed->payload_len = plen;
    out_parsed->payload     = &rx[S40_GATT_HEADER_SIZE];
    return S40_GATT_STATUS_OK;
}

void s40_gatt_router_reset(void)
{
    memset(&g_stream, 0, sizeof(g_stream));
    s40_gatt_ota_prepare_reset();
    s40_studio_fx_reset();
}

void s40_gatt_ota_session_start(uint32_t total_size)
{
    g_stream.ota_active       = (total_size > 0u);
    g_stream.ota_total_size   = total_size;
    g_stream.ota_rx_offset    = 0u;
    g_stream.ota_window_accum = 0u;
}

void s40_gatt_ota_session_close(void)
{
    g_stream.ota_active = false;
}

void s40_gatt_get_ota_progress(uint32_t *out_rx_offset, uint32_t *out_total_size,
                               bool *out_active)
{
    if (out_rx_offset != NULL)  { *out_rx_offset  = g_stream.ota_rx_offset; }
    if (out_total_size != NULL) { *out_total_size = g_stream.ota_total_size; }
    if (out_active != NULL)     { *out_active     = g_stream.ota_active; }
}

void s40_gatt_notify_event(uint8_t event_id, const uint8_t *payload, uint16_t len)
{
    if (len > (S40_GATT_MAX_PAYLOAD - 1u) || (len > 0u && payload == NULL)) {
        return;
    }

    bool built = false;
    s40_hal_proto_lock();
    uint8_t *const body = &g_stream.last_notify_buf[S40_GATT_HEADER_SIZE];
    body[0] = event_id;
    if (len > 0u) {
        memcpy(&body[1], payload, len);
    }

    uint8_t seq = ++g_stream.notify_seq;
    int flen = s40_gatt_build_frame(seq, (uint8_t)S40_GATT_OP_EVT_NOTIFY,
                                    body, (uint16_t)(1u + len),
                                    g_stream.last_notify_buf,
                                    (uint16_t)sizeof(g_stream.last_notify_buf));
    if (flen > 0) {
        g_stream.last_notify_len = (uint16_t)flen;
        g_stream.notify_count++;
        built = true;
    }
    s40_hal_proto_unlock();
    if (built) {
        (void)s40_hal_gatt_notify_telemetry(event_id, payload, len);
    }
}

uint16_t s40_gatt_get_last_notification(uint8_t *out_buf, uint16_t max_len,
                                        uint32_t *out_count)
{
    s40_hal_proto_lock();
    if (out_count != NULL) {
        *out_count = g_stream.notify_count;
    }
    const uint16_t cur_len = g_stream.last_notify_len;
    if (out_buf == NULL || max_len == 0u || cur_len == 0u) {
        s40_hal_proto_unlock();
        return cur_len;
    }
    uint16_t n = (cur_len < max_len) ? cur_len : max_len;
    memcpy(out_buf, g_stream.last_notify_buf, n);
    s40_hal_proto_unlock();
    return n;
}

int s40_gatt_handle_ota_stream(const uint8_t *chunk, uint16_t len)
{
    if (chunk == NULL || len == 0u) {
        return S40_ERR_ARG;
    }
    if (!g_stream.ota_active || g_stream.ota_total_size == 0u ||
        (uint64_t)g_stream.ota_rx_offset + (uint64_t)len > (uint64_t)g_stream.ota_total_size) {
        return S40_ERR_STATE;
    }

    int rc = s40_ota_write_chunk(g_stream.ota_rx_offset, chunk, (uint32_t)len);
    if (rc != 0) {
        return rc;
    }

    g_stream.ota_rx_offset    += (uint32_t)len;
    g_stream.ota_window_accum += (uint32_t)len;

    if (g_stream.ota_window_accum >= S40_GATT_OTA_WINDOW_BYTES ||
        g_stream.ota_rx_offset == g_stream.ota_total_size) {
        g_stream.ota_window_accum = 0u;
        uint8_t ack[6];
        s40_wire_wr_le32(&ack[0], g_stream.ota_rx_offset);
        ack[4] = (uint8_t)S40_GATT_STATUS_OK;
        ack[5] = (uint8_t)(((uint64_t)g_stream.ota_rx_offset * 100ULL) /
                           (uint64_t)g_stream.ota_total_size);
        s40_gatt_notify_event((uint8_t)S40_EVT_OTA_WINDOW_ACK, ack, sizeof(ack));
    }
    return S40_OK;
}
