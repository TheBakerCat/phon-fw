/*
 * Haylou S40 Clean-Slate Open Firmware — GATT Frame Codec & Command Router
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_PROTO_GATT_ROUTER_H
#define S40_PROTO_GATT_ROUTER_H

#include "s40/proto/gatt_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t        seq;
    uint8_t        opcode;
    uint16_t       payload_len;
    const uint8_t *payload;
} s40_gatt_parsed_frame_t;

/* CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000) */
uint16_t s40_crc16_ccitt(const uint8_t *data, size_t len);

/* Build & validate "S4" v1 binary packets */
int s40_gatt_build_frame(uint8_t seq, uint8_t opcode, const uint8_t *payload,
                         uint16_t payload_len, uint8_t *out_frame, uint16_t out_cap);
s40_gatt_status_t s40_gatt_parse_frame(const uint8_t *rx, uint16_t rx_len,
                                       s40_gatt_parsed_frame_t *out_parsed);

/* Command (...0002), Telemetry (...0003), and Fast OTA (...0004) Router */
void s40_gatt_router_reset(void);
int s40_gatt_handle_packet(const uint8_t *rx, uint16_t rx_len,
                           uint8_t *tx_out, uint16_t *tx_inout_len);
int s40_gatt_handle_ota_stream(const uint8_t *chunk, uint16_t len);
void s40_gatt_notify_event(uint8_t event_id, const uint8_t *payload, uint16_t len);

/* Telemetry & OTA window inspection */
void s40_gatt_ota_prepare_poll(void);
void s40_gatt_ota_session_start(uint32_t total_size);
void s40_gatt_ota_session_close(void);
void s40_gatt_get_ota_progress(uint32_t *out_rx_offset, uint32_t *out_total_size,
                               bool *out_active);
uint16_t s40_gatt_get_last_notification(uint8_t *out_buf, uint16_t max_len,
                                        uint32_t *out_count);

/* Alignment-safe little-endian wire codec helpers */
static inline uint16_t s40_wire_rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static inline uint32_t s40_wire_rd_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static inline void s40_wire_wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static inline void s40_wire_wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

#ifdef __cplusplus
}
#endif

#endif /* S40_PROTO_GATT_ROUTER_H */
