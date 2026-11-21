/*
 * Internal opcode handler declarations shared between gatt_dispatcher.c and
 * gatt_ops_peq_ota.c inside s40_proto.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_PROTO_GATT_OPS_PRIV_H
#define S40_PROTO_GATT_OPS_PRIV_H

#include "s40/proto/gatt_router.h"

typedef s40_gatt_status_t (*s40_op_fn_t)(const uint8_t *p, uint16_t plen,
                                         uint8_t *rsp, uint16_t *rsp_len);

s40_gatt_status_t s40_op_peq_preamp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_peq_batch(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_peq_commit(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_peq_comp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);

void s40_gatt_ota_prepare_reset(void);
s40_gatt_status_t s40_op_ota_begin(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_ota_data(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_ota_finalize(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_rollback(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_dfu(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_crash_dump(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);

s40_gatt_status_t s40_op_smart_anc_set_cfg(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_smart_anc_get_cfg(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_smart_anc_get_telem(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
s40_gatt_status_t s40_op_fit_calib_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);

#endif /* S40_PROTO_GATT_OPS_PRIV_H */
