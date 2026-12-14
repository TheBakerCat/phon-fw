/*
 * Shared internal helpers across GATT opcode units inside s40_proto.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef S40_PROTO_GATT_OPS_H
#define S40_PROTO_GATT_OPS_H

#include <stdbool.h>
#include <stdint.h>

#include "phon/proto/smart_anc_wire.h"

void s40_proto_kv_stage_smart_anc(const uint8_t wire_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES]);
bool s40_smart_anc_apply_wire_cfg(const uint8_t wire_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES]);

#endif /* S40_PROTO_GATT_OPS_H */
