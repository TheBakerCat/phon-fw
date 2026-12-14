/*
 * Shared internal helpers across GATT opcode units inside phon_proto.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_PROTO_GATT_OPS_H
#define PHON_PROTO_GATT_OPS_H

#include <stdbool.h>
#include <stdint.h>

#include "phon/proto/smart_anc_wire.h"

void phon_proto_kv_stage_smart_anc(const uint8_t wire_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES]);
bool phon_smart_anc_apply_wire_cfg(const uint8_t wire_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES]);

#endif /* PHON_PROTO_GATT_OPS_H */
