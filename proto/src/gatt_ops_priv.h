/*
 * Internal opcode handler declarations shared between gatt_dispatcher.c and
 * gatt_ops_peq_ota.c inside phon_proto.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_PROTO_GATT_OPS_PRIV_H
#define PHON_PROTO_GATT_OPS_PRIV_H

#include "phon/proto/gatt_router.h"

typedef phon_gatt_status_t (*phon_op_fn_t)(const uint8_t *p, uint16_t plen,
                                         uint8_t *rsp, uint16_t *rsp_len);

phon_gatt_status_t phon_op_peq_preamp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_peq_batch(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_peq_commit(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_peq_comp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_peq_studio_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_psycho_cfg(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_convolver_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_sleep_and_periph_cfg(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_multipoint_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_pairing_proto_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_find_my_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
void phon_studio_fx_reset(void);
void phon_studio_notify_driver_comp_changed(bool enabled);
bool phon_studio_get_driver_comp_enabled(void);
void phon_proto_kv_mark_anc_dirty(void);
void phon_proto_kv_mark_cue_dirty(void);
void phon_proto_kv_mark_bt_mode_dirty(void);
void phon_proto_kv_mark_device_name_dirty(void);

void phon_gatt_ota_prepare_reset(void);
phon_gatt_status_t phon_op_ota_begin(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_ota_data(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_ota_finalize(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_rollback(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_dfu(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_crash_dump(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_hw1_probe(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_switch_bank(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_read_device_logs(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);

phon_gatt_status_t phon_op_smart_anc_set_cfg(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_smart_anc_get_cfg(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_smart_anc_get_telem(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);
phon_gatt_status_t phon_op_fit_calib_cmd(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl);

#endif /* PHON_PROTO_GATT_OPS_PRIV_H */
