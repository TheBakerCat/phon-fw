/*
 * Phon S40 Firmware — GATT Smart ANC v2 & Fit Calibration Ops
 *
 * Implements opcodes 0x21..0x24 (Smart ANC config/telemetry & Fit seal check).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "gatt_ops_priv.h"
#include "phon/proto/gatt_ops.h"
#include "phon/services/smart_anc.h"
#include "phon/hal/types.h"

static void pack_smart_anc_cfg(const phon_smart_anc_cfg_t *c, uint8_t *out)
{
    out[0] = c->quiet_room_mode;
    phon_wire_wr_le16(&out[1], c->manual_ff_q14);
    phon_wire_wr_le16(&out[3], c->manual_fb_q14);
    out[5] = c->quiet_min_fb_pct;
    out[6] = c->wind_mode;
    out[7] = c->wind_sens;
    out[8] = c->hood_mode;
    out[9] = c->hood_sens;
    out[10] = c->anti_shock_en;
    out[11] = c->anti_shock_sens;
    out[12] = c->hum_en;
    phon_wire_wr_le16(&out[13], c->hum_interval_ms);
    out[15] = c->hum_max_boost_db_x10;
    out[16] = c->hum_q_x10;
    out[17] = c->trans_profile;
    phon_wire_wr_le16(&out[18], c->trans_gain_q14);
    out[20] = c->speak_to_chat_en;
    out[21] = c->speak_sens;
    out[22] = c->speak_hold_s;
    out[23] = c->speak_duck_pct;
}

static void unpack_smart_anc_cfg(const uint8_t *p, phon_smart_anc_cfg_t *c)
{
    c->quiet_room_mode      = p[0];
    c->manual_ff_q14        = phon_wire_rd_le16(&p[1]);
    c->manual_fb_q14        = phon_wire_rd_le16(&p[3]);
    c->quiet_min_fb_pct     = p[5];
    c->wind_mode            = p[6];
    c->wind_sens            = p[7];
    c->hood_mode            = p[8];
    c->hood_sens            = p[9];
    c->anti_shock_en        = (p[10] != 0u) ? 1u : 0u;
    c->anti_shock_sens      = p[11];
    c->hum_en               = (p[12] != 0u) ? 1u : 0u;
    c->hum_interval_ms      = phon_wire_rd_le16(&p[13]);
    c->hum_max_boost_db_x10 = p[15];
    c->hum_q_x10            = p[16];
    c->trans_profile        = p[17];
    c->trans_gain_q14       = phon_wire_rd_le16(&p[18]);
    c->speak_to_chat_en     = (p[20] != 0u) ? 1u : 0u;
    c->speak_sens           = p[21];
    c->speak_hold_s         = p[22];
    c->speak_duck_pct       = p[23];
}

void phon_smart_anc_pack_telem_wire(const phon_smart_anc_telem_t *t, uint8_t *out)
{
    phon_wire_wr_le16(&out[0], t->eff_ff_q14);
    phon_wire_wr_le16(&out[2], t->eff_fb_q14);
    out[4] = (uint8_t)t->ambient_lf_db;
    out[5] = (uint8_t)t->ambient_hf_db;
    out[6] = t->wind_level_pct;
    out[7] = t->hood_level_pct;
    phon_wire_wr_le16(&out[8], t->hum_freq_hz);
    out[10] = t->hum_prominence_db_x10;
    out[11] = t->state_flags;
    out[12] = t->seal_l_pct;
    out[13] = t->seal_r_pct;
    phon_wire_wr_le16(&out[14], (uint16_t)t->leak_l_db_x10);
    phon_wire_wr_le16(&out[16], (uint16_t)t->leak_r_db_x10);
    out[18] = t->fit_comp_l_db_x10;
    out[19] = t->fit_comp_r_db_x10;
    phon_wire_wr_le32(&out[20], t->dma_frames);
}

bool phon_smart_anc_apply_wire_cfg(const uint8_t wire_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES])
{
    if (wire_cfg == NULL) {
        return false;
    }
    phon_smart_anc_cfg_t cfg;
    unpack_smart_anc_cfg(wire_cfg, &cfg);
    return phon_smart_anc_set_cfg(&cfg) == PHON_OK;
}

phon_gatt_status_t phon_op_smart_anc_set_cfg(const uint8_t *p, uint16_t plen,
                                           uint8_t *r, uint16_t *rl)
{
    if (plen != PHON_SMART_ANC_CFG_WIRE_BYTES) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_smart_anc_cfg_t cfg;
    unpack_smart_anc_cfg(p, &cfg);
    if (phon_smart_anc_set_cfg(&cfg) != PHON_OK) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_smart_anc_get_cfg(&cfg);
    pack_smart_anc_cfg(&cfg, &r[*rl]);
    phon_proto_kv_stage_smart_anc(&r[*rl]);
    *rl += PHON_SMART_ANC_CFG_WIRE_BYTES;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_smart_anc_get_cfg(const uint8_t *p, uint16_t plen,
                                           uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_get_cfg(&cfg);
    pack_smart_anc_cfg(&cfg, &r[*rl]);
    *rl += PHON_SMART_ANC_CFG_WIRE_BYTES;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_smart_anc_get_telem(const uint8_t *p, uint16_t plen,
                                             uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_smart_anc_telem_t t;
    phon_smart_anc_get_telem(&t);
    phon_smart_anc_pack_telem_wire(&t, &r[*rl]);
    *rl += PHON_SMART_ANC_TELEM_WIRE_BYTES;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_fit_calib_cmd(const uint8_t *p, uint16_t plen,
                                       uint8_t *r, uint16_t *rl)
{
    if (plen != PHON_FIT_CALIB_CMD_WIRE_BYTES || p[0] > (uint8_t)PHON_FIT_ACT_RESET_REF) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_fit_calib_status_t st;
    int rc = phon_fit_calib_cmd(p[0], p[1] != 0u, p[2], &st);
    if (rc == PHON_ERR_ARG) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    if (rc != PHON_OK) {
        return PHON_GATT_STATUS_ERR_STATE;
    }
    uint8_t *out = &r[*rl];
    out[0] = st.fit_state;
    out[1] = (uint8_t)((st.ref_valid ? PHON_FIT_RSP_FLAG_REF_VALID : 0u) |
                       (st.comp_enabled ? PHON_FIT_RSP_FLAG_COMP_ENABLED : 0u));
    out[2] = st.max_boost_db_x10;
    out[3] = st.seal_l_pct;
    out[4] = st.seal_r_pct;
    out[5] = 0u;
    phon_wire_wr_le16(&out[6], (uint16_t)st.leak_l_db_x10);
    phon_wire_wr_le16(&out[8], (uint16_t)st.leak_r_db_x10);
    out[10] = st.comp_l_db_x10;
    out[11] = st.comp_r_db_x10;
    *rl += PHON_FIT_CALIB_RSP_WIRE_BYTES;
    return PHON_GATT_STATUS_OK;
}
