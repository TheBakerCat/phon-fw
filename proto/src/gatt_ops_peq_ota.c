/*
 * Haylou S40 Clean-Slate Open Firmware — GATT PEQ, OTA, DFU & Crash Handlers
 *
 * Implements opcodes 0x10..0x13 (64-band float PEQ) and 0x30..0x35 (Dual-Bank
 * OTA, XIP-safe rollback, MaskROM DFU, and 0x1F4000 crash readout).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "gatt_ops_priv.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/crash_store.h"
#include "s40/services/ota_dualbank.h"
#include "s40/hal/pm.h"

#include <string.h>

static inline float rd_f32(const uint8_t *p, bool *out_finite)
{
    uint32_t bits = s40_wire_rd_le32(p);
    *out_finite = (((bits >> 23u) & 0xFFu) != 0xFFu);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

s40_gatt_status_t s40_op_peq_preamp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 8u) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    bool fl = false, fr = false;
    float pl = rd_f32(&p[0], &fl), pr = rd_f32(&p[4], &fr);
    if (!fl || !fr || pl < -36.0f || pl > 18.0f || pr < -36.0f || pr > 18.0f ||
        s40_peq_set_preamp(pl, pr) != 0) {
        return S40_GATT_STATUS_ERR_INVALID_ARG;
    }
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_peq_batch(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen < (1u + S40_GATT_PEQ_WIRE_BAND_BYTES)) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    uint8_t cnt = p[0];
    if (cnt == 0u || cnt > S40_GATT_PEQ_MAX_BATCH_PER_PACKET ||
        plen != (uint16_t)(1u + (uint16_t)cnt * S40_GATT_PEQ_WIRE_BAND_BYTES)) {
        return S40_GATT_STATUS_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0u; i < cnt; i++) {
        const uint8_t *b = &p[1u + (uint16_t)i * S40_GATT_PEQ_WIRE_BAND_BYTES];
        bool f1 = false, f2 = false, f3 = false;
        float fc = rd_f32(&b[4], &f1), q = rd_f32(&b[8], &f2), g = rd_f32(&b[12], &f3);
        if (b[0] >= S40_PEQ_MAX_BANDS || b[1] < 1u || b[1] > 3u || b[3] > 7u ||
            !f1 || !f2 || !f3 || fc < 5.0f || fc > 48000.0f ||
            q <= 0.02f || q > 40.0f || g < -40.0f || g > 40.0f) {
            return S40_GATT_STATUS_ERR_INVALID_ARG;
        }
        s40_peq_band_t band = { (b[2] != 0u) ? 1u : 0u, b[3], fc, q, g };
        if (s40_peq_set_band(b[1], b[0], &band) != 0) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    }
    r[(*rl)++] = cnt;
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_peq_commit(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 0u && plen != 4u) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    uint32_t sr = (plen == 4u) ? s40_wire_rd_le32(&p[0]) : 0u;
    if (sr == 0u) { sr = s40_bt_audio_get_sample_rate_hz(); }
    if (s40_audio_router_sync_peq(sr) != 0) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    s40_wire_wr_le32(&r[*rl], sr); *rl += 4u;
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_peq_comp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 1u) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    bool en = (p[0] != 0u);
    if (s40_peq_set_driver_comp_enabled(en) != 0 ||
        s40_audio_router_sync_peq(s40_peq_get_sample_rate()) != 0) {
        return S40_GATT_STATUS_ERR_HW_FAIL;
    }
    r[(*rl)++] = en ? 1u : 0u;
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_ota_begin(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 39u && plen != 103u) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    uint32_t sz = s40_wire_rd_le32(&p[0]);
    bool has_sig = ((p[6] & 0x01u) != 0u) && (plen == 103u);
    s40_gatt_ota_session_close();
    if (s40_ota_begin(sz, s40_wire_rd_le16(&p[4]), &p[7], has_sig ? &p[39] : NULL) != 0) {
        return S40_GATT_STATUS_ERR_INVALID_ARG;
    }
    s40_gatt_ota_session_start(sz);
    s40_wire_wr_le16(&r[*rl], (uint16_t)S40_GATT_OTA_WINDOW_BYTES); *rl += 2u;
    s40_wire_wr_le16(&r[*rl], (uint16_t)S40_GATT_OTA_MAX_CHUNK_BYTES); *rl += 2u;
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_ota_data(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    uint32_t cur_off = 0u; bool active = false;
    s40_gatt_get_ota_progress(&cur_off, NULL, &active);
    if (plen <= 4u || !active || s40_wire_rd_le32(&p[0]) != cur_off) {
        return S40_GATT_STATUS_ERR_STATE;
    }
    if (s40_gatt_handle_ota_stream(&p[4], (uint16_t)(plen - 4u)) != 0) {
        return S40_GATT_STATUS_ERR_HW_FAIL;
    }
    s40_gatt_get_ota_progress(&cur_off, NULL, NULL);
    s40_wire_wr_le32(&r[*rl], cur_off); *rl += 4u;
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_ota_finalize(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    uint32_t rx_off = 0u, total = 0u; bool active = false;
    s40_gatt_get_ota_progress(&rx_off, &total, &active);
    if (!active || rx_off != total) { return S40_GATT_STATUS_ERR_STATE; }
    s40_gatt_ota_session_close();
    if (s40_ota_finalize_and_arm_tentative() != 0) { return S40_GATT_STATUS_ERR_HW_FAIL; }
    s40_wire_wr_le32(&r[*rl], rx_off); *rl += 4u;
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_rollback(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 4u || s40_wire_rd_le32(&p[0]) != S40_OTA_ROLLBACK_MAGIC_LE) {
        return S40_GATT_STATUS_ERR_INVALID_ARG;
    }
    return (s40_ota_force_rollback() == 0) ? S40_GATT_STATUS_OK : S40_GATT_STATUS_ERR_STATE;
}

s40_gatt_status_t s40_op_dfu(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 4u || s40_wire_rd_le32(&p[0]) != S40_MASKROM_DFU_MAGIC_LE) {
        return S40_GATT_STATUS_ERR_INVALID_ARG;
    }
    (void)s40_cues_play(S40_CUE_DFU_OR_OTA, true);
    s40_hal_pm_reboot_maskrom_dfu();
    return S40_GATT_STATUS_OK;
}

s40_gatt_status_t s40_op_crash_dump(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 0u && plen != 4u) { return S40_GATT_STATUS_ERR_INVALID_ARG; }
    uint16_t off = (plen == 4u) ? s40_wire_rd_le16(&p[0]) : 0u;
    uint16_t req = (plen == 4u) ? s40_wire_rd_le16(&p[2]) : 256u;
    if (req > (S40_GATT_MAX_PAYLOAD - 5u)) { req = (uint16_t)(S40_GATT_MAX_PAYLOAD - 5u); }
    uint8_t dump[128];
    int got = s40_crash_read_last(dump, sizeof(dump));
    uint16_t total = (got > 0) ? (uint16_t)got : 0u;
    uint16_t slice = (off < total) ? (uint16_t)(total - off) : 0u;
    if (slice > req) { slice = req; }
    s40_wire_wr_le16(&r[*rl], total); *rl += 2u;
    s40_wire_wr_le16(&r[*rl], slice); *rl += 2u;
    if (slice > 0u) { memcpy(&r[*rl], &dump[off], slice); *rl += slice; }
    return S40_GATT_STATUS_OK;
}
