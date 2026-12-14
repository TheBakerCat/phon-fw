/*
 * Phon S40 Firmware — GATT PEQ, OTA, DFU & Crash Handlers
 *
 * Implements opcodes 0x10..0x13 (64-band float PEQ) and 0x30..0x35 (Dual-Bank
 * OTA, XIP-safe rollback, MaskROM DFU, and 0x1F4000 crash readout).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "gatt_ops_priv.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/crash_store.h"
#include "phon/bsp/led_probe.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/usb_console.h"
#include "phon/hal/flash.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

static inline float rd_f32(const uint8_t *p, bool *out_finite)
{
    uint32_t bits = phon_wire_rd_le32(p);
    *out_finite = (((bits >> 23u) & 0xFFu) != 0xFFu);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

phon_gatt_status_t phon_op_peq_preamp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 8u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    bool fl = false, fr = false;
    float pl = rd_f32(&p[0], &fl), pr = rd_f32(&p[4], &fr);
    if (!fl || !fr || pl < -36.0f || pl > 18.0f || pr < -36.0f || pr > 18.0f ||
        phon_peq_set_preamp(pl, pr) != 0) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_peq_batch(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen < (1u + PHON_GATT_PEQ_WIRE_BAND_BYTES)) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    uint8_t cnt = p[0];
    if (cnt == 0u || cnt > PHON_GATT_PEQ_MAX_BATCH_PER_PACKET ||
        plen != (uint16_t)(1u + (uint16_t)cnt * PHON_GATT_PEQ_WIRE_BAND_BYTES)) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    for (uint8_t i = 0u; i < cnt; i++) {
        const uint8_t *b = &p[1u + (uint16_t)i * PHON_GATT_PEQ_WIRE_BAND_BYTES];
        bool f1 = false, f2 = false, f3 = false;
        float fc = rd_f32(&b[4], &f1), q = rd_f32(&b[8], &f2), g = rd_f32(&b[12], &f3);
        if (b[0] >= PHON_PEQ_MAX_BANDS || b[1] < 1u || b[1] > 3u || b[3] > 7u ||
            !f1 || !f2 || !f3 || fc < 5.0f || fc > 48000.0f ||
            q <= 0.02f || q > 40.0f || g < -40.0f || g > 40.0f) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        phon_peq_band_t band = { (b[2] != 0u) ? 1u : 0u, b[3], fc, q, g };
        if (phon_peq_set_band(b[1], b[0], &band) != 0) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    }
    r[(*rl)++] = cnt;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_peq_commit(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 0u && plen != 4u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    uint32_t sr = (plen == 4u) ? phon_wire_rd_le32(&p[0]) : 0u;
    if (sr == 0u) { sr = phon_bt_audio_get_sample_rate_hz(); }
    if (sr < 8000u || sr > 192000u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const int rc = phon_audio_router_sync_peq(sr);
    if (rc == PHON_ERR_ARG) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    if (rc == PHON_ERR_BUSY) { return PHON_GATT_STATUS_ERR_STATE; }
    if (rc != PHON_OK) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    phon_wire_wr_le32(&r[*rl], phon_peq_get_sample_rate()); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

extern void phon_studio_persist_driver_comp(bool enabled);

phon_gatt_status_t phon_op_peq_comp(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const bool en = p[0] != 0u;
    if (phon_peq_is_studio_mode_active()) {
        const bool prev_base = phon_studio_get_driver_comp_enabled();
        phon_studio_notify_driver_comp_changed(en);
        const int rc = phon_audio_router_sync_peq(phon_peq_get_sample_rate());
        if (rc != PHON_OK && rc != PHON_ERR_NOSUP) {
            phon_studio_notify_driver_comp_changed(prev_base);
            if (rc == PHON_ERR_ARG) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
            if (rc == PHON_ERR_BUSY) { return PHON_GATT_STATUS_ERR_STATE; }
            return PHON_GATT_STATUS_ERR_HW_FAIL;
        }
        phon_studio_persist_driver_comp(en);
        r[(*rl)++] = en ? 1u : 0u;
        return PHON_GATT_STATUS_OK;
    }
    const bool previous = phon_peq_get_driver_comp_enabled();
    if (en != previous) {
        if (phon_peq_set_driver_comp_enabled(en) != PHON_OK) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        const int rc = phon_audio_router_sync_peq(phon_peq_get_sample_rate());
        if (rc != PHON_OK) {
            (void)phon_peq_set_driver_comp_enabled(previous);
            if (rc == PHON_ERR_ARG) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
            if (rc == PHON_ERR_BUSY) { return PHON_GATT_STATUS_ERR_STATE; }
            return PHON_GATT_STATUS_ERR_HW_FAIL;
        }
        phon_studio_persist_driver_comp(en);
    }
    r[(*rl)++] = en ? 1u : 0u;
    return PHON_GATT_STATUS_OK;
}

/* A complete manifest stays immutable while app_core prepares the bank. */
static struct {
    bool queued;
    bool opened;
    uint16_t length;
    uint8_t manifest[103];
    volatile phon_gatt_status_t status;
} g_prepare = { .status = PHON_GATT_STATUS_ERR_STATE };

bool phon_gatt_ota_is_busy(void)
{
    bool active = false;
    phon_gatt_get_ota_progress(NULL, NULL, &active);
    return active ||
           (g_prepare.status == PHON_GATT_STATUS_PENDING) ||
           phon_ota_finalize_is_busy_irqsafe();
}

void phon_gatt_ota_prepare_reset(void)
{
    memset(&g_prepare, 0, sizeof(g_prepare));
    g_prepare.status = PHON_GATT_STATUS_ERR_STATE;
}

void phon_gatt_ota_prepare_poll(void)
{
    if (!phon_hal_ota_job_lock()) { return; }
    const bool queued = g_prepare.queued;
    g_prepare.queued = false;
    phon_hal_ota_job_unlock();
    if (!queued) {
        (void)phon_ota_data_poll();
        return;
    }

    const uint8_t *p = g_prepare.manifest;
    const bool has_sig = ((p[6] & 0x01u) != 0u) && g_prepare.length == sizeof(g_prepare.manifest);
    const int rc = phon_ota_begin(phon_wire_rd_le32(p), phon_wire_rd_le16(&p[4]),
                                 &p[7], has_sig ? &p[39] : NULL);
    phon_gatt_status_t status = PHON_GATT_STATUS_OK;
    if (rc == PHON_OK) {
        phon_ota_set_staged_writes(true);
    } else if (rc == PHON_ERR_BUSY || rc == PHON_ERR_STATE) {
        status = PHON_GATT_STATUS_ERR_STATE;
    } else if (rc == PHON_ERR_IO) {
        status = PHON_GATT_STATUS_ERR_HW_FAIL;
    } else if (rc != PHON_OK) {
        status = PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    if (phon_hal_ota_job_lock()) {
        g_prepare.status = status;
        phon_hal_ota_job_unlock();
    }
}

phon_gatt_status_t phon_op_ota_begin(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen == 1u && p[0] == 0xABu) {
        if (!phon_hal_ota_job_lock()) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
        phon_gatt_ota_session_close();
        g_prepare.queued = false;
        g_prepare.opened = false;
        g_prepare.length = 0u;
        g_prepare.status = PHON_GATT_STATUS_ERR_STATE;
        phon_hal_ota_job_unlock();
        return PHON_GATT_STATUS_OK;
    }
    if (plen != 0u && plen != 39u && plen != sizeof(g_prepare.manifest)) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    if (plen != 0u && phon_ota_finalize_status() == PHON_ERR_BUSY) {
        return PHON_GATT_STATUS_ERR_STATE;
    }
    if (!phon_hal_ota_job_lock()) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    if (plen != 0u) {
        if (g_prepare.status == PHON_GATT_STATUS_PENDING) {
            phon_hal_ota_job_unlock();
            return PHON_GATT_STATUS_ERR_STATE;
        }
        phon_gatt_ota_session_close();
        memcpy(g_prepare.manifest, p, plen);
        g_prepare.length = plen;
        g_prepare.opened = false;
        g_prepare.queued = true;
        g_prepare.status = PHON_GATT_STATUS_PENDING;
    } else if (g_prepare.status == PHON_GATT_STATUS_OK && !g_prepare.opened) {
        phon_gatt_ota_session_start(phon_wire_rd_le32(g_prepare.manifest));
        g_prepare.opened = true;
    }
    const phon_gatt_status_t status = g_prepare.status;
    phon_hal_ota_job_unlock();
    if (status != PHON_GATT_STATUS_OK) { return status; }

    phon_wire_wr_le16(&r[*rl], (uint16_t)PHON_GATT_OTA_WINDOW_BYTES); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], (uint16_t)PHON_GATT_OTA_MAX_CHUNK_BYTES); *rl += 2u;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_ota_data(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    uint32_t cur_off = 0u; bool active = false;
    phon_gatt_get_ota_progress(&cur_off, NULL, &active);
    if (plen <= 4u || !active || phon_wire_rd_le32(&p[0]) != cur_off) {
        return PHON_GATT_STATUS_ERR_STATE;
    }
    const int rc = phon_gatt_handle_ota_stream(&p[4], (uint16_t)(plen - 4u));
    if (rc == PHON_ERR_BUSY) {
        return PHON_GATT_STATUS_PENDING;
    }
    if (rc != 0) {
        return PHON_GATT_STATUS_ERR_HW_FAIL;
    }
    phon_gatt_get_ota_progress(&cur_off, NULL, NULL);
    phon_wire_wr_le32(&r[*rl], cur_off); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_ota_finalize(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)p;
    if (plen != 0u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    uint32_t rx_off = 0u, total = 0u; bool active = false;
    phon_gatt_get_ota_progress(&rx_off, &total, &active);
    if (total == 0u || rx_off != total) { return PHON_GATT_STATUS_ERR_STATE; }
    if (active) {
        phon_proto_kv_request_urgent_flush();
        const int rc = phon_ota_finalize_start();
        phon_gatt_ota_session_close();
        return rc == PHON_OK ? PHON_GATT_STATUS_PENDING : PHON_GATT_STATUS_ERR_HW_FAIL;
    }
    const int rc = phon_ota_finalize_status();
    if (rc == PHON_ERR_BUSY) { return PHON_GATT_STATUS_PENDING; }
    if (rc == PHON_ERR_STATE) { return PHON_GATT_STATUS_ERR_STATE; }
    if (rc != PHON_OK) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    phon_wire_wr_le32(&r[*rl], rx_off); *rl += 4u;
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_rollback(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 4u || phon_wire_rd_le32(&p[0]) != PHON_OTA_ROLLBACK_MAGIC_LE) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_proto_kv_flush_now();
    return (phon_ota_force_rollback() == 0) ? PHON_GATT_STATUS_OK : PHON_GATT_STATUS_ERR_STATE;
}

phon_gatt_status_t phon_op_dfu(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 4u || phon_wire_rd_le32(&p[0]) != PHON_MASKROM_DFU_MAGIC_LE) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_proto_kv_flush_now();
    (void)phon_cues_play(PHON_CUE_DFU_OR_OTA, true);
    phon_hal_pm_reboot_maskrom_dfu();
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_crash_dump(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen == 1u) {
        if (p[0] == PHON_CRASH_CMD_CLEAR) {
            phon_crash_clear();
            phon_wire_wr_le16(&r[*rl], 0u); *rl += 2u;
            phon_wire_wr_le16(&r[*rl], 0u); *rl += 2u;
            return PHON_GATT_STATUS_OK;
        }
        if (p[0] == PHON_CRASH_CMD_MARK_READ) {
            phon_crash_mark_read();
            uint16_t total = (uint16_t)((uint32_t)phon_crash_slot_count() * (uint32_t)sizeof(phon_crash_record_t));
            phon_wire_wr_le16(&r[*rl], total); *rl += 2u;
            phon_wire_wr_le16(&r[*rl], 0u); *rl += 2u;
            return PHON_GATT_STATUS_OK;
        }
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    if (plen != 0u && plen != 4u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }

    uint16_t off = (plen == 4u) ? phon_wire_rd_le16(&p[0]) : 0u;
    uint16_t req = (plen == 4u) ? phon_wire_rd_le16(&p[2]) : 256u;
    if (plen == 4u && off == 0xFFFFu && req == 0xFFFFu) {
        phon_crash_clear();
        phon_wire_wr_le16(&r[*rl], 0u); *rl += 2u;
        phon_wire_wr_le16(&r[*rl], 0u); *rl += 2u;
        return PHON_GATT_STATUS_OK;
    }
    if (req > (PHON_GATT_MAX_PAYLOAD - 5u)) { req = (uint16_t)(PHON_GATT_MAX_PAYLOAD - 5u); }

    uint32_t total_u32 = 0u;
    int got = phon_crash_read_all(&r[*rl + 4u], req, off, &total_u32);
    uint16_t total = (total_u32 > 0xFFFFu) ? 0xFFFFu : (uint16_t)total_u32;
    uint16_t slice = (got > 0) ? (uint16_t)got : 0u;
    phon_wire_wr_le16(&r[*rl], total); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], slice); *rl += 2u;
    *rl += slice;
    if (total > 0u && ((uint32_t)off + (uint32_t)slice) >= (uint32_t)total) {
        phon_crash_mark_read();
    }
    return PHON_GATT_STATUS_OK;
}

static void encode_hw1_power_snap(const phon_hw1_power_snap_t *pwr, uint8_t *r, uint16_t *rl)
{
    phon_wire_wr_le32(&r[*rl], pwr->sys_hz); *rl += 4u;
    phon_wire_wr_le32(&r[*rl], pwr->lsb_hz); *rl += 4u;
    phon_wire_wr_le16(&r[*rl], (uint16_t)pwr->hsb_sel); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], (uint16_t)pwr->hsb_div); *rl += 2u;
    phon_wire_wr_le32(&r[*rl], pwr->dcdc_reg); *rl += 4u;
    r[(*rl)++] = pwr->dcdc_type;
    r[(*rl)++] = pwr->ana_read;
    r[(*rl)++] = pwr->lp_sel;
    r[(*rl)++] = pwr->flags;
    r[(*rl)++] = pwr->lp_target_total;
    r[(*rl)++] = pwr->lp_locks_active;
    memcpy(&r[*rl], pwr->active_locks, sizeof(pwr->active_locks));
    *rl += (uint16_t)sizeof(pwr->active_locks);
}

phon_gatt_status_t phon_op_hw1_probe(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    uint8_t act = (plen == 0u) ? PHON_HW1_ACT_GET_RESULT : p[0];

    if (act == PHON_HW1_ACT_START_PROBE) {
        if (plen != 1u && plen != 3u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        uint32_t dur_ms = (plen == 3u) ? (uint32_t)phon_wire_rd_le16(&p[1]) : PHON_HW1_DEFAULT_DURATION_MS;
        int rc = phon_hw1_probe_request_async(dur_ms);
        return (rc == PHON_OK) ? PHON_GATT_STATUS_PENDING : PHON_GATT_STATUS_ERR_STATE;
    }

    if (act == PHON_HW1_ACT_GET_POWER) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        phon_hw1_power_snap_t pwr;
        (void)phon_hw1_probe_capture_power(&pwr);
        encode_hw1_power_snap(&pwr, r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_HW1_ACT_GET_RESULT) {
        if (plen > 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        if (phon_hw1_probe_is_running()) { return PHON_GATT_STATUS_PENDING; }
        phon_hw1_probe_result_t res;
        memset(&res, 0, sizeof(res));
        if (!phon_hw1_probe_get_last(&res)) {
            (void)phon_hw1_probe_capture_power(&res.pwr);
        }
        r[(*rl)++] = (uint8_t)((res.valid ? 0x01u : 0x00u) | (res.imu_ok ? 0x02u : 0x00u));
        r[(*rl)++] = res.imu_addr;
        r[(*rl)++] = res.imu_who_am_i;
        r[(*rl)++] = res.led_tested_count;
        phon_wire_wr_le16(&r[*rl], (uint16_t)(res.elapsed_ms > 0xFFFFu ? 0xFFFFu : res.elapsed_ms)); *rl += 2u;
        phon_wire_wr_le16(&r[*rl], res.gpio_pu_init_mask); *rl += 2u;
        phon_wire_wr_le16(&r[*rl], res.gpio_pd_init_mask); *rl += 2u;
        phon_wire_wr_le16(&r[*rl], res.gpio_changed_mask); *rl += 2u;
        for (size_t i = 0u; i < PHON_HW1_TOUCH_CANDIDATE_COUNT; i++) {
            phon_wire_wr_le16(&r[*rl], res.gpio_toggles[i]); *rl += 2u;
        }
        for (size_t c = 0u; c < PHON_HW1_LPCTMU_CH_COUNT; c++) {
            r[(*rl)++] = res.lpctmu[c].pin;
            r[(*rl)++] = res.lpctmu[c].ch;
            phon_wire_wr_le16(&r[*rl], res.lpctmu[c].base_khz); *rl += 2u;
            phon_wire_wr_le16(&r[*rl], res.lpctmu[c].min_khz); *rl += 2u;
            phon_wire_wr_le16(&r[*rl], res.lpctmu[c].max_khz); *rl += 2u;
            phon_wire_wr_le16(&r[*rl], res.lpctmu[c].max_delta_khz); *rl += 2u;
        }
        encode_hw1_power_snap(&res.pwr, r, rl);
        return PHON_GATT_STATUS_OK;
    }

    return PHON_GATT_STATUS_ERR_INVALID_ARG;
}

phon_gatt_status_t phon_op_switch_bank(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    (void)r; (void)rl;
    if (plen != 5u || (p[0] != 1u && p[0] != 2u) ||
        phon_wire_rd_le32(&p[1]) != PHON_SWITCH_BANK_MAGIC_LE) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    const uint8_t target_bank = p[0];
    uint8_t prev_active = 1u;
    phon_ota_get_bank_status(&prev_active, NULL, NULL, NULL, NULL);
    const int rc = phon_ota_switch_to_bank(target_bank);
    if (rc == PHON_ERR_ARG) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    if (rc == PHON_ERR_IO)  { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    if (rc != PHON_OK)      { return PHON_GATT_STATUS_ERR_STATE; }
    phon_proto_kv_flush_now();
    if (target_bank != prev_active) {
        phon_hal_pm_reboot_system();
    }
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_read_device_logs(const uint8_t *p, uint16_t plen, uint8_t *r, uint16_t *rl)
{
    if (plen != 0u && plen != 4u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }

    const uint16_t off = (plen == 4u) ? phon_wire_rd_le16(&p[0]) : 0u;
    uint16_t req = (plen == 4u) ? phon_wire_rd_le16(&p[2]) : 256u;
    if (req > (PHON_GATT_MAX_PAYLOAD - 5u)) { req = (uint16_t)(PHON_GATT_MAX_PAYLOAD - 5u); }

    uint32_t total_u32 = 0u;
    const uint32_t got = phon_log_read_snapshot(off, (char *)&r[*rl + 4u], req, &total_u32);
    const uint16_t total = (total_u32 > 0xFFFFu) ? 0xFFFFu : (uint16_t)total_u32;
    const uint16_t slice = (got <= 0xFFFFu) ? (uint16_t)got : 0xFFFFu;
    phon_wire_wr_le16(&r[*rl], total); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], slice); *rl += 2u;
    *rl += slice;
    return PHON_GATT_STATUS_OK;
}
