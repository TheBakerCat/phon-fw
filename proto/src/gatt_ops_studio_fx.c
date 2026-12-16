/*
 * Phon S40 Firmware — Wave 2 GATT Studio, Psychoacoustics,
 * 48 kHz Convolver & Extended Peripheral Config Handlers
 *
 * Implements opcodes:
 *   - 0x14 PHON_OP_PEQ_STUDIO_CMD  (Fast 1-packet delta/flags + KV Save/Revert/Reset)
 *   - 0x15 PHON_OP_PSYCHO_CFG      (C1 Loudness, C2 BS2B+M/S, C3 Tube/Psycho-Bass)
 *   - 0x16 PHON_OP_CONVOLVER_CMD   (C4 48 kHz UPOLS Convolver, 0 B static .bss)
 *   - 0x20 PHON_OP_SLEEP_AND_GESTURE_CFG (Legacy 6 B + Extended 0 B GET / 16 B SET)
 *
 * Pure C11 with zero HAL/target #ifdefs (passes strict check_hal_isolation).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "gatt_ops_priv.h"
#include "phon/proto/gatt_ops.h"
#include "phon/dsp/convolver.h"
#include "phon/dsp/ir_loader.h"
#include "phon/dsp/peq_studio.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/flash.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/ecosystem.h"
#include "phon/services/led_mgr.h"
#include "phon/services/smart_sleep.h"
#include "phon/services/touch_mgr.h"
#include "phon/util/kv_store.h"

#include <stdlib.h>
#include <string.h>

#define PHON_CONV_MAX_WAV_BYTES      32768u

/* --- Little-endian float & CRC16-XMODEM helpers --- */

static inline float wire_rd_f32(const uint8_t *p, bool *out_finite)
{
    uint32_t bits = phon_wire_rd_le32(p);
    *out_finite = (((bits >> 23u) & 0xFFu) != 0xFFu);
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

static inline void wire_wr_f32(uint8_t *p, float val)
{
    uint32_t bits = 0u;
    memcpy(&bits, &val, sizeof(bits));
    phon_wire_wr_le32(p, bits);
}

static uint16_t crc16_xmodem_update(uint16_t crc, const uint8_t *data, size_t len)
{
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);
        for (uint8_t b = 0u; b < 8u; b++) {
            crc = ((crc & 0x8000u) != 0u) ? (uint16_t)((crc << 1u) ^ 0x1021u)
                                          : (uint16_t)(crc << 1u);
        }
    }
    return crc;
}

/* --- R1 Ping-Pong KV Store over HAL NOR Flash (0x0F9000..0x0FB000) ---
 * CRITICAL: Never call phon_kv_put/phon_kv_get synchronously inside BLE ATT
 * callbacks (Core 1 XIP stall causes EXCPT s=14 / LDAC underruns). GATT
 * handlers only mark dirty bits in RAM; app_core flushes via
 * phon_proto_kv_flush_poll(now_ms) after 2500 ms debounce. */

#define PHON_KV_KEY_ECOSYSTEM    0x0005u
#define PHON_KV_KEY_SMART_ANC    0x0006u
#define PHON_KV_KEY_ANC_CFG      0x0007u
#define PHON_KV_KEY_CUE_CFG      0x0008u
#define PHON_KV_KEY_BT_MODE      0x0009u
#define PHON_KV_KEY_DEVICE_NAME  0x000Au
#define PHON_KV_KEY_PNP_CFG      0x000Bu
#define PHON_KV_DIRTY_PEQ        (1u << 0)
#define PHON_KV_DIRTY_PSYCHO     (1u << 1)
#define PHON_KV_DIRTY_PERIPH     (1u << 2)
#define PHON_KV_DIRTY_ECO        (1u << 3)
#define PHON_KV_DIRTY_SMART_ANC  (1u << 4)
#define PHON_KV_DIRTY_ANC        (1u << 5)
#define PHON_KV_DIRTY_CUE        (1u << 6)
#define PHON_KV_DIRTY_BT_MODE    (1u << 7)
#define PHON_KV_DIRTY_DEV_NAME   (1u << 8)
#define PHON_KV_DIRTY_PNP_CFG    (1u << 9)
#define PHON_KV_DEBOUNCE_MS      1500u
#define PHON_KV_SAVE_URGENT_MS   100u

static phon_kv_t          g_kv;
static volatile uint32_t g_kv_dirty_mask = 0u;
static volatile uint32_t g_kv_dirty_since_ms = 0u;
static volatile bool     g_kv_flush_urgent = false;
static bool              g_saved_bt_mode_valid = false;
static uint8_t           g_saved_bt_mode = PHON_BT_MODE_CLASSIC_LDAC;
static uint8_t           g_psycho_kv_shadow[PHON_PSYCHO_CFG_WIRE_BYTES];
static uint8_t           g_periph_kv_shadow[PHON_PERIPH_CFG_EXT_WIRE_BYTES];
static uint8_t           g_smart_anc_kv_shadow[PHON_SMART_ANC_CFG_WIRE_BYTES];

static void kv_mark_dirty(uint32_t bit, bool urgent)
{
    phon_hal_proto_lock();
    g_kv_dirty_since_ms = phon_hal_uptime_ms();
    g_kv_dirty_mask |= bit;
    if (urgent) {
        g_kv_flush_urgent = true;
    }
    phon_hal_proto_unlock();
}

void phon_proto_kv_stage_smart_anc(const uint8_t wire_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES])
{
    if (wire_cfg == NULL) {
        return;
    }
    memcpy(g_smart_anc_kv_shadow, wire_cfg, sizeof(g_smart_anc_kv_shadow));
    kv_mark_dirty(PHON_KV_DIRTY_SMART_ANC, false);
}

void phon_proto_kv_mark_anc_dirty(void)
{
    kv_mark_dirty(PHON_KV_DIRTY_ANC, false);
}

void phon_proto_kv_mark_cue_dirty(void)
{
    kv_mark_dirty(PHON_KV_DIRTY_CUE, false);
}

void phon_proto_kv_mark_bt_mode_dirty(void)
{
    uint8_t mode = phon_bt_audio_get_mode();
    if (mode <= PHON_BT_MODE_AURACAST_BIS) {
        g_saved_bt_mode = mode;
        g_saved_bt_mode_valid = true;
        kv_mark_dirty(PHON_KV_DIRTY_BT_MODE, true);
    }
}

void phon_proto_kv_mark_device_name_dirty(void)
{
    kv_mark_dirty(PHON_KV_DIRTY_DEV_NAME, true);
}

void phon_proto_kv_mark_pnp_dirty(void)
{
    kv_mark_dirty(PHON_KV_DIRTY_PNP_CFG, true);
}

static bool kv_ensure_mounted(void);

void phon_proto_restore_saved_device_name(void)
{
    if (!kv_ensure_mounted()) {
        return;
    }
    char name_buf[PHON_DEVICE_NAME_MAX_BYTES + 1u];
    size_t len = 0u;
    if (phon_kv_get(&g_kv, PHON_KV_KEY_DEVICE_NAME, name_buf, PHON_DEVICE_NAME_MAX_BYTES, &len) == PHON_KV_OK &&
        len >= 1u && len <= PHON_DEVICE_NAME_MAX_BYTES) {
        name_buf[len] = '\0';
        (void)phon_hal_bt_set_device_name(name_buf);
    }
}

void phon_proto_restore_saved_pnp_id(void)
{
    if (!kv_ensure_mounted()) {
        return;
    }
    uint8_t buf[PHON_PNP_CFG_WIRE_BYTES];
    size_t len = 0u;
    if (phon_kv_get(&g_kv, PHON_KV_KEY_PNP_CFG, buf, sizeof(buf), &len) == PHON_KV_OK &&
        len == sizeof(buf) && buf[0] <= 1u) {
        phon_bt_pnp_cfg_t cfg;
        cfg.enabled          = (buf[0] != 0u);
        cfg.vendor_id_source = buf[1];
        cfg.vendor_id        = phon_wire_rd_le16(&buf[2]);
        cfg.product_id       = phon_wire_rd_le16(&buf[4]);
        cfg.version          = phon_wire_rd_le16(&buf[6]);
        (void)phon_hal_bt_set_pnp_id(&cfg);
    }
}

bool phon_proto_get_saved_bt_mode(uint8_t *out_mode)
{
    /* phon_app_init() runs before phon_br50_fx_init() -> phon_proto_restore_saved_configs().
     * Lazily mount KV and read PHON_KV_KEY_BT_MODE on demand so boot always restores it. */
    if (!g_saved_bt_mode_valid && kv_ensure_mounted()) {
        uint8_t bt_mode_byte = 0u;
        size_t len = 0u;
        if (phon_kv_get(&g_kv, PHON_KV_KEY_BT_MODE, &bt_mode_byte, sizeof(bt_mode_byte), &len) == PHON_KV_OK &&
            len == sizeof(bt_mode_byte) && bt_mode_byte <= PHON_BT_MODE_AURACAST_BIS) {
            g_saved_bt_mode = bt_mode_byte;
            g_saved_bt_mode_valid = true;
        }
    }
    if (!g_saved_bt_mode_valid) {
        return false;
    }
    if (out_mode != NULL) {
        *out_mode = g_saved_bt_mode;
    }
    return true;
}

static int kv_hal_read(void *ctx, uint32_t addr, uint8_t *out, size_t len)
{
    (void)ctx;
    return phon_hal_flash_read(addr, out, len);
}

static int kv_hal_erase_4k(void *ctx, uint32_t sector_addr)
{
    (void)ctx;
    return phon_hal_flash_erase_4k(sector_addr);
}

static int kv_hal_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
    (void)ctx;
    return phon_hal_flash_write(addr, data, len);
}

static const phon_kv_flash_ops_t k_kv_flash_ops = {
    .ctx      = NULL,
    .read     = kv_hal_read,
    .erase_4k = kv_hal_erase_4k,
    .write    = kv_hal_write,
};

static bool kv_ensure_mounted(void)
{
    if (g_kv.mounted) {
        return true;
    }
    return phon_kv_mount(&g_kv, &k_kv_flash_ops,
                        PHON_FLASH_KV_SECTOR_A_ADDR,
                        PHON_FLASH_KV_SECTOR_B_ADDR) == PHON_KV_OK;
}

/* --- Platform Audio FX Bridge --- */

static phon_audio_fx_ops_t g_fx_ops;
static bool               g_fx_ops_registered = false;

void phon_proto_register_audio_fx_ops(const phon_audio_fx_ops_t *ops)
{
    if (ops != NULL) {
        g_fx_ops = *ops;
        g_fx_ops_registered = true;
    } else {
        memset(&g_fx_ops, 0, sizeof(g_fx_ops));
        g_fx_ops_registered = false;
    }
}

/* --- B2: Fast Single-Packet PEQ Studio (0x14) --- */

static phon_peq_studio_t g_studio;
static bool             g_studio_ready = false;

/* BSS-backed rollback checkpoint (0 B stack) so working state never diverges on HW error */
static struct {
    phon_peq_studio_snapshot_t working;
    bool                      global_bypass;
    uint8_t                   solo_mode;
    uint8_t                   solo_slot;
    bool                      dirty;
} g_studio_rb;

static void studio_save_rollback(void)
{
    g_studio_rb.working       = g_studio.working;
    g_studio_rb.global_bypass = g_studio.global_bypass;
    g_studio_rb.solo_mode     = g_studio.solo_mode;
    g_studio_rb.solo_slot     = g_studio.solo_slot;
    g_studio_rb.dirty         = g_studio.dirty;
}

static void studio_restore_rollback(void)
{
    g_studio.working       = g_studio_rb.working;
    g_studio.global_bypass = g_studio_rb.global_bypass;
    g_studio.solo_mode     = g_studio_rb.solo_mode;
    g_studio.solo_slot     = g_studio_rb.solo_slot;
    g_studio.dirty         = g_studio_rb.dirty;
}

static void studio_place_base_at_tail(phon_peq_studio_t *st, bool base_enabled)
{
    /* Move stock BASE nodes to tail slots [54..63] so user wire indices 0..53 map 1:1. */
    phon_driver_band_desc_t stock[PHON_DRIVER_COMP_BANDS];
    const size_t cnt = phon_driver_curve_get_bands(stock, PHON_DRIVER_COMP_BANDS);
    (void)phon_peq_studio_clear_layer(st, PHON_PEQ_LAYER_BASE);
    const uint32_t base_start = (cnt < PHON_PEQ_MAX_BANDS) ? (uint32_t)(PHON_PEQ_MAX_BANDS - cnt) : 0u;
    size_t placed = 0u;
    for (uint32_t slot = base_start;
         slot < PHON_PEQ_MAX_BANDS && placed < cnt; slot++) {
        phon_peq_studio_node_t *n = &st->working.nodes[slot];
        n->used         = 1u;
        n->layer        = (uint8_t)PHON_PEQ_LAYER_BASE;
        n->channel_mask = PHON_PEQ_CH_BOTH;
        n->flags        = stock[placed].is_slope ? PHON_PEQ_NODE_FLAG_SLOPE_SHELF
                                                 : PHON_PEQ_NODE_FLAG_NONE;
        n->band.enabled = 1u;
        n->band.type    = stock[placed].type;
        n->band.freq_hz = stock[placed].freq_hz;
        n->band.q       = stock[placed].q_or_slope;
        n->band.gain_db = stock[placed].gain_db;
        placed++;
    }
    st->working.layer_enabled[PHON_PEQ_LAYER_BASE] = base_enabled ? 1u : 0u;
    st->working.layer_gain_db[PHON_PEQ_LAYER_BASE] = phon_driver_curve_global_gain_db();
}

static void studio_ensure_init(void)
{
    if (g_studio_ready) {
        return;
    }
    phon_peq_studio_init(&g_studio);
    studio_place_base_at_tail(&g_studio, phon_peq_get_driver_comp_enabled());
    g_studio.saved = g_studio.working;
    g_studio.dirty = false;
    g_studio_ready = true;
}

static uint32_t studio_target_sr(void)
{
    uint32_t sr = phon_hal_eq_output_rate();
    if (sr < 8000u || sr > 192000u) {
        sr = phon_bt_audio_get_sample_rate_hz();
    }
    if (sr < 8000u || sr > 192000u) {
        sr = phon_peq_get_sample_rate();
    }
    if (sr < 8000u || sr > 192000u) {
        sr = 48000u;
    }
    return sr;
}

static uint8_t studio_status_flags(void)
{
    uint8_t f = 0u;
    if (phon_peq_studio_get_bypass(&g_studio)) { f |= PHON_PEQ_STUDIO_RSP_BYPASS; }
    if (phon_peq_studio_get_auto_preamp_enabled(&g_studio)) { f |= PHON_PEQ_STUDIO_RSP_AUTO_PREAMP; }
    if (phon_peq_studio_is_dirty(&g_studio)) { f |= PHON_PEQ_STUDIO_RSP_DIRTY; }
    if (phon_peq_studio_get_layer_enabled(&g_studio, PHON_PEQ_LAYER_BASE)) {
        f |= PHON_PEQ_STUDIO_RSP_FACTORY_COMP;
    }
    return f;
}

static uint8_t studio_active_count(void)
{
    uint8_t cl = 0u, cr = 0u;
    phon_peq_studio_count_active_channels(&g_studio, &cl, &cr);
    return (cl > cr) ? cl : cr;
}

static phon_gatt_status_t studio_apply_to_hw(uint32_t *out_sr)
{
    const uint32_t sr = studio_target_sr();
    if (out_sr != NULL) { *out_sr = sr; }
    if (phon_peq_studio_apply_to_engine(&g_studio, sr) != 0) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    float pre_l = 0.0f, pre_r = 0.0f;
    (void)phon_peq_get_preamp(&pre_l, &pre_r);
    const int rc = phon_hal_eq_push_slots_lr(phon_peq_get_slots_l(),
                                            phon_peq_get_slots_r(),
                                            PHON_PEQ_MAX_BANDS,
                                            sr,
                                            pre_l,
                                            pre_r,
                                            phon_peq_get_driver_slots(),
                                            phon_peq_get_driver_slots_r(),
                                            PHON_DRIVER_COMP_BANDS);
    if (rc == PHON_ERR_BUSY) { return PHON_GATT_STATUS_ERR_STATE; }
    if (rc == PHON_ERR_ARG) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    if (rc != PHON_OK && rc != PHON_ERR_NOSUP) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    return PHON_GATT_STATUS_OK;
}

static void studio_write_ack(uint8_t applied, uint32_t sr, uint8_t *r, uint16_t *rl)
{
    r[(*rl)++] = applied;
    r[(*rl)++] = studio_active_count();
    r[(*rl)++] = studio_status_flags();
    r[(*rl)++] = 0u;
    phon_wire_wr_le32(&r[*rl], sr);
    *rl += 4u;
}

void phon_studio_notify_driver_comp_changed(bool enabled)
{
    if (!g_studio_ready) {
        return;
    }
    (void)phon_peq_studio_set_layer_enabled(&g_studio, PHON_PEQ_LAYER_BASE, enabled);
}

void phon_studio_persist_driver_comp(bool enabled);
void phon_studio_persist_driver_comp(bool enabled)
{
    studio_ensure_init();
    const bool was_dirty = g_studio.dirty;
    (void)phon_peq_studio_set_layer_enabled(&g_studio, PHON_PEQ_LAYER_BASE, enabled);
    g_studio.saved.layer_enabled[PHON_PEQ_LAYER_BASE] = enabled ? 1u : 0u;
    g_studio.dirty = was_dirty;
    kv_mark_dirty(PHON_KV_DIRTY_PEQ, true);
}

bool phon_studio_get_driver_comp_enabled(void)
{
    if (!g_studio_ready) {
        return phon_peq_get_driver_comp_enabled();
    }
    return phon_peq_studio_get_layer_enabled(&g_studio, PHON_PEQ_LAYER_BASE);
}

static void studio_get_user_preamp(uint32_t sr, float *out_l, float *out_r)
{
    if (phon_peq_studio_get_bypass(&g_studio)) {
        *out_l = 0.0f;
        *out_r = 0.0f;
        return;
    }
    uint8_t solo_slot = 0u;
    phon_peq_solo_mode_t solo_mode = PHON_PEQ_SOLO_OFF;
    phon_peq_studio_get_solo(&g_studio, &solo_slot, &solo_mode);
    if (solo_mode == PHON_PEQ_SOLO_BANDPASS) {
        *out_l = 0.0f;
        *out_r = 0.0f;
        return;
    }
    const bool solo_iso = (solo_mode == PHON_PEQ_SOLO_ISOLATE &&
                           solo_slot < PHON_PEQ_MAX_BANDS &&
                           g_studio.working.nodes[solo_slot].used != 0u);
    float auto_db = 0.0f;
    if (phon_peq_studio_get_auto_preamp_enabled(&g_studio)) {
        auto_db = phon_peq_studio_compute_auto_preamp(&g_studio, sr, NULL, NULL);
    }
    /* Report Studio (User + AutoEQ) preamp without leaking internal -6.0 dB
     * PHON_PEQ_LAYER_BASE driver-comp gain; hardware DSP still applies BASE gain. */
    float user_layer_db = 0.0f;
    if (!solo_iso) {
        if (g_studio.working.layer_enabled[PHON_PEQ_LAYER_USER] != 0u) {
            user_layer_db += g_studio.working.layer_gain_db[PHON_PEQ_LAYER_USER];
        }
        if (g_studio.working.layer_enabled[PHON_PEQ_LAYER_AUTOEQ] != 0u) {
            user_layer_db += g_studio.working.layer_gain_db[PHON_PEQ_LAYER_AUTOEQ];
        }
    }
    const float man_l = solo_iso ? 0.0f : g_studio.working.manual_preamp_l_db;
    const float man_r = solo_iso ? 0.0f : g_studio.working.manual_preamp_r_db;
    float pre_l = user_layer_db + man_l + auto_db;
    float pre_r = user_layer_db + man_r + auto_db;
    if (pre_l < -36.0f) { pre_l = -36.0f; }
    if (pre_l > 18.0f)  { pre_l = 18.0f; }
    if (pre_r < -36.0f) { pre_r = -36.0f; }
    if (pre_r > 18.0f)  { pre_r = 18.0f; }
    *out_l = pre_l;
    *out_r = pre_r;
}

phon_gatt_status_t phon_op_peq_studio_cmd(const uint8_t *p, uint16_t plen,
                                        uint8_t *r, uint16_t *rl)
{
    studio_ensure_init();
    if (plen < 1u) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    const uint8_t act = p[0];

    if (act == PHON_PEQ_STUDIO_ACT_GET_STATE) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        uint8_t solo_slot = 0u;
        phon_peq_solo_mode_t solo_mode = PHON_PEQ_SOLO_OFF;
        phon_peq_studio_get_solo(&g_studio, &solo_slot, &solo_mode);
        const uint32_t sr = studio_target_sr();
        float pre_l = 0.0f, pre_r = 0.0f;
        studio_get_user_preamp(sr, &pre_l, &pre_r);
        r[(*rl)++] = studio_status_flags();
        r[(*rl)++] = (uint8_t)solo_mode;
        r[(*rl)++] = solo_slot;
        r[(*rl)++] = studio_active_count();
        wire_wr_f32(&r[*rl], pre_l); *rl += 4u;
        wire_wr_f32(&r[*rl], pre_r); *rl += 4u;
        phon_wire_wr_le32(&r[*rl], sr); *rl += 4u;
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_PEQ_STUDIO_ACT_LIVE_DELTA_APPLY) {
        if (plen < 13u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const uint8_t req_flags = p[1];
        const uint8_t solo_mode = p[2];
        const uint8_t solo_slot = p[3];
        const uint8_t n = p[12];
        if (solo_mode > (uint8_t)PHON_PEQ_SOLO_ISOLATE ||
            solo_slot >= PHON_PEQ_MAX_BANDS ||
            n > PHON_PEQ_STUDIO_MAX_DELTA_BANDS ||
            plen != (uint16_t)(13u + (uint16_t)n * PHON_GATT_PEQ_WIRE_BAND_BYTES)) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        bool pl_ok = false, pr_ok = false;
        const float pre_l = wire_rd_f32(&p[4], &pl_ok);
        const float pre_r = wire_rd_f32(&p[8], &pr_ok);
        if ((req_flags & PHON_PEQ_STUDIO_REQ_APPLY_PREAMP) != 0u &&
            (!pl_ok || !pr_ok || pre_l < -36.0f || pre_l > 18.0f ||
             pre_r < -36.0f || pre_r > 18.0f)) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        /* Validate every band before mutating working state */
        for (uint8_t i = 0u; i < n; i++) {
            const uint8_t *b = &p[13u + (uint16_t)i * PHON_GATT_PEQ_WIRE_BAND_BYTES];
            bool f1 = false, f2 = false, f3 = false;
            const float fc = wire_rd_f32(&b[4], &f1);
            const float q  = wire_rd_f32(&b[8], &f2);
            const float g  = wire_rd_f32(&b[12], &f3);
            if (b[0] >= PHON_PEQ_MAX_BANDS || b[1] < 1u || b[1] > 3u || b[3] > 7u ||
                !f1 || !f2 || !f3 || fc < 5.0f || fc > 48000.0f ||
                q <= 0.02f || q > 40.0f || g < -40.0f || g > 40.0f) {
                return PHON_GATT_STATUS_ERR_INVALID_ARG;
            }
            if (g_studio.working.nodes[b[0]].used != 0u &&
                g_studio.working.nodes[b[0]].layer == (uint8_t)PHON_PEQ_LAYER_BASE &&
                g_studio.working.layer_enabled[PHON_PEQ_LAYER_BASE] != 0u) {
                return PHON_GATT_STATUS_ERR_INVALID_ARG;
            }
        }
        studio_save_rollback();
        if ((req_flags & PHON_PEQ_STUDIO_REQ_REPLACE_ALL) != 0u) {
            (void)phon_peq_studio_clear_layer(&g_studio, PHON_PEQ_LAYER_USER);
            (void)phon_peq_studio_clear_layer(&g_studio, PHON_PEQ_LAYER_AUTOEQ);
        }
        for (uint8_t i = 0u; i < n; i++) {
            const uint8_t *b = &p[13u + (uint16_t)i * PHON_GATT_PEQ_WIRE_BAND_BYTES];
            bool f1 = false, f2 = false, f3 = false;
            const uint8_t layer_tag = (uint8_t)((b[2] >> PHON_PEQ_STUDIO_LAYER_TAG_SHIFT) &
                                                PHON_PEQ_STUDIO_LAYER_TAG_MASK);
            phon_peq_layer_t layer = PHON_PEQ_LAYER_USER;
            uint8_t flags = PHON_PEQ_NODE_FLAG_NONE;
            if (layer_tag == PHON_PEQ_STUDIO_LAYER_TAG_AUTOEQ) {
                layer = PHON_PEQ_LAYER_AUTOEQ;
            } else if (layer_tag == PHON_PEQ_STUDIO_LAYER_TAG_EMULATION) {
                layer = PHON_PEQ_LAYER_AUTOEQ;
                flags = PHON_PEQ_NODE_FLAG_EMULATION;
            }
            phon_peq_band_t band = {
                ((b[2] & PHON_PEQ_STUDIO_BAND_EN_MASK) != 0u) ? 1u : 0u,
                b[3],
                wire_rd_f32(&b[4], &f1),
                wire_rd_f32(&b[8], &f2),
                wire_rd_f32(&b[12], &f3)
            };
            (void)phon_peq_studio_set_node(&g_studio, b[0], layer, b[1], flags, &band);
            if ((flags & PHON_PEQ_NODE_FLAG_EMULATION) != 0u) {
                g_studio.working.nodes[b[0]].flags |= PHON_PEQ_NODE_FLAG_EMULATION;
            }
        }
        const bool auto_pre = (req_flags & PHON_PEQ_STUDIO_REQ_AUTO_PREAMP) != 0u;
        phon_peq_studio_set_bypass(&g_studio, (req_flags & PHON_PEQ_STUDIO_REQ_BYPASS) != 0u);
        (void)phon_peq_studio_set_auto_preamp(&g_studio, auto_pre, 0.0f);
        if (auto_pre) {
            /* Auto-preamp owns headroom attenuation; clear manual preamp so
             * manual + auto_db never double-count when clients echo GET_STATE preamp. */
            (void)phon_peq_studio_set_manual_preamp(&g_studio, 0.0f, 0.0f);
        } else if ((req_flags & PHON_PEQ_STUDIO_REQ_APPLY_PREAMP) != 0u) {
            (void)phon_peq_studio_set_manual_preamp(&g_studio, pre_l, pre_r);
        }
        if (solo_mode == (uint8_t)PHON_PEQ_SOLO_OFF) {
            phon_peq_studio_clear_solo(&g_studio);
        } else if (g_studio.working.nodes[solo_slot].used != 0u) {
            (void)phon_peq_studio_set_solo(&g_studio, solo_slot, (phon_peq_solo_mode_t)solo_mode);
        } else {
            phon_peq_studio_clear_solo(&g_studio);
        }

        uint32_t sr = 48000u;
        const phon_gatt_status_t st = studio_apply_to_hw(&sr);
        if (st != PHON_GATT_STATUS_OK) {
            studio_restore_rollback();
            return st;
        }
        studio_write_ack(n, sr, r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_PEQ_STUDIO_ACT_SAVE_TO_FLASH) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        phon_peq_studio_commit_save(&g_studio);
        kv_mark_dirty(PHON_KV_DIRTY_PEQ, true);
        studio_write_ack(studio_active_count(), studio_target_sr(), r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_PEQ_STUDIO_ACT_REVERT_SAVED) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        studio_save_rollback();
        phon_peq_studio_revert(&g_studio);
        uint32_t sr = 48000u;
        const phon_gatt_status_t st = studio_apply_to_hw(&sr);
        if (st != PHON_GATT_STATUS_OK) {
            studio_restore_rollback();
            return st;
        }
        studio_write_ack(studio_active_count(), sr, r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_PEQ_STUDIO_ACT_RESET_FLAT) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        studio_save_rollback();
        const bool keep_base = phon_peq_studio_get_layer_enabled(&g_studio, PHON_PEQ_LAYER_BASE);
        (void)phon_peq_studio_clear_layer(&g_studio, PHON_PEQ_LAYER_USER);
        (void)phon_peq_studio_clear_layer(&g_studio, PHON_PEQ_LAYER_AUTOEQ);
        studio_place_base_at_tail(&g_studio, keep_base);
        phon_peq_studio_set_bypass(&g_studio, false);
        phon_peq_studio_clear_solo(&g_studio);
        (void)phon_peq_studio_set_manual_preamp(&g_studio, 0.0f, 0.0f);
        (void)phon_peq_studio_set_auto_preamp(&g_studio, true, 0.0f);
        uint32_t sr = 48000u;
        const phon_gatt_status_t st = studio_apply_to_hw(&sr);
        if (st != PHON_GATT_STATUS_OK) {
            studio_restore_rollback();
            return st;
        }
        phon_peq_studio_commit_save(&g_studio);
        kv_mark_dirty(PHON_KV_DIRTY_PEQ, true);
        studio_write_ack(studio_active_count(), sr, r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_PEQ_STUDIO_ACT_GET_BANDS) {
        if (plen != 2u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const uint8_t start_index = p[1];
        uint8_t slots[PHON_PEQ_MAX_BANDS];
        uint8_t total = 0u;
        for (uint8_t s = 0u; s < PHON_PEQ_MAX_BANDS; s++) {
            const phon_peq_studio_node_t *nd = &g_studio.working.nodes[s];
            if (nd->used != 0u && nd->layer != (uint8_t)PHON_PEQ_LAYER_BASE) {
                slots[total++] = s;
            }
        }
        uint8_t chunk = 0u;
        if (start_index < total) {
            const uint8_t rem = (uint8_t)(total - start_index);
            chunk = (rem > PHON_PEQ_STUDIO_MAX_READ_BANDS)
                        ? PHON_PEQ_STUDIO_MAX_READ_BANDS
                        : rem;
        }
        r[(*rl)++] = total;
        r[(*rl)++] = start_index;
        r[(*rl)++] = chunk;
        r[(*rl)++] = 0u;
        for (uint8_t i = 0u; i < chunk; i++) {
            const uint8_t s = slots[start_index + i];
            const phon_peq_studio_node_t *nd = &g_studio.working.nodes[s];
            uint8_t layer_tag = PHON_PEQ_STUDIO_LAYER_TAG_USER;
            if (nd->layer == (uint8_t)PHON_PEQ_LAYER_AUTOEQ) {
                layer_tag = ((nd->flags & PHON_PEQ_NODE_FLAG_EMULATION) != 0u)
                                ? PHON_PEQ_STUDIO_LAYER_TAG_EMULATION
                                : PHON_PEQ_STUDIO_LAYER_TAG_AUTOEQ;
            }
            const uint8_t en_byte = (uint8_t)(((nd->band.enabled != 0u) ? 0x01u : 0x00u) |
                                              ((layer_tag & PHON_PEQ_STUDIO_LAYER_TAG_MASK)
                                               << PHON_PEQ_STUDIO_LAYER_TAG_SHIFT));
            uint8_t *dst = &r[*rl];
            dst[0] = s;
            dst[1] = nd->channel_mask;
            dst[2] = en_byte;
            dst[3] = nd->band.type;
            wire_wr_f32(&dst[4], nd->band.freq_hz);
            wire_wr_f32(&dst[8], nd->band.q);
            wire_wr_f32(&dst[12], nd->band.gain_db);
            *rl += PHON_GATT_PEQ_WIRE_BAND_BYTES;
        }
        return PHON_GATT_STATUS_OK;
    }

    return PHON_GATT_STATUS_ERR_INVALID_ARG;
}

/* --- C1-C3: Live Psychoacoustics Config (0x15) --- */

static phon_psycho_wire_cfg_t g_psycho = {
    .flags                 = PHON_PSYCHO_FLAG_LOUD_HEADROOM | PHON_PSYCHO_FLAG_MS_CLIP_PROTECT,
    .loud_ref_spl          = 80u,
    .loud_strength_pct     = 100u,
    .bs2b_preset           = 0u,
    .crossfeed_fcut_hz     = 700u,
    .crossfeed_feed_db_x10 = 45u,
    .ms_width_pct          = 100u,
    .tube_drive_pct        = 45u,
    .tube_warmth_pct       = 60u,
    .tube_blend_pct        = 50u,
    .pbass_cutoff_hz       = 85u,
    .pbass_blend_pct       = 35u,
    .pbass_drive_x10       = 10u,
    .loud_vol_override_pct = PHON_PSYCHO_VOL_FOLLOW_A2DP,
};

static void psycho_pack(const phon_psycho_wire_cfg_t *c, uint8_t out[PHON_PSYCHO_CFG_WIRE_BYTES])
{
    memset(out, 0, PHON_PSYCHO_CFG_WIRE_BYTES);
    out[0]  = c->flags;
    out[1]  = c->loud_ref_spl;
    out[2]  = c->loud_strength_pct;
    out[3]  = c->bs2b_preset;
    phon_wire_wr_le16(&out[4], c->crossfeed_fcut_hz);
    out[6]  = c->crossfeed_feed_db_x10;
    out[7]  = c->ms_width_pct;
    out[8]  = c->tube_drive_pct;
    out[9]  = c->tube_warmth_pct;
    out[10] = c->tube_blend_pct;
    out[11] = c->pbass_cutoff_hz;
    out[12] = c->pbass_blend_pct;
    out[13] = c->pbass_drive_x10;
    out[14] = c->loud_vol_override_pct;
}

static bool psycho_unpack_validate(const uint8_t p[PHON_PSYCHO_CFG_WIRE_BYTES],
                                   phon_psycho_wire_cfg_t *out)
{
    const uint16_t fcut = phon_wire_rd_le16(&p[4]);
    if ((p[0] & (uint8_t)~0x3Fu) != 0u ||
        p[1] < 60u || p[1] > 95u ||
        p[2] > 100u ||
        p[3] > 4u ||
        fcut < 300u || fcut > 2000u ||
        p[6] < 10u || p[6] > 150u ||
        p[7] > 200u ||
        p[8] > 100u || p[9] > 100u || p[10] > 100u ||
        p[11] < 40u || p[11] > 160u ||
        p[12] > 100u ||
        p[13] < 5u || p[13] > 20u ||
        (p[14] > 100u && p[14] != PHON_PSYCHO_VOL_FOLLOW_A2DP)) {
        return false;
    }
    out->flags                 = p[0];
    out->loud_ref_spl          = p[1];
    out->loud_strength_pct     = p[2];
    out->bs2b_preset           = p[3];
    out->crossfeed_fcut_hz     = fcut;
    out->crossfeed_feed_db_x10 = p[6];
    out->ms_width_pct          = p[7];
    out->tube_drive_pct        = p[8];
    out->tube_warmth_pct       = p[9];
    out->tube_blend_pct        = p[10];
    out->pbass_cutoff_hz       = p[11];
    out->pbass_blend_pct       = p[12];
    out->pbass_drive_x10       = p[13];
    out->loud_vol_override_pct = p[14];
    return true;
}

phon_gatt_status_t phon_op_psycho_cfg(const uint8_t *p, uint16_t plen,
                                    uint8_t *r, uint16_t *rl)
{
    if (plen == 0u) {
        psycho_pack(&g_psycho, &r[*rl]);
        *rl += PHON_PSYCHO_CFG_WIRE_BYTES;
        return PHON_GATT_STATUS_OK;
    }
    if (plen != PHON_PSYCHO_CFG_WIRE_BYTES) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    phon_psycho_wire_cfg_t next;
    if (!psycho_unpack_validate(p, &next)) {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }
    if (g_fx_ops_registered && g_fx_ops.apply_psycho != NULL) {
        if (g_fx_ops.apply_psycho(&next) != 0) {
            return PHON_GATT_STATUS_ERR_HW_FAIL;
        }
    }
    g_psycho = next;
    psycho_pack(&g_psycho, g_psycho_kv_shadow);
    kv_mark_dirty(PHON_KV_DIRTY_PSYCHO, false);
    memcpy(&r[*rl], g_psycho_kv_shadow, sizeof(g_psycho_kv_shadow));
    *rl += PHON_PSYCHO_CFG_WIRE_BYTES;
    return PHON_GATT_STATUS_OK;
}

/* --- C4: 48 kHz Stereo Convolver (0x16, zero-heap via fdl[0..1] scratch hook) --- */

typedef struct {
    phon_ir_loader_t ld;
    uint32_t        sr_hz;
    uint16_t        rx_bytes;
    uint16_t        expected_bytes;
    uint16_t        crc16;
    uint8_t         fmt;
    uint8_t         channels;
    bool            heap_owned;
    float          *ir_l;
    float          *ir_r;
} phon_conv_upload_ctx_t;

static phon_conv_upload_ctx_t  g_conv_up_buf;
static bool                   g_conv_up_active = false;
static phon_convolver_status_t g_conv_fallback = {
    .enabled = 0u, .channels = 0u, .wet_pct = 100u, .gain_db_x10 = 0,
    .loaded_taps = 0u, .max_taps = PHON_CONV_MAX_TAPS, .sample_rate_hz = 48000u
};

static void conv_upload_abort(void)
{
    if (g_conv_up_active) {
        if (g_conv_up_buf.heap_owned && g_conv_up_buf.ir_l != NULL) {
            free(g_conv_up_buf.ir_l);
        }
        g_conv_up_active = false;
        memset(&g_conv_up_buf, 0, sizeof(g_conv_up_buf));
    }
}

__attribute__((weak)) int phon_br50_fx_convolver_load_builtin_preset(uint8_t preset_id)
{
    (void)preset_id;
    return -38;
}

static int conv_load_builtin_preset_impl(uint8_t preset_id)
{
    if (preset_id > 2u) {
        return -1;
    }
    conv_upload_abort();
    int rc = phon_br50_fx_convolver_load_builtin_preset(preset_id);
    if (rc != -38) {
        if (rc == 0 && g_fx_ops_registered &&
            g_fx_ops.conv_get_status != NULL && g_fx_ops.conv_set_params != NULL) {
            phon_convolver_status_t st = g_conv_fallback;
            g_fx_ops.conv_get_status(&st);
            if (!st.enabled) {
                (void)g_fx_ops.conv_set_params(true, (st.wet_pct > 0u) ? st.wet_pct : 50u,
                                               st.gain_db_x10);
            }
        }
        return rc;
    }

    const uint16_t taps = (preset_id == 1u) ? 384u : 256u;
    if (g_fx_ops_registered && g_fx_ops.conv_load_ir != NULL) {
        float *ir = (float *)calloc((size_t)taps * 2u, sizeof(float));
        if (ir == NULL) {
            return -12;
        }
        ir[0] = 1.0f;
        ir[taps] = 1.0f;
        rc = g_fx_ops.conv_load_ir(ir, ir + taps, taps, 2u, 48000u);
        free(ir);
        if (rc == 0 && g_fx_ops.conv_set_params != NULL) {
            phon_convolver_status_t st = g_conv_fallback;
            if (g_fx_ops.conv_get_status != NULL) {
                g_fx_ops.conv_get_status(&st);
            }
            if (!st.enabled) {
                (void)g_fx_ops.conv_set_params(true, (st.wet_pct > 0u) ? st.wet_pct : 50u,
                                               st.gain_db_x10);
            }
        }
        return rc;
    }

    g_conv_fallback.channels = 2u;
    g_conv_fallback.loaded_taps = taps;
    g_conv_fallback.sample_rate_hz = 48000u;
    g_conv_fallback.enabled = 1u;
    return 0;
}

static void conv_write_status(uint8_t *r, uint16_t *rl)
{
    phon_convolver_status_t st = g_conv_fallback;
    if (g_fx_ops_registered && g_fx_ops.conv_get_status != NULL) {
        g_fx_ops.conv_get_status(&st);
    }
    r[(*rl)++] = st.enabled ? 1u : 0u;
    r[(*rl)++] = st.channels;
    r[(*rl)++] = st.wet_pct;
    r[(*rl)++] = (uint8_t)st.gain_db_x10;
    phon_wire_wr_le16(&r[*rl], st.loaded_taps); *rl += 2u;
    phon_wire_wr_le16(&r[*rl], st.max_taps); *rl += 2u;
    phon_wire_wr_le32(&r[*rl], st.sample_rate_hz); *rl += 4u;
}

phon_gatt_status_t phon_op_convolver_cmd(const uint8_t *p, uint16_t plen,
                                       uint8_t *r, uint16_t *rl)
{
    if (plen < 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const uint8_t act = p[0];

    if (act == PHON_CONV_ACT_GET_STATUS) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        conv_write_status(r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_CONV_ACT_SET_PARAMS) {
        if (plen != 4u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const bool en = (p[1] != 0u);
        const uint8_t wet = p[2];
        const int8_t gain = (int8_t)p[3];
        if (wet > 100u || gain > 120) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        if (g_fx_ops_registered && g_fx_ops.conv_set_params != NULL) {
            if (g_fx_ops.conv_set_params(en, wet, gain) != 0) {
                return PHON_GATT_STATUS_ERR_STATE;
            }
        } else {
            if (en && g_conv_fallback.loaded_taps == 0u) {
                g_conv_fallback.channels = 2u;
                g_conv_fallback.loaded_taps = 256u;
                g_conv_fallback.sample_rate_hz = 48000u;
            }
            g_conv_fallback.enabled = (en && g_conv_fallback.loaded_taps > 0u) ? 1u : 0u;
            g_conv_fallback.wet_pct = wet;
            g_conv_fallback.gain_db_x10 = gain;
        }
        conv_write_status(r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_CONV_ACT_UPLOAD_BEGIN) {
        if (plen != 9u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const uint8_t ch = p[1];
        const uint16_t taps = phon_wire_rd_le16(&p[2]);
        const uint32_t sr = phon_wire_rd_le32(&p[4]);
        const uint8_t fmt = p[8];
        if (sr != 48000u || fmt > PHON_CONV_FMT_WAV_IRS || ch < 1u || ch > 2u ||
            taps > PHON_IR_MAX_TAPS ||
            (fmt == PHON_CONV_FMT_PCM16_LE && taps == 0u)) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        conv_upload_abort();
        memset(&g_conv_up_buf, 0, sizeof(g_conv_up_buf));
        g_conv_fallback.enabled = 0u;
        g_conv_fallback.channels = 0u;
        g_conv_fallback.loaded_taps = 0u;

        uint16_t max_taps = (taps == 0u) ? PHON_IR_MAX_TAPS : taps;
        if (g_fx_ops_registered && g_fx_ops.conv_get_upload_buf != NULL) {
            uint16_t cap = 0u;
            if (g_fx_ops.conv_get_upload_buf(&g_conv_up_buf.ir_l, &g_conv_up_buf.ir_r, &cap) != 0 ||
                g_conv_up_buf.ir_l == NULL || g_conv_up_buf.ir_r == NULL || cap < max_taps) {
                return PHON_GATT_STATUS_ERR_HW_FAIL;
            }
            g_conv_up_buf.heap_owned = false;
        } else {
            if (g_fx_ops_registered && g_fx_ops.conv_clear != NULL) {
                g_fx_ops.conv_clear();
            }
            float *buf = (float *)calloc((size_t)max_taps * 2u, sizeof(float));
            if (buf == NULL) {
                return PHON_GATT_STATUS_ERR_HW_FAIL;
            }
            g_conv_up_buf.ir_l = buf;
            g_conv_up_buf.ir_r = buf + max_taps;
            g_conv_up_buf.heap_owned = true;
        }

        g_conv_up_active = true;
        g_conv_up_buf.sr_hz = sr;
        g_conv_up_buf.fmt = fmt;
        g_conv_up_buf.channels = ch;
        int rc = 0;
        if (fmt == PHON_CONV_FMT_PCM16_LE) {
            g_conv_up_buf.expected_bytes = (uint16_t)(taps * (uint16_t)ch * 2u);
            rc = phon_ir_loader_init_pcm(&g_conv_up_buf.ld, PHON_IR_SAMPLE_PCM16, ch, sr,
                                        g_conv_up_buf.ir_l, g_conv_up_buf.ir_r, max_taps);
        } else {
            g_conv_up_buf.expected_bytes = 0u;
            rc = phon_ir_loader_init_wav(&g_conv_up_buf.ld,
                                        g_conv_up_buf.ir_l, g_conv_up_buf.ir_r, max_taps);
        }
        if (rc != 0) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        conv_write_status(r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_CONV_ACT_UPLOAD_CHUNK) {
        if (!g_conv_up_active) { return PHON_GATT_STATUS_ERR_STATE; }
        if (plen < 5u) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        const uint16_t off = phon_wire_rd_le16(&p[1]);
        const uint16_t len = phon_wire_rd_le16(&p[3]);
        if (len == 0u || len > PHON_CONV_MAX_CHUNK_BYTES || plen != (uint16_t)(5u + len)) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        if (off != g_conv_up_buf.rx_bytes) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_STATE;
        }
        const uint32_t next_off = (uint32_t)off + (uint32_t)len;
        if ((g_conv_up_buf.fmt == PHON_CONV_FMT_PCM16_LE && next_off > g_conv_up_buf.expected_bytes) ||
            (g_conv_up_buf.fmt == PHON_CONV_FMT_WAV_IRS && next_off > PHON_CONV_MAX_WAV_BYTES)) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        if (phon_ir_loader_feed(&g_conv_up_buf.ld, &p[5], len) != 0) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        g_conv_up_buf.crc16 = crc16_xmodem_update(g_conv_up_buf.crc16, &p[5], len);
        g_conv_up_buf.rx_bytes = (uint16_t)next_off;
        const uint16_t total = (g_conv_up_buf.expected_bytes != 0u) ? g_conv_up_buf.expected_bytes
                                                                    : g_conv_up_buf.rx_bytes;
        phon_wire_wr_le16(&r[*rl], g_conv_up_buf.rx_bytes); *rl += 2u;
        phon_wire_wr_le16(&r[*rl], total); *rl += 2u;
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_CONV_ACT_UPLOAD_COMMIT) {
        if (!g_conv_up_active) { return PHON_GATT_STATUS_ERR_STATE; }
        if (plen != 3u) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        const uint16_t want_crc = phon_wire_rd_le16(&p[1]);
        if ((g_conv_up_buf.fmt == PHON_CONV_FMT_PCM16_LE &&
             g_conv_up_buf.rx_bytes != g_conv_up_buf.expected_bytes) ||
            g_conv_up_buf.rx_bytes == 0u) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_STATE;
        }
        if (want_crc != g_conv_up_buf.crc16) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_BAD_CRC;
        }
        phon_ir_info_t info;
        if (phon_ir_loader_finish(&g_conv_up_buf.ld, true, 0.0f, &info) != 0 ||
            info.loaded_taps == 0u) {
            conv_upload_abort();
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        int load_rc = 0;
        if (g_fx_ops_registered && g_fx_ops.conv_load_ir != NULL) {
            load_rc = g_fx_ops.conv_load_ir(
                g_conv_up_buf.ir_l,
                (info.source_channels >= 2u) ? g_conv_up_buf.ir_r : g_conv_up_buf.ir_l,
                info.loaded_taps, info.source_channels, g_conv_up_buf.sr_hz);
        } else {
            g_conv_fallback.channels = info.source_channels;
            g_conv_fallback.loaded_taps = info.loaded_taps;
            g_conv_fallback.sample_rate_hz = g_conv_up_buf.sr_hz;
        }
        conv_upload_abort();
        if (load_rc != 0) {
            return PHON_GATT_STATUS_ERR_HW_FAIL;
        }
        conv_write_status(r, rl);
        return PHON_GATT_STATUS_OK;
    }

    /* Subcmd 0x05 len=1 -> CLEAR_IR; Subcmd 0x05 len=2 (or 0x06 len=2) -> LOAD_PRESET (0..2) */
    if ((act == PHON_CONV_ACT_CLEAR_IR && plen == 2u) || act == 0x06u) {
        if (plen != 2u || p[1] > 2u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        if (conv_load_builtin_preset_impl(p[1]) != 0) {
            return PHON_GATT_STATUS_ERR_HW_FAIL;
        }
        conv_write_status(r, rl);
        return PHON_GATT_STATUS_OK;
    }

    if (act == PHON_CONV_ACT_CLEAR_IR) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        conv_upload_abort();
        if (g_fx_ops_registered && g_fx_ops.conv_clear != NULL) {
            g_fx_ops.conv_clear();
        }
        g_conv_fallback.enabled = 0u;
        g_conv_fallback.channels = 0u;
        g_conv_fallback.loaded_taps = 0u;
        conv_write_status(r, rl);
        return PHON_GATT_STATUS_OK;
    }

    return PHON_GATT_STATUS_ERR_INVALID_ARG;
}

/* --- Extended Peripheral Config (0x20: Sleep + Touch/Palm + Dual-LED + IMU) --- */

static void periph_pack_ext(uint8_t out[PHON_PERIPH_CFG_EXT_WIRE_BYTES])
{
    uint16_t idle_s = 0u, deep_s = 0u;
    uint8_t wom_mg = 0u, gest_mask = 0u;
    phon_smart_sleep_get_config(&idle_s, &deep_s, &wom_mg, &gest_mask);

    phon_touch_cfg_t tcfg;
    phon_touch_mgr_get_cfg(&tcfg);
    phon_led_cfg_t lcfg;
    phon_led_mgr_get_cfg(&lcfg);

    memset(out, 0, PHON_PERIPH_CFG_EXT_WIRE_BYTES);
    phon_wire_wr_le16(&out[0], idle_s);
    phon_wire_wr_le16(&out[2], deep_s);
    out[4]  = wom_mg;
    out[5]  = gest_mask;
    out[6]  = phon_touch_mgr_get_flags_byte();
    out[7]  = (uint8_t)(tcfg.palm_hold_ms / 10u);
    out[8]  = tcfg.palm_duck_pct;
    out[9]  = lcfg.mode;
    out[10] = lcfg.brightness_pct;
    out[11] = lcfg.color_mask;
    out[12] = phon_smart_sleep_get_imu_flags();
    out[13] = phon_smart_sleep_get_auto_off_min();
}

static bool periph_apply_ext_impl(const uint8_t p[PHON_PERIPH_CFG_EXT_WIRE_BYTES], bool boot_restore)
{
    const uint16_t idle_s = phon_wire_rd_le16(&p[0]);
    const uint16_t deep_s = phon_wire_rd_le16(&p[2]);
    const uint8_t  wom_mg = p[4];
    const uint8_t  gest_m = p[5];
    const uint8_t  t_flags = p[6];
    const uint8_t  palm_x10 = p[7];
    const uint8_t  palm_duck = p[8];
    const uint8_t  led_mode = p[9];
    const uint8_t  led_bri = p[10];
    uint8_t        led_col = p[11];
    const uint8_t  imu_flags = p[12];
    const uint8_t  auto_off = p[13];

    if (t_flags > 0x0Fu || palm_x10 < 10u || palm_x10 > 200u || palm_duck > 100u ||
        led_mode > (uint8_t)PHON_LED_MODE_CHARGING_ONLY || led_bri > 100u ||
        led_col > PHON_LED_COLOR_BOTH || imu_flags > PHON_IMU_FLAGS_MASK ||
        auto_off > 240u) {
        return false;
    }
    if (led_mode != (uint8_t)PHON_LED_MODE_OFF_SILENT && (led_col & PHON_LED_COLOR_BOTH) == 0u) {
        led_col = PHON_LED_COLOR_BOTH;
    }
    if (phon_smart_sleep_set_config(idle_s, deep_s, wom_mg, gest_m) != 0) {
        return false;
    }
    phon_touch_mgr_set_flags_byte(t_flags, (uint16_t)palm_x10 * 10u, palm_duck);
    const phon_led_cfg_t lcfg = {
        .mode = led_mode,
        .brightness_pct = led_bri,
        .color_mask = led_col
    };
    if (boot_restore) {
        (void)phon_led_mgr_restore_cfg(&lcfg);
    } else {
        (void)phon_led_mgr_set_cfg(&lcfg);
    }
    (void)phon_smart_sleep_set_imu_flags(imu_flags, auto_off);
    return true;
}

static bool periph_apply_ext(const uint8_t p[PHON_PERIPH_CFG_EXT_WIRE_BYTES])
{
    return periph_apply_ext_impl(p, false);
}

phon_gatt_status_t phon_op_sleep_and_periph_cfg(const uint8_t *p, uint16_t plen,
                                              uint8_t *r, uint16_t *rl)
{
    if (plen == 6u) {
        if (phon_smart_sleep_set_config(phon_wire_rd_le16(&p[0]),
                                       phon_wire_rd_le16(&p[2]), p[4], p[5]) != 0) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        return PHON_GATT_STATUS_OK;
    }
    if (plen == 0u) {
        periph_pack_ext(&r[*rl]);
        *rl += PHON_PERIPH_CFG_EXT_WIRE_BYTES;
        return PHON_GATT_STATUS_OK;
    }
    if (plen == PHON_PERIPH_CFG_EXT_WIRE_BYTES) {
        if (!periph_apply_ext(p)) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        periph_pack_ext(g_periph_kv_shadow);
        kv_mark_dirty(PHON_KV_DIRTY_PERIPH, false);
        memcpy(&r[*rl], g_periph_kv_shadow, sizeof(g_periph_kv_shadow));
        *rl += PHON_PERIPH_CFG_EXT_WIRE_BYTES;
        return PHON_GATT_STATUS_OK;
    }
    return PHON_GATT_STATUS_ERR_INVALID_ARG;
}

/* --- Wave 3 Ecosystem: 0x25 Multipoint, 0x26 Fast/Swift Pair, 0x27 Find-My --- */

static phon_gatt_status_t eco_rc_to_gatt(int rc)
{
    if (rc == PHON_OK) { return PHON_GATT_STATUS_OK; }
    if (rc == PHON_ERR_ARG) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    if (rc == PHON_ERR_STATE || rc == PHON_ERR_BUSY) { return PHON_GATT_STATUS_ERR_STATE; }
    return PHON_GATT_STATUS_ERR_HW_FAIL;
}

phon_gatt_status_t phon_op_multipoint_cmd(const uint8_t *p, uint16_t plen,
                                        uint8_t *r, uint16_t *rl)
{
    if (plen < 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const uint8_t act = p[0];
    bool notify_change = false;

    if (act == PHON_MP_ACT_GET_STATE) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    } else if (act == PHON_MP_ACT_SET_CFG) {
        if (plen != 3u || p[2] > PHON_MP_POLICY_MANUAL_LOCK) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        const int rc = phon_ecosystem_mp_set_cfg(p[1] != 0u, (phon_bt_multipoint_policy_t)p[2]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        kv_mark_dirty(PHON_KV_DIRTY_ECO, false);
        notify_change = true;
    } else if (act == PHON_MP_ACT_SWITCH_ACTIVE) {
        if (plen != 2u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const int rc = phon_ecosystem_mp_switch_active(p[1]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        notify_change = true;
    } else if (act == PHON_MP_ACT_DISCONNECT_HOST) {
        if (plen != 2u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const int rc = phon_ecosystem_mp_disconnect_host(p[1]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        notify_change = true;
    } else {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }

    const uint16_t start = *rl;
    const uint16_t enc = phon_ecosystem_mp_encode_state(&r[start], PHON_ECO_MP_MAX_WIRE_LEN);
    if (enc < 4u) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    *rl = (uint16_t)(start + enc);
    if (notify_change) {
        phon_gatt_notify_event(PHON_EVT_MULTIPOINT_CHANGED, &r[start], enc);
    }
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_pairing_proto_cmd(const uint8_t *p, uint16_t plen,
                                           uint8_t *r, uint16_t *rl)
{
    if (plen < 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const uint8_t act = p[0];

    if (act == PHON_PAIR_ACT_GET_CFG) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    } else if (act == PHON_PAIR_ACT_SET_CFG) {
        if (plen != (1u + PHON_PAIR_CFG_WIRE_BYTES)) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        phon_eco_pairing_cfg_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.flags          = p[1] & PHON_ECO_PAIR_WRITABLE_MASK;
        cfg.fp_model_id[0] = p[2];
        cfg.fp_model_id[1] = p[3];
        cfg.fp_model_id[2] = p[4];
        cfg.fp_tx_dbm      = (int8_t)p[5];
        cfg.sp_interval_ms = phon_wire_rd_le16(&p[6]);
        cfg.sp_icon        = p[8];
        memcpy(cfg.sp_name, &p[9], sizeof(cfg.sp_name));
        const int rc = phon_ecosystem_pairing_set_cfg(&cfg);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        kv_mark_dirty(PHON_KV_DIRTY_ECO, false);
    } else if (act == PHON_PAIR_ACT_SET_FP_KEY) {
        if (plen != (1u + PHON_PAIR_FP_KEY_BYTES)) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        const int rc = phon_ecosystem_pairing_set_fp_key(&p[1]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        kv_mark_dirty(PHON_KV_DIRTY_ECO, true);
    } else {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }

    const uint16_t enc = phon_ecosystem_pairing_encode_cfg(&r[*rl], PHON_PAIR_CFG_WIRE_BYTES);
    if (enc != PHON_PAIR_CFG_WIRE_BYTES) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    *rl = (uint16_t)(*rl + enc);
    return PHON_GATT_STATUS_OK;
}

phon_gatt_status_t phon_op_find_my_cmd(const uint8_t *p, uint16_t plen,
                                     uint8_t *r, uint16_t *rl)
{
    if (plen < 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    const uint8_t act = p[0];

    if (act == PHON_FINDMY_ACT_GET_STATE) {
        if (plen != 1u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
    } else if (act == PHON_FINDMY_ACT_SET_SIREN) {
        if (plen != 4u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const bool siren_on = (p[1] != 0u);
        const int rc = phon_ecosystem_findmy_set_siren(siren_on, p[2], p[3]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        if (siren_on) {
            const uint32_t dur_ms = (p[3] == 0u) ? 60000u : ((uint32_t)p[3] * 1000u);
            phon_led_mgr_trigger_find_me(phon_hal_uptime_ms(), dur_ms);
        } else {
            phon_led_mgr_stop_find_me();
        }
    } else if (act == PHON_FINDMY_ACT_SET_BEACON_CFG) {
        if (plen != 8u) { return PHON_GATT_STATUS_ERR_INVALID_ARG; }
        const int rc = phon_ecosystem_findmy_set_beacon_cfg(
            p[1], phon_wire_rd_le16(&p[2]), p[4], (int8_t)p[5], p[6]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        kv_mark_dirty(PHON_KV_DIRTY_ECO, false);
    } else if (act == PHON_FINDMY_ACT_SET_BEACON_KEY) {
        if (plen < 3u || plen != (uint16_t)(3u + p[2])) {
            return PHON_GATT_STATUS_ERR_INVALID_ARG;
        }
        const int rc = phon_ecosystem_findmy_set_key(p[1], (p[2] > 0u) ? &p[3] : NULL, p[2]);
        if (rc != PHON_OK) { return eco_rc_to_gatt(rc); }
        kv_mark_dirty(PHON_KV_DIRTY_ECO, false);
    } else {
        return PHON_GATT_STATUS_ERR_INVALID_ARG;
    }

    const uint16_t enc = phon_ecosystem_findmy_encode_state(&r[*rl], PHON_FINDMY_STATE_WIRE_BYTES);
    if (enc != PHON_FINDMY_STATE_WIRE_BYTES) { return PHON_GATT_STATUS_ERR_HW_FAIL; }
    *rl = (uint16_t)(*rl + enc);
    return PHON_GATT_STATUS_OK;
}

/* --- Lifecycle: Reset & Boot KV Restore --- */

void phon_studio_fx_reset(void)
{
    conv_upload_abort();
    g_kv.mounted = false;
    g_kv_dirty_mask = 0u;
    g_kv_dirty_since_ms = 0u;
    g_kv_flush_urgent = false;
    g_studio_ready = false;
    phon_peq_set_studio_mode_active(false);
    phon_peq_set_studio_sync_cb(NULL);
    g_psycho = (phon_psycho_wire_cfg_t){
        .flags                 = PHON_PSYCHO_FLAG_LOUD_HEADROOM | PHON_PSYCHO_FLAG_MS_CLIP_PROTECT,
        .loud_ref_spl          = 80u,
        .loud_strength_pct     = 100u,
        .bs2b_preset           = 0u,
        .crossfeed_fcut_hz     = 700u,
        .crossfeed_feed_db_x10 = 45u,
        .ms_width_pct          = 100u,
        .tube_drive_pct        = 45u,
        .tube_warmth_pct       = 60u,
        .tube_blend_pct        = 50u,
        .pbass_cutoff_hz       = 85u,
        .pbass_blend_pct       = 35u,
        .pbass_drive_x10       = 10u,
        .loud_vol_override_pct = PHON_PSYCHO_VOL_FOLLOW_A2DP,
    };
    g_conv_fallback = (phon_convolver_status_t){
        .enabled = 0u, .channels = 0u, .wet_pct = 100u, .gain_db_x10 = 0,
        .loaded_taps = 0u, .max_taps = PHON_CONV_MAX_TAPS, .sample_rate_hz = 48000u
    };
}

void phon_proto_restore_saved_configs(void)
{
    if (!kv_ensure_mounted()) {
        return;
    }
    /* 1. Restore saved PEQ Studio snapshot if present */
    studio_ensure_init();
    size_t len = 0u;
    if (phon_kv_get(&g_kv, PHON_KV_KEY_PEQ_STUDIO,
                   &g_studio.saved, sizeof(g_studio.saved), &len) == PHON_KV_OK &&
        len == sizeof(g_studio.saved)) {
        if (g_studio.saved.auto_preamp_enabled != 0u) {
            /* Heal any legacy snapshot that saved both auto_preamp and non-zero manual preamp. */
            g_studio.saved.manual_preamp_l_db = 0.0f;
            g_studio.saved.manual_preamp_r_db = 0.0f;
        }
        g_studio.working = g_studio.saved;
        g_studio.dirty = false;
        (void)studio_apply_to_hw(NULL);
    }
    /* 2. Restore saved Psychoacoustics config if present */
    uint8_t pbuf[PHON_PSYCHO_CFG_WIRE_BYTES];
    if (phon_kv_get(&g_kv, PHON_KV_KEY_PSYCHO_CFG, pbuf, sizeof(pbuf), &len) == PHON_KV_OK &&
        len == sizeof(pbuf)) {
        phon_psycho_wire_cfg_t next;
        if (psycho_unpack_validate(pbuf, &next)) {
            g_psycho = next;
            if (g_fx_ops_registered && g_fx_ops.apply_psycho != NULL) {
                (void)g_fx_ops.apply_psycho(&g_psycho);
            }
        }
    }
    /* 3. Restore saved Peripheral (Touch/Palm/LED/IMU/Sleep) config if present */
    uint8_t ebuf[PHON_PERIPH_CFG_EXT_WIRE_BYTES];
    if (phon_kv_get(&g_kv, PHON_KV_KEY_PERIPH_CFG, ebuf, sizeof(ebuf), &len) == PHON_KV_OK &&
        len == sizeof(ebuf)) {
        const bool need_heal = (ebuf[9] != (uint8_t)PHON_LED_MODE_OFF_SILENT &&
                                (ebuf[11] & PHON_LED_COLOR_BOTH) == 0u);
        if (need_heal) {
            ebuf[11] = PHON_LED_COLOR_BOTH;
        }
        if (periph_apply_ext_impl(ebuf, true)) {
            periph_pack_ext(g_periph_kv_shadow);
            if (need_heal) {
                kv_mark_dirty(PHON_KV_DIRTY_PERIPH, false);
            }
        }
    }
    /* 4. Restore saved Wave 3 Ecosystem (Multipoint/FastPair/FindMy) config */
    phon_eco_persist_blob_t eco_blob;
    if (phon_kv_get(&g_kv, PHON_KV_KEY_ECOSYSTEM, &eco_blob, sizeof(eco_blob), &len) == PHON_KV_OK &&
        len == sizeof(eco_blob)) {
        (void)phon_ecosystem_import_persist(&eco_blob);
    }
    /* 5. Restore saved Smart ANC (Speak-to-Chat / Wind / Anti-Shock / QuietRoom) config */
    uint8_t sbuf[PHON_SMART_ANC_CFG_WIRE_BYTES];
    if (phon_kv_get(&g_kv, PHON_KV_KEY_SMART_ANC, sbuf, sizeof(sbuf), &len) == PHON_KV_OK &&
        len == sizeof(sbuf)) {
        if (phon_smart_anc_apply_wire_cfg(sbuf)) {
            memcpy(g_smart_anc_kv_shadow, sbuf, sizeof(g_smart_anc_kv_shadow));
        }
    }
    /* 6. Restore saved ANC mode/depth/wind & Audio Cue config */
    uint8_t abuf[3];
    if (phon_kv_get(&g_kv, PHON_KV_KEY_ANC_CFG, abuf, sizeof(abuf), &len) == PHON_KV_OK &&
        len == sizeof(abuf) && abuf[0] <= 3u && abuf[1] >= 1u && abuf[1] <= 3u) {
        (void)phon_anc_set_mode((phon_anc_mode_t)abuf[0], (phon_anc_depth_t)abuf[1], abuf[2] != 0u);
    }
    uint8_t cbuf[PHON_CUE_CONFIG_WIRE_BYTES];
    if (phon_kv_get(&g_kv, PHON_KV_KEY_CUE_CFG, cbuf, sizeof(cbuf), &len) == PHON_KV_OK &&
        len == sizeof(cbuf)) {
        (void)phon_cues_set_config(cbuf[0] != 0u, cbuf[1], phon_wire_rd_le32(&cbuf[2]));
    }
    /* 7. Load saved persistent BT audio mode (Classic LDAC / Classic AAC / LE Unicast / Auracast) */
    g_saved_bt_mode_valid = false;
    g_saved_bt_mode = PHON_BT_MODE_CLASSIC_LDAC;
    uint8_t bt_mode_byte = 0u;
    if (phon_kv_get(&g_kv, PHON_KV_KEY_BT_MODE, &bt_mode_byte, sizeof(bt_mode_byte), &len) == PHON_KV_OK &&
        len == sizeof(bt_mode_byte) && bt_mode_byte <= PHON_BT_MODE_AURACAST_BIS) {
        g_saved_bt_mode = bt_mode_byte;
        g_saved_bt_mode_valid = true;
    }
    /* 8. Load saved persistent Bluetooth device name & optional PnP VID/PID spoof */
    phon_proto_restore_saved_device_name();
    phon_proto_restore_saved_pnp_id();
}

static bool kv_flush_one_dirty(void)
{
    const uint32_t mask = g_kv_dirty_mask;
    if (mask == 0u || !kv_ensure_mounted()) {
        return false;
    }
    phon_hal_wdt_kick();
    if ((mask & PHON_KV_DIRTY_PEQ) != 0u) {
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_PEQ;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_PEQ_STUDIO,
                         &g_studio.saved, sizeof(g_studio.saved));
    } else if ((mask & PHON_KV_DIRTY_PSYCHO) != 0u) {
        uint8_t snap[PHON_PSYCHO_CFG_WIRE_BYTES];
        memcpy(snap, g_psycho_kv_shadow, sizeof(snap));
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_PSYCHO;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_PSYCHO_CFG, snap, sizeof(snap));
    } else if ((mask & PHON_KV_DIRTY_PERIPH) != 0u) {
        uint8_t snap[PHON_PERIPH_CFG_EXT_WIRE_BYTES];
        memcpy(snap, g_periph_kv_shadow, sizeof(snap));
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_PERIPH;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_PERIPH_CFG, snap, sizeof(snap));
    } else if ((mask & PHON_KV_DIRTY_ECO) != 0u) {
        phon_eco_persist_blob_t eco_blob;
        phon_ecosystem_export_persist(&eco_blob);
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_ECO;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_ECOSYSTEM, &eco_blob, sizeof(eco_blob));
    } else if ((mask & PHON_KV_DIRTY_SMART_ANC) != 0u) {
        uint8_t snap[PHON_SMART_ANC_CFG_WIRE_BYTES];
        memcpy(snap, g_smart_anc_kv_shadow, sizeof(snap));
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_SMART_ANC;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_SMART_ANC, snap, sizeof(snap));
    } else if ((mask & PHON_KV_DIRTY_ANC) != 0u) {
        uint8_t snap[3] = {
            (uint8_t)phon_anc_get_mode(),
            (uint8_t)phon_anc_get_depth(),
            phon_anc_get_wind_noise_cancel() ? 1u : 0u
        };
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_ANC;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_ANC_CFG, snap, sizeof(snap));
    } else if ((mask & PHON_KV_DIRTY_CUE) != 0u) {
        bool en = false;
        uint8_t vol = 0u;
        uint32_t cues_mask = 0u;
        phon_cues_get_config(&en, &vol, &cues_mask);
        uint8_t snap[PHON_CUE_CONFIG_WIRE_BYTES];
        snap[0] = en ? 1u : 0u;
        snap[1] = vol;
        phon_wire_wr_le32(&snap[2], cues_mask);
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_CUE;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_CUE_CFG, snap, sizeof(snap));
    } else if ((mask & PHON_KV_DIRTY_BT_MODE) != 0u) {
        uint8_t mode = phon_bt_audio_get_mode();
        if (mode > PHON_BT_MODE_AURACAST_BIS) {
            mode = g_saved_bt_mode;
        }
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_BT_MODE;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_BT_MODE, &mode, sizeof(mode));
    } else if ((mask & PHON_KV_DIRTY_DEV_NAME) != 0u) {
        const char *name = phon_hal_bt_get_device_name();
        const size_t n = (name != NULL) ? strlen(name) : 0u;
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_DEV_NAME;
        if (n >= 1u && n <= PHON_DEVICE_NAME_MAX_BYTES) {
            (void)phon_kv_put(&g_kv, PHON_KV_KEY_DEVICE_NAME, name, n);
        }
    } else if ((mask & PHON_KV_DIRTY_PNP_CFG) != 0u) {
        phon_bt_pnp_cfg_t pnp;
        phon_hal_bt_get_pnp_id(&pnp);
        uint8_t snap[PHON_PNP_CFG_WIRE_BYTES];
        snap[0] = pnp.enabled ? 1u : 0u;
        snap[1] = pnp.vendor_id_source;
        phon_wire_wr_le16(&snap[2], pnp.vendor_id);
        phon_wire_wr_le16(&snap[4], pnp.product_id);
        phon_wire_wr_le16(&snap[6], pnp.version);
        g_kv_dirty_mask &= ~PHON_KV_DIRTY_PNP_CFG;
        (void)phon_kv_put(&g_kv, PHON_KV_KEY_PNP_CFG, snap, sizeof(snap));
    } else {
        return false;
    }
    phon_hal_wdt_kick();
    if (g_kv_dirty_mask == 0u) {
        g_kv_flush_urgent = false;
    }
    return true;
}

bool phon_proto_kv_has_urgent(void);
bool phon_proto_kv_has_urgent(void)
{
    return g_kv_flush_urgent;
}

void phon_proto_kv_request_urgent_flush(void)
{
    phon_hal_proto_lock();
    if (g_studio_ready && g_studio.dirty) {
        phon_peq_studio_commit_save(&g_studio);
        g_kv_dirty_since_ms = phon_hal_uptime_ms();
        g_kv_dirty_mask |= PHON_KV_DIRTY_PEQ;
        g_kv_flush_urgent = true;
    } else if (g_kv_dirty_mask != 0u) {
        g_kv_flush_urgent = true;
    }
    phon_hal_proto_unlock();
}

bool phon_proto_kv_flush_poll(uint32_t now_ms)
{
    phon_hal_proto_lock();
    bool flushed = false;
    if (g_kv_dirty_mask != 0u) {
        const uint32_t delay_ms = g_kv_flush_urgent ? PHON_KV_SAVE_URGENT_MS : PHON_KV_DEBOUNCE_MS;
        if ((now_ms - g_kv_dirty_since_ms) >= delay_ms) {
            flushed = kv_flush_one_dirty();
        }
    }
    phon_hal_proto_unlock();
    return flushed;
}

void phon_proto_kv_flush_now(void)
{
    phon_hal_proto_lock();
    if (g_studio_ready && g_studio.dirty) {
        phon_peq_studio_commit_save(&g_studio);
        g_kv_dirty_since_ms = phon_hal_uptime_ms();
        g_kv_dirty_mask |= PHON_KV_DIRTY_PEQ;
        g_kv_flush_urgent = true;
    }
    while (kv_flush_one_dirty()) {
    }
    phon_hal_proto_unlock();
}
