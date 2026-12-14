/*
 * Phon S40 Firmware — Bluetooth Ecosystem Service (Wave 3: D1, D2, D3)
 *
 * Pure portable C11 service (zero platform #ifdefs, zero synchronous flash I/O).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/ecosystem.h"
#include "phon/proto/gatt_wire.h"

#include "phon/hal/pm.h"
#include "phon/hal/types.h"
#include "phon/services/audio_router.h"
#include "phon/services/ota_dualbank.h"

#include <string.h>

#define PHON_ECO_SIREN_DEFAULT_TIMEOUT_S  60u
#define PHON_ECO_SIREN_CADENCE_MS         700u
#define PHON_ECO_MP_POLL_MS               500u
#define PHON_ECO_DEFAULT_SP_NAME          PHON_BLE_NAME_CLASSIC

static struct {
    bool                       inited;

    /* D1: Multipoint */
    bool                       mp_enabled;
    phon_bt_multipoint_policy_t mp_policy;
    uint32_t                   mp_last_poll_ms;
    uint8_t                    mp_last_wire[PHON_ECO_MP_MAX_WIRE_LEN];
    uint16_t                   mp_last_wire_len;

    /* D2: Fast Pair + Swift Pair */
    phon_eco_pairing_cfg_t      pair_cfg;
    uint8_t                    fp_priv_key[PHON_ECO_FP_KEY_LEN];
    bool                       fp_key_loaded;
    uint8_t                    fp_account_keys[PHON_ECO_FP_MAX_ACCOUNT_KEYS][PHON_ECO_FP_ACCOUNT_KEY_LEN];
    uint8_t                    fp_account_key_count;
    uint8_t                    fp_account_key_next;

    /* D3: Find-My Siren + Offline Beacons + Periodic Wake */
    uint8_t                    fm_mode_flags;
    uint8_t                    siren_vol_pct;
    bool                       siren_on;
    uint32_t                   siren_end_ms;
    uint32_t                   siren_next_pulse_ms;
    uint8_t                    siren_pulse_idx;
    bool                       saved_cue_en;
    uint8_t                    saved_cue_vol;
    uint32_t                   saved_cue_mask;
    bool                       cue_saved;

    uint16_t                   wake_interval_s;
    uint8_t                    burst_s;
    int8_t                     fm_tx_dbm;
    uint8_t                    rot_min;
    uint8_t                    apple_key[PHON_ECO_FM_APPLE_KEY_LEN];
    bool                       apple_key_loaded;
    uint8_t                    google_key[PHON_ECO_FM_GOOGLE_KEY_LEN];
    bool                       google_key_loaded;
    uint32_t                   beacon_epoch;
    uint32_t                   last_rot_ms;

    /* Periodic soft_poweroff wake burst state */
    bool                       burst_active;
    bool                       burst_tx_started;
    bool                       reenter_soff_ready;
    uint32_t                   burst_start_ms;
    uint32_t                   burst_end_ms;
} g_eco;

static bool mem_is_nonzero(const uint8_t *buf, size_t len)
{
    uint8_t acc = 0u;
    for (size_t i = 0u; i < len; ++i) {
        acc |= buf[i];
    }
    return acc != 0u;
}

static void put_le16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static void put_le32(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

static void eco_ensure_defaults(void)
{
    if (g_eco.inited) {
        return;
    }
    memset(&g_eco, 0, sizeof(g_eco));
    g_eco.inited = true;
    g_eco.mp_enabled = true;
    g_eco.mp_policy = PHON_BT_MP_POLICY_CALL_PRIO;

    g_eco.pair_cfg.fp_tx_dbm = -18;
    g_eco.pair_cfg.sp_interval_ms = 250u;
    g_eco.pair_cfg.sp_icon = 0u;
    memcpy(g_eco.pair_cfg.sp_name, PHON_ECO_DEFAULT_SP_NAME, sizeof(PHON_ECO_DEFAULT_SP_NAME));

    g_eco.siren_vol_pct = 90u;
    g_eco.wake_interval_s = 300u;
    g_eco.burst_s = 5u;
    g_eco.fm_tx_dbm = 0;
    g_eco.rot_min = 0u;
}

static uint8_t eco_build_gfps_account_data(uint8_t out[16])
{
    const uint8_t n = g_eco.fp_account_key_count;
    if (n == 0u || n > PHON_ECO_FP_MAX_ACCOUNT_KEYS) {
        return 0u;
    }
    /* GFPS v2 Bloom filter length: s = floor(1.2 * n + 3) -> 4..9 bytes for n=1..5 */
    const uint8_t s = (uint8_t)((6u * (unsigned)n) / 5u + 3u);
    uint8_t salt_seed[16];
    uint8_t salt_hash[32];
    memcpy(salt_seed, g_eco.fp_account_keys[0], 12u);
    put_le32(&salt_seed[12], g_eco.beacon_epoch ^ 0x47465053u);
    phon_sha256_compute(salt_seed, sizeof(salt_seed), salt_hash);
    const uint8_t salt0 = salt_hash[0];
    const uint8_t salt1 = salt_hash[1];

    uint8_t filter[9];
    memset(filter, 0, sizeof(filter));
    const uint32_t bit_mod = (uint32_t)s * 8u;
    for (uint8_t i = 0u; i < n; ++i) {
        uint8_t v[18];
        uint8_t x[32];
        memcpy(v, g_eco.fp_account_keys[i], PHON_ECO_FP_ACCOUNT_KEY_LEN);
        v[16] = salt0;
        v[17] = salt1;
        phon_sha256_compute(v, sizeof(v), x);
        for (unsigned j = 0u; j < 8u; ++j) {
            const uint32_t w = ((uint32_t)x[j * 4u + 0u] << 24u) |
                               ((uint32_t)x[j * 4u + 1u] << 16u) |
                               ((uint32_t)x[j * 4u + 2u] << 8u) |
                               (uint32_t)x[j * 4u + 3u];
            const uint32_t m = w % bit_mod;
            filter[m / 8u] |= (uint8_t)(1u << (m % 8u));
        }
    }

    /* Pack GFPS Non-Discoverable Service Data payload:
     * [0x00 (ver=0), (s<<4)|0x00 (Account Key Filter, show UI), filter[s], 0x21 (2B Salt), salt[2]] */
    out[0] = 0x00u;
    out[1] = (uint8_t)((s << 4u) | 0x00u);
    memcpy(&out[2], filter, s);
    out[2u + s] = 0x21u;
    out[3u + s] = salt0;
    out[4u + s] = salt1;
    return (uint8_t)(5u + s);
}

static void eco_push_pairing_adv(void)
{
    phon_hal_pairing_adv_cfg_t hal_cfg;
    memset(&hal_cfg, 0, sizeof(hal_cfg));
    hal_cfg.fp_enabled = (g_eco.pair_cfg.flags & PHON_ECO_PAIR_FLAG_FP_EN) != 0u;
    hal_cfg.fp_discoverable_only = (g_eco.pair_cfg.flags & PHON_ECO_PAIR_FLAG_FP_DISC_ONLY) != 0u;
    memcpy(hal_cfg.fp_model_id, g_eco.pair_cfg.fp_model_id, 3u);
    hal_cfg.fp_tx_dbm = g_eco.pair_cfg.fp_tx_dbm;
    if (hal_cfg.fp_enabled && g_eco.fp_account_key_count > 0u) {
        hal_cfg.fp_account_filter_len = eco_build_gfps_account_data(hal_cfg.fp_account_filter);
    }
    hal_cfg.sp_enabled = (g_eco.pair_cfg.flags & PHON_ECO_PAIR_FLAG_SP_EN) != 0u;
    hal_cfg.sp_interval_ms = g_eco.pair_cfg.sp_interval_ms;
    hal_cfg.sp_icon = g_eco.pair_cfg.sp_icon;
    memcpy(hal_cfg.sp_name, g_eco.pair_cfg.sp_name, PHON_SP_NAME_MAX_LEN);
    (void)phon_hal_bt_set_pairing_adv(&hal_cfg);
}

static void eco_build_apple_beacon(phon_hal_findmy_adv_cfg_t *out)
{
    uint8_t eff_key[PHON_ECO_FM_APPLE_KEY_LEN];
    if (g_eco.rot_min == 0u) {
        memcpy(eff_key, g_eco.apple_key, sizeof(eff_key));
    } else {
        uint8_t in[PHON_ECO_FM_APPLE_KEY_LEN + 8u];
        uint8_t digest[32];
        memcpy(in, g_eco.apple_key, PHON_ECO_FM_APPLE_KEY_LEN);
        in[28] = 'A'; in[29] = 'P'; in[30] = 'F'; in[31] = 'M';
        put_le32(&in[32], g_eco.beacon_epoch);
        phon_sha256_compute(in, sizeof(in), digest);
        memcpy(eff_key, digest, sizeof(eff_key));
    }
    /* OpenHaystack / MaclessHaystack 31-byte Apple Offline Finding packet.
     * br50 stores BLE MAC little-endian (addr[5] is MSB on air). */
    for (size_t i = 0u; i < 6u; ++i) {
        out->apple_addr[i] = eff_key[5u - i];
    }
    out->apple_addr[5] |= 0xC0u; /* BLE Random Static Address MSB */
    out->apple_payload[0] = 0x1Eu;
    out->apple_payload[1] = 0xFFu;
    out->apple_payload[2] = 0x4Cu;
    out->apple_payload[3] = 0x00u;
    out->apple_payload[4] = 0x12u;
    out->apple_payload[5] = 0x19u;
    out->apple_payload[6] = 0x10u; /* Status: normal battery */
    memcpy(&out->apple_payload[7], &eff_key[6], 22u);
    out->apple_payload[29] = (uint8_t)((eff_key[0] >> 6u) & 0x03u);
    out->apple_payload[30] = 0x00u;
    out->apple_payload_len = 31u;
    out->apple_enabled = true;
}

static void eco_build_google_beacon(phon_hal_findmy_adv_cfg_t *out)
{
    uint8_t in[PHON_ECO_FM_GOOGLE_KEY_LEN + 12u];
    uint8_t digest[32];
    memcpy(in, g_eco.google_key, PHON_ECO_FM_GOOGLE_KEY_LEN);
    memcpy(&in[32], "FMDN-EID", 8u);
    put_le32(&in[40], g_eco.beacon_epoch);
    phon_sha256_compute(in, sizeof(in), digest);

    /* Non-resolvable private address (addr[5] is MSB on air -> top 2 bits 0b00) */
    memcpy(out->google_addr, &digest[24], 6u);
    out->google_addr[5] &= 0x3Fu;

    /* Google FMDN Service Data UUID 0xFEAA, Frame Type 0x40 + 20B EID + hashed flags */
    out->google_payload[0] = 0x02u;
    out->google_payload[1] = 0x01u;
    out->google_payload[2] = 0x06u;
    out->google_payload[3] = 0x19u; /* 1 (type) + 2 (UUID) + 1 (frame) + 20 (EID) + 1 (flags) */
    out->google_payload[4] = 0x16u;
    out->google_payload[5] = 0xAAu;
    out->google_payload[6] = 0xFEu;
    out->google_payload[7] = 0x40u;
    memcpy(&out->google_payload[8], digest, 20u);
    out->google_payload[28] = digest[20];
    out->google_payload_len = 29u;
    out->google_enabled = true;
}

static void eco_push_findmy_adv_and_wake(void)
{
    phon_hal_findmy_adv_cfg_t hal_cfg;
    memset(&hal_cfg, 0, sizeof(hal_cfg));
    hal_cfg.tx_dbm = g_eco.fm_tx_dbm;

    const bool apple_active = ((g_eco.fm_mode_flags & PHON_ECO_FM_FLAG_APPLE_EN) != 0u) &&
                              g_eco.apple_key_loaded;
    const bool google_active = ((g_eco.fm_mode_flags & PHON_ECO_FM_FLAG_GOOGLE_EN) != 0u) &&
                               g_eco.google_key_loaded;
    if (apple_active) {
        eco_build_apple_beacon(&hal_cfg);
    }
    if (google_active) {
        eco_build_google_beacon(&hal_cfg);
    }
    (void)phon_hal_bt_set_findmy_adv(&hal_cfg);

    const bool wake_en = ((g_eco.fm_mode_flags & PHON_ECO_FM_FLAG_PERIODIC_WAKE) != 0u) &&
                         (apple_active || google_active);
    (void)phon_hal_bt_schedule_findmy_wake(wake_en, g_eco.wake_interval_s, g_eco.burst_s);
}

static void eco_notify_mp_if_changed(bool force)
{
    uint8_t wire[PHON_ECO_MP_MAX_WIRE_LEN];
    const uint16_t len = phon_ecosystem_mp_encode_state(wire, (uint16_t)sizeof(wire));
    if (len == 0u) {
        return;
    }
    if (!force && len == g_eco.mp_last_wire_len &&
        memcmp(wire, g_eco.mp_last_wire, len) == 0) {
        return;
    }
    memcpy(g_eco.mp_last_wire, wire, len);
    g_eco.mp_last_wire_len = len;
    (void)phon_hal_gatt_notify_telemetry(PHON_ECO_EVT_MULTIPOINT_CHANGED, wire, len);
}

static void eco_stop_siren_internal(void)
{
    g_eco.siren_on = false;
    g_eco.siren_end_ms = 0u;
    if (g_eco.cue_saved) {
        (void)phon_cues_set_config(g_eco.saved_cue_en, g_eco.saved_cue_vol, g_eco.saved_cue_mask);
        g_eco.cue_saved = false;
    }
}

int phon_ecosystem_init(void)
{
    g_eco.inited = false;
    eco_ensure_defaults();
    (void)phon_hal_bt_multipoint_set_enabled(g_eco.mp_enabled);
    (void)phon_hal_bt_multipoint_set_policy(g_eco.mp_policy);

    if (phon_hal_bt_was_findmy_wake()) {
        const uint32_t now_ms = phon_hal_uptime_ms();
        g_eco.burst_active = true;
        g_eco.burst_tx_started = false;
        g_eco.reenter_soff_ready = false;
        g_eco.burst_start_ms = now_ms;
        g_eco.burst_end_ms = now_ms + ((uint32_t)g_eco.burst_s * 1000u);
    }
    return PHON_OK;
}

void phon_ecosystem_tick(uint32_t now_ms)
{
    eco_ensure_defaults();

    /* 1. Find-My loud siren cadence (zero-overhead branch when off) */
    if (g_eco.siren_on) {
        if ((int32_t)(now_ms - g_eco.siren_end_ms) >= 0) {
            eco_stop_siren_internal();
        } else if ((int32_t)(now_ms - g_eco.siren_next_pulse_ms) >= 0) {
            const phon_cue_id_t cue = ((g_eco.siren_pulse_idx++ & 1u) == 0u)
                ? PHON_CUE_MODE_AURACAST : PHON_CUE_DFU_OR_OTA;
            (void)phon_cues_play(cue, false);
            g_eco.siren_next_pulse_ms = now_ms + PHON_ECO_SIREN_CADENCE_MS;
        }
    }

    /* 2. EID / key rotation when Find-My beacon is active and rot_min > 0 */
    if (g_eco.rot_min >= 15u &&
        (g_eco.fm_mode_flags & (PHON_ECO_FM_FLAG_APPLE_EN | PHON_ECO_FM_FLAG_GOOGLE_EN)) != 0u) {
        const uint32_t rot_ms = (uint32_t)g_eco.rot_min * 60000u;
        if ((now_ms - g_eco.last_rot_ms) >= rot_ms) {
            g_eco.last_rot_ms = now_ms;
            g_eco.beacon_epoch++;
            eco_push_findmy_adv_and_wake();
            if ((g_eco.pair_cfg.flags & PHON_ECO_PAIR_FLAG_FP_EN) != 0u && g_eco.fp_key_loaded) {
                eco_push_pairing_adv();
            }
        }
    }

    /* 3. Periodic soft_poweroff wake burst timer:
     * Wait for BLE stack init (phon_hal_ble_diag().adv_requested) before counting down
     * burst_s so the beacon actually transmits on air after KV restore + BT_STATUS_INIT_OK.
     * On platforms without controller diagnostics (Mode A sim), count down immediately. */
    if (g_eco.burst_active) {
        if (!g_eco.burst_tx_started) {
            phon_ble_diag_t diag;
            memset(&diag, 0, sizeof(diag));
            if (!phon_hal_ble_diag(&diag)) {
                g_eco.burst_tx_started = true;
            } else if (diag.adv_requested) {
                eco_push_findmy_adv_and_wake();
                g_eco.burst_tx_started = true;
                g_eco.burst_end_ms = now_ms + ((uint32_t)g_eco.burst_s * 1000u);
            } else if ((now_ms - g_eco.burst_start_ms) >= 8000u) {
                /* Safety fallback if BT stack fails to come up: never drain battery awake. */
                g_eco.burst_active = false;
                g_eco.reenter_soff_ready = true;
            }
        }
        if (g_eco.burst_active && g_eco.burst_tx_started &&
            (int32_t)(now_ms - g_eco.burst_end_ms) >= 0) {
            g_eco.burst_active = false;
            g_eco.reenter_soff_ready = true;
        }
    }

    /* 4. Throttled multipoint host-change notification (evt 0x09) */
    if ((now_ms - g_eco.mp_last_poll_ms) >= PHON_ECO_MP_POLL_MS) {
        g_eco.mp_last_poll_ms = now_ms;
        eco_notify_mp_if_changed(false);
    }
}

/* ==================== D1: Dual-Mode Multipoint (0x25) ==================== */

void phon_ecosystem_mp_get_state(phon_eco_multipoint_state_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    memset(out, 0, sizeof(*out));
    out->enabled = g_eco.mp_enabled;
    out->policy = g_eco.mp_policy;
    out->active_slot = 0xFFu;
    uint8_t active = 0xFFu;
    uint8_t cnt = phon_hal_bt_multipoint_get_hosts(out->hosts, PHON_BT_MAX_HOSTS, &active);
    if (cnt > PHON_BT_MAX_HOSTS) {
        cnt = PHON_BT_MAX_HOSTS;
    }
    out->host_count = cnt;
    out->active_slot = (active < cnt) ? active : 0xFFu;
}

int phon_ecosystem_mp_set_cfg(bool enabled, phon_bt_multipoint_policy_t policy)
{
    eco_ensure_defaults();
    if ((uint8_t)policy > (uint8_t)PHON_BT_MP_POLICY_MANUAL_LOCK) {
        return PHON_ERR_ARG;
    }
    g_eco.mp_enabled = enabled;
    g_eco.mp_policy = policy;
    int rc = phon_hal_bt_multipoint_set_enabled(enabled);
    if (rc == PHON_OK) {
        rc = phon_hal_bt_multipoint_set_policy(policy);
    }
    eco_notify_mp_if_changed(true);
    return rc;
}

int phon_ecosystem_mp_switch_active(uint8_t slot)
{
    eco_ensure_defaults();
    if (slot >= PHON_BT_MAX_HOSTS) {
        return PHON_ERR_ARG;
    }
    int rc = phon_hal_bt_multipoint_switch_active(slot);
    if (rc == PHON_OK) {
        eco_notify_mp_if_changed(true);
    }
    return rc;
}

int phon_ecosystem_mp_disconnect_host(uint8_t slot)
{
    eco_ensure_defaults();
    if (slot >= PHON_BT_MAX_HOSTS) {
        return PHON_ERR_ARG;
    }
    int rc = phon_hal_bt_multipoint_disconnect_host(slot);
    if (rc == PHON_OK) {
        eco_notify_mp_if_changed(true);
    }
    return rc;
}

uint16_t phon_ecosystem_mp_encode_state(uint8_t *out, uint16_t cap)
{
    if (out == NULL || cap < 4u) {
        return 0u;
    }
    phon_eco_multipoint_state_t st;
    phon_ecosystem_mp_get_state(&st);
    const uint16_t needed = (uint16_t)(4u + (uint16_t)st.host_count * PHON_ECO_MP_HOST_WIRE_LEN);
    if (cap < needed) {
        return 0u;
    }
    out[0] = st.enabled ? 1u : 0u;
    out[1] = (uint8_t)st.policy;
    out[2] = st.active_slot;
    out[3] = st.host_count;
    for (uint8_t i = 0u; i < st.host_count; ++i) {
        uint8_t *p = &out[4u + (size_t)i * PHON_ECO_MP_HOST_WIRE_LEN];
        memcpy(&p[0], st.hosts[i].mac, 6u);
        p[6] = st.hosts[i].flags;
        p[7] = (uint8_t)st.hosts[i].rssi;
        memcpy(&p[8], st.hosts[i].name, PHON_BT_HOST_NAME_LEN);
        p[8u + PHON_BT_HOST_NAME_LEN - 1u] = '\0';
    }
    return needed;
}

/* ==================== D2: Fast Pair & Swift Pair (0x26) ==================== */

void phon_ecosystem_pairing_get_cfg(phon_eco_pairing_cfg_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    *out = g_eco.pair_cfg;
    out->flags = (uint8_t)((out->flags & PHON_ECO_PAIR_WRITABLE_MASK) |
                           (g_eco.fp_key_loaded ? PHON_ECO_PAIR_FLAG_FP_KEY_LOADED : 0u));
}

int phon_ecosystem_pairing_set_cfg(const phon_eco_pairing_cfg_t *cfg)
{
    eco_ensure_defaults();
    if (cfg == NULL) {
        return PHON_ERR_ARG;
    }
    if (cfg->fp_tx_dbm < -100 || cfg->fp_tx_dbm > 20 ||
        cfg->sp_interval_ms < 100u || cfg->sp_interval_ms > 2000u ||
        cfg->sp_icon > 1u) {
        return PHON_ERR_ARG;
    }
    g_eco.pair_cfg.flags = (uint8_t)(cfg->flags & PHON_ECO_PAIR_WRITABLE_MASK);
    memcpy(g_eco.pair_cfg.fp_model_id, cfg->fp_model_id, 3u);
    g_eco.pair_cfg.fp_tx_dbm = cfg->fp_tx_dbm;
    g_eco.pair_cfg.sp_interval_ms = cfg->sp_interval_ms;
    g_eco.pair_cfg.sp_icon = cfg->sp_icon;
    memset(g_eco.pair_cfg.sp_name, 0, sizeof(g_eco.pair_cfg.sp_name));
    size_t n = 0u;
    while (n + 1u < PHON_SP_NAME_MAX_LEN && cfg->sp_name[n] != '\0') {
        g_eco.pair_cfg.sp_name[n] = cfg->sp_name[n];
        ++n;
    }
    if (n == 0u) {
        memcpy(g_eco.pair_cfg.sp_name, PHON_ECO_DEFAULT_SP_NAME, sizeof(PHON_ECO_DEFAULT_SP_NAME));
    }
    eco_push_pairing_adv();
    return PHON_OK;
}

int phon_ecosystem_pairing_set_fp_key(const uint8_t priv_key32[PHON_ECO_FP_KEY_LEN])
{
    eco_ensure_defaults();
    if (priv_key32 == NULL) {
        return PHON_ERR_ARG;
    }
    if (mem_is_nonzero(priv_key32, PHON_ECO_FP_KEY_LEN)) {
        memcpy(g_eco.fp_priv_key, priv_key32, PHON_ECO_FP_KEY_LEN);
        g_eco.fp_key_loaded = true;
    } else {
        memset(g_eco.fp_priv_key, 0, sizeof(g_eco.fp_priv_key));
        g_eco.fp_key_loaded = false;
    }
    if ((g_eco.pair_cfg.flags & PHON_ECO_PAIR_FLAG_FP_EN) != 0u) {
        eco_push_pairing_adv();
    }
    return PHON_OK;
}

bool phon_ecosystem_get_fp_priv_key(uint8_t out_key32[PHON_ECO_FP_KEY_LEN])
{
    eco_ensure_defaults();
    if (!g_eco.fp_key_loaded || out_key32 == NULL) {
        return false;
    }
    memcpy(out_key32, g_eco.fp_priv_key, PHON_ECO_FP_KEY_LEN);
    return true;
}

int phon_ecosystem_add_fp_account_key(const uint8_t key16[PHON_ECO_FP_ACCOUNT_KEY_LEN])
{
    eco_ensure_defaults();
    if (key16 == NULL || key16[0] != 0x04u) {
        return PHON_ERR_ARG;
    }
    for (uint8_t i = 0u; i < g_eco.fp_account_key_count; ++i) {
        if (memcmp(g_eco.fp_account_keys[i], key16, PHON_ECO_FP_ACCOUNT_KEY_LEN) == 0) {
            return PHON_OK;
        }
    }
    uint8_t slot = g_eco.fp_account_key_next % PHON_ECO_FP_MAX_ACCOUNT_KEYS;
    memcpy(g_eco.fp_account_keys[slot], key16, PHON_ECO_FP_ACCOUNT_KEY_LEN);
    g_eco.fp_account_key_next = (uint8_t)((slot + 1u) % PHON_ECO_FP_MAX_ACCOUNT_KEYS);
    if (g_eco.fp_account_key_count < PHON_ECO_FP_MAX_ACCOUNT_KEYS) {
        g_eco.fp_account_key_count++;
    }
    if ((g_eco.pair_cfg.flags & PHON_ECO_PAIR_FLAG_FP_EN) != 0u) {
        eco_push_pairing_adv();
    }
    return PHON_OK;
}

uint8_t phon_ecosystem_get_fp_account_keys(uint8_t out_keys[][PHON_ECO_FP_ACCOUNT_KEY_LEN],
                                          uint8_t max_keys)
{
    eco_ensure_defaults();
    const uint8_t n = (g_eco.fp_account_key_count < max_keys)
        ? g_eco.fp_account_key_count : max_keys;
    if (out_keys != NULL && n > 0u) {
        memcpy(out_keys, g_eco.fp_account_keys, (size_t)n * PHON_ECO_FP_ACCOUNT_KEY_LEN);
    }
    return g_eco.fp_account_key_count;
}

uint16_t phon_ecosystem_pairing_encode_cfg(uint8_t *out, uint16_t cap)
{
    if (out == NULL || cap < PHON_ECO_PAIR_WIRE_LEN) {
        return 0u;
    }
    phon_eco_pairing_cfg_t cfg;
    phon_ecosystem_pairing_get_cfg(&cfg);
    out[0] = cfg.flags;
    memcpy(&out[1], cfg.fp_model_id, 3u);
    out[4] = (uint8_t)cfg.fp_tx_dbm;
    put_le16(&out[5], cfg.sp_interval_ms);
    out[7] = cfg.sp_icon;
    memcpy(&out[8], cfg.sp_name, PHON_SP_NAME_MAX_LEN);
    return PHON_ECO_PAIR_WIRE_LEN;
}

/* ==================== D3: Find-My Siren & Beacons (0x27) ==================== */

void phon_ecosystem_findmy_get_state(phon_eco_findmy_state_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    memset(out, 0, sizeof(*out));
    uint8_t flags = (uint8_t)(g_eco.fm_mode_flags & PHON_ECO_FM_MODE_MASK);
    if (g_eco.siren_on) {
        flags |= PHON_ECO_FM_FLAG_SIREN_ON;
    }
    if (g_eco.apple_key_loaded) {
        flags |= PHON_ECO_FM_FLAG_APPLE_KEY_SET;
    }
    if (g_eco.google_key_loaded) {
        flags |= PHON_ECO_FM_FLAG_GOOGLE_KEY_SET;
    }
    out->flags = flags;
    out->siren_vol_pct = g_eco.siren_vol_pct;
    if (g_eco.siren_on) {
        const uint32_t now_ms = phon_hal_uptime_ms();
        const int32_t rem_ms = (int32_t)(g_eco.siren_end_ms - now_ms);
        out->siren_rem_s = (rem_ms > 0) ? (uint16_t)(((uint32_t)rem_ms + 999u) / 1000u) : 0u;
    }
    out->wake_interval_s = g_eco.wake_interval_s;
    out->burst_s = g_eco.burst_s;
    out->tx_dbm = g_eco.fm_tx_dbm;
    out->rot_min = g_eco.rot_min;
}

int phon_ecosystem_findmy_set_siren(bool on, uint8_t vol_pct, uint8_t timeout_s)
{
    eco_ensure_defaults();
    if (!on) {
        eco_stop_siren_internal();
        return PHON_OK;
    }
    if (vol_pct < 10u || vol_pct > 100u) {
        return PHON_ERR_ARG;
    }
    const uint16_t eff_timeout_s = (timeout_s == 0u) ? PHON_ECO_SIREN_DEFAULT_TIMEOUT_S : (uint16_t)timeout_s;
    if (!g_eco.cue_saved) {
        phon_cues_get_config(&g_eco.saved_cue_en, &g_eco.saved_cue_vol, &g_eco.saved_cue_mask);
        g_eco.cue_saved = true;
    }
    g_eco.siren_vol_pct = vol_pct;
    (void)phon_cues_set_config(true, vol_pct, PHON_CUE_ALL_ENABLED_MASK);

    const uint32_t now_ms = phon_hal_uptime_ms();
    g_eco.siren_on = true;
    g_eco.siren_end_ms = now_ms + ((uint32_t)eff_timeout_s * 1000u);
    g_eco.siren_next_pulse_ms = now_ms + PHON_ECO_SIREN_CADENCE_MS;
    g_eco.siren_pulse_idx = 1u;
    (void)phon_cues_play(PHON_CUE_MODE_AURACAST, false);
    return PHON_OK;
}

int phon_ecosystem_findmy_set_beacon_cfg(uint8_t mode_flags,
                                        uint16_t wake_interval_s,
                                        uint8_t burst_s,
                                        int8_t tx_dbm,
                                        uint8_t rot_min)
{
    eco_ensure_defaults();
    if (wake_interval_s < 30u || wake_interval_s > 3600u ||
        burst_s < 1u || burst_s > 15u ||
        tx_dbm < -40 || tx_dbm > 8 ||
        (rot_min != 0u && (rot_min < 15u || rot_min > 240u))) {
        return PHON_ERR_ARG;
    }
    g_eco.fm_mode_flags = (uint8_t)(mode_flags & PHON_ECO_FM_MODE_MASK);
    g_eco.wake_interval_s = wake_interval_s;
    g_eco.burst_s = burst_s;
    g_eco.fm_tx_dbm = tx_dbm;
    g_eco.rot_min = rot_min;
    const uint32_t now_ms = phon_hal_uptime_ms();
    g_eco.last_rot_ms = now_ms;
    if (g_eco.burst_active) {
        /* Honor restored burst_s after KV import (phon_proto_restore_saved_configs). */
        g_eco.burst_end_ms = now_ms + ((uint32_t)g_eco.burst_s * 1000u);
    }
    eco_push_findmy_adv_and_wake();
    return PHON_OK;
}

int phon_ecosystem_findmy_set_key(uint8_t network, const uint8_t *key, uint8_t len)
{
    eco_ensure_defaults();
    if (len > 0u && key == NULL) {
        return PHON_ERR_ARG;
    }
    if (network == PHON_ECO_FM_NET_APPLE) {
        if (len != 0u && len != PHON_ECO_FM_APPLE_KEY_LEN) {
            return PHON_ERR_ARG;
        }
        if (len == PHON_ECO_FM_APPLE_KEY_LEN && mem_is_nonzero(key, len)) {
            memcpy(g_eco.apple_key, key, PHON_ECO_FM_APPLE_KEY_LEN);
            g_eco.apple_key_loaded = true;
        } else {
            memset(g_eco.apple_key, 0, sizeof(g_eco.apple_key));
            g_eco.apple_key_loaded = false;
        }
    } else if (network == PHON_ECO_FM_NET_GOOGLE) {
        if (len != 0u && len != PHON_ECO_FM_GOOGLE_KEY_LEN) {
            return PHON_ERR_ARG;
        }
        if (len == PHON_ECO_FM_GOOGLE_KEY_LEN && mem_is_nonzero(key, len)) {
            memcpy(g_eco.google_key, key, PHON_ECO_FM_GOOGLE_KEY_LEN);
            g_eco.google_key_loaded = true;
        } else {
            memset(g_eco.google_key, 0, sizeof(g_eco.google_key));
            g_eco.google_key_loaded = false;
        }
    } else {
        return PHON_ERR_ARG;
    }
    eco_push_findmy_adv_and_wake();
    return PHON_OK;
}

uint16_t phon_ecosystem_findmy_encode_state(uint8_t *out, uint16_t cap)
{
    if (out == NULL || cap < PHON_ECO_FM_WIRE_LEN) {
        return 0u;
    }
    phon_eco_findmy_state_t st;
    phon_ecosystem_findmy_get_state(&st);
    memset(out, 0, PHON_ECO_FM_WIRE_LEN);
    out[0] = st.flags;
    out[1] = st.siren_vol_pct;
    put_le16(&out[2], st.siren_rem_s);
    put_le16(&out[4], st.wake_interval_s);
    out[6] = st.burst_s;
    out[7] = (uint8_t)st.tx_dbm;
    out[8] = st.rot_min;
    return PHON_ECO_FM_WIRE_LEN;
}

bool phon_ecosystem_findmy_is_burst_active(void)
{
    eco_ensure_defaults();
    return g_eco.burst_active;
}

bool phon_ecosystem_findmy_should_reenter_soff(void)
{
    eco_ensure_defaults();
    return g_eco.reenter_soff_ready;
}

/* ==================== Async Persistence Helpers ==================== */

void phon_ecosystem_export_persist(phon_eco_persist_blob_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    memset(out, 0, sizeof(*out));
    out->version = PHON_ECO_PERSIST_VERSION;
    out->mp_enabled = g_eco.mp_enabled ? 1u : 0u;
    out->mp_policy = (uint8_t)g_eco.mp_policy;
    out->pair_flags = (uint8_t)(g_eco.pair_cfg.flags & PHON_ECO_PAIR_WRITABLE_MASK);
    memcpy(out->fp_model_id, g_eco.pair_cfg.fp_model_id, 3u);
    out->fp_tx_dbm = g_eco.pair_cfg.fp_tx_dbm;
    out->sp_interval_ms = g_eco.pair_cfg.sp_interval_ms;
    out->sp_icon = g_eco.pair_cfg.sp_icon;
    memcpy(out->sp_name, g_eco.pair_cfg.sp_name, PHON_SP_NAME_MAX_LEN);
    memcpy(out->fp_priv_key, g_eco.fp_priv_key, PHON_ECO_FP_KEY_LEN);
    out->fm_mode_flags = (uint8_t)(g_eco.fm_mode_flags & PHON_ECO_FM_MODE_MASK);
    out->fm_siren_vol_pct = g_eco.siren_vol_pct;
    out->fm_wake_interval_s = g_eco.wake_interval_s;
    out->fm_burst_s = g_eco.burst_s;
    out->fm_tx_dbm = g_eco.fm_tx_dbm;
    out->fm_rot_min = g_eco.rot_min;
    out->fm_key_flags = (uint8_t)((g_eco.apple_key_loaded ? 1u : 0u) |
                                  (g_eco.google_key_loaded ? 2u : 0u) |
                                  (g_eco.fp_key_loaded ? 4u : 0u));
    memcpy(out->fm_apple_key, g_eco.apple_key, PHON_ECO_FM_APPLE_KEY_LEN);
    memcpy(out->fm_google_key, g_eco.google_key, PHON_ECO_FM_GOOGLE_KEY_LEN);
}

int phon_ecosystem_import_persist(const phon_eco_persist_blob_t *in)
{
    eco_ensure_defaults();
    if (in == NULL || in->version != PHON_ECO_PERSIST_VERSION) {
        return PHON_ERR_ARG;
    }
    if (in->mp_policy <= (uint8_t)PHON_BT_MP_POLICY_MANUAL_LOCK) {
        g_eco.mp_enabled = (in->mp_enabled != 0u);
        g_eco.mp_policy = (phon_bt_multipoint_policy_t)in->mp_policy;
        (void)phon_hal_bt_multipoint_set_enabled(g_eco.mp_enabled);
        (void)phon_hal_bt_multipoint_set_policy(g_eco.mp_policy);
    }

    phon_eco_pairing_cfg_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.flags = in->pair_flags;
    memcpy(pcfg.fp_model_id, in->fp_model_id, 3u);
    pcfg.fp_tx_dbm = in->fp_tx_dbm;
    pcfg.sp_interval_ms = in->sp_interval_ms;
    pcfg.sp_icon = in->sp_icon;
    memcpy(pcfg.sp_name, in->sp_name, PHON_SP_NAME_MAX_LEN);
    if ((in->fm_key_flags & 4u) != 0u && mem_is_nonzero(in->fp_priv_key, PHON_ECO_FP_KEY_LEN)) {
        memcpy(g_eco.fp_priv_key, in->fp_priv_key, PHON_ECO_FP_KEY_LEN);
        g_eco.fp_key_loaded = true;
    } else {
        memset(g_eco.fp_priv_key, 0, sizeof(g_eco.fp_priv_key));
        g_eco.fp_key_loaded = false;
    }
    (void)phon_ecosystem_pairing_set_cfg(&pcfg);

    if ((in->fm_key_flags & 1u) != 0u && mem_is_nonzero(in->fm_apple_key, PHON_ECO_FM_APPLE_KEY_LEN)) {
        memcpy(g_eco.apple_key, in->fm_apple_key, PHON_ECO_FM_APPLE_KEY_LEN);
        g_eco.apple_key_loaded = true;
    } else {
        memset(g_eco.apple_key, 0, sizeof(g_eco.apple_key));
        g_eco.apple_key_loaded = false;
    }
    if ((in->fm_key_flags & 2u) != 0u && mem_is_nonzero(in->fm_google_key, PHON_ECO_FM_GOOGLE_KEY_LEN)) {
        memcpy(g_eco.google_key, in->fm_google_key, PHON_ECO_FM_GOOGLE_KEY_LEN);
        g_eco.google_key_loaded = true;
    } else {
        memset(g_eco.google_key, 0, sizeof(g_eco.google_key));
        g_eco.google_key_loaded = false;
    }
    if (in->fm_siren_vol_pct >= 10u && in->fm_siren_vol_pct <= 100u) {
        g_eco.siren_vol_pct = in->fm_siren_vol_pct;
    }
    (void)phon_ecosystem_findmy_set_beacon_cfg(in->fm_mode_flags, in->fm_wake_interval_s,
                                              in->fm_burst_s, in->fm_tx_dbm, in->fm_rot_min);
    return PHON_OK;
}
