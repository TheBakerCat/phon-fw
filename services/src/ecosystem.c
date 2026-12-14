/*
 * Phon S40 Firmware — Bluetooth Ecosystem Service (Wave 3: D1, D2, D3)
 *
 * Pure portable C11 service (zero platform #ifdefs, zero synchronous flash I/O).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/services/ecosystem.h"
#include "phon/proto/gatt_wire.h"

#include "s40/hal/pm.h"
#include "s40/hal/types.h"
#include "s40/services/audio_router.h"
#include "s40/services/ota_dualbank.h"

#include <string.h>

#define S40_ECO_SIREN_DEFAULT_TIMEOUT_S  60u
#define S40_ECO_SIREN_CADENCE_MS         700u
#define S40_ECO_MP_POLL_MS               500u
#define S40_ECO_DEFAULT_SP_NAME          PHON_BLE_NAME_CLASSIC

static struct {
    bool                       inited;

    /* D1: Multipoint */
    bool                       mp_enabled;
    s40_bt_multipoint_policy_t mp_policy;
    uint32_t                   mp_last_poll_ms;
    uint8_t                    mp_last_wire[S40_ECO_MP_MAX_WIRE_LEN];
    uint16_t                   mp_last_wire_len;

    /* D2: Fast Pair + Swift Pair */
    s40_eco_pairing_cfg_t      pair_cfg;
    uint8_t                    fp_priv_key[S40_ECO_FP_KEY_LEN];
    bool                       fp_key_loaded;
    uint8_t                    fp_account_keys[S40_ECO_FP_MAX_ACCOUNT_KEYS][S40_ECO_FP_ACCOUNT_KEY_LEN];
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
    uint8_t                    apple_key[S40_ECO_FM_APPLE_KEY_LEN];
    bool                       apple_key_loaded;
    uint8_t                    google_key[S40_ECO_FM_GOOGLE_KEY_LEN];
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
    g_eco.mp_policy = S40_BT_MP_POLICY_CALL_PRIO;

    g_eco.pair_cfg.fp_tx_dbm = -18;
    g_eco.pair_cfg.sp_interval_ms = 250u;
    g_eco.pair_cfg.sp_icon = 0u;
    memcpy(g_eco.pair_cfg.sp_name, S40_ECO_DEFAULT_SP_NAME, sizeof(S40_ECO_DEFAULT_SP_NAME));

    g_eco.siren_vol_pct = 90u;
    g_eco.wake_interval_s = 300u;
    g_eco.burst_s = 5u;
    g_eco.fm_tx_dbm = 0;
    g_eco.rot_min = 0u;
}

static uint8_t eco_build_gfps_account_data(uint8_t out[16])
{
    const uint8_t n = g_eco.fp_account_key_count;
    if (n == 0u || n > S40_ECO_FP_MAX_ACCOUNT_KEYS) {
        return 0u;
    }
    /* GFPS v2 Bloom filter length: s = floor(1.2 * n + 3) -> 4..9 bytes for n=1..5 */
    const uint8_t s = (uint8_t)((6u * (unsigned)n) / 5u + 3u);
    uint8_t salt_seed[16];
    uint8_t salt_hash[32];
    memcpy(salt_seed, g_eco.fp_account_keys[0], 12u);
    put_le32(&salt_seed[12], g_eco.beacon_epoch ^ 0x47465053u);
    s40_sha256_compute(salt_seed, sizeof(salt_seed), salt_hash);
    const uint8_t salt0 = salt_hash[0];
    const uint8_t salt1 = salt_hash[1];

    uint8_t filter[9];
    memset(filter, 0, sizeof(filter));
    const uint32_t bit_mod = (uint32_t)s * 8u;
    for (uint8_t i = 0u; i < n; ++i) {
        uint8_t v[18];
        uint8_t x[32];
        memcpy(v, g_eco.fp_account_keys[i], S40_ECO_FP_ACCOUNT_KEY_LEN);
        v[16] = salt0;
        v[17] = salt1;
        s40_sha256_compute(v, sizeof(v), x);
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
    s40_hal_pairing_adv_cfg_t hal_cfg;
    memset(&hal_cfg, 0, sizeof(hal_cfg));
    hal_cfg.fp_enabled = (g_eco.pair_cfg.flags & S40_ECO_PAIR_FLAG_FP_EN) != 0u;
    hal_cfg.fp_discoverable_only = (g_eco.pair_cfg.flags & S40_ECO_PAIR_FLAG_FP_DISC_ONLY) != 0u;
    memcpy(hal_cfg.fp_model_id, g_eco.pair_cfg.fp_model_id, 3u);
    hal_cfg.fp_tx_dbm = g_eco.pair_cfg.fp_tx_dbm;
    if (hal_cfg.fp_enabled && g_eco.fp_account_key_count > 0u) {
        hal_cfg.fp_account_filter_len = eco_build_gfps_account_data(hal_cfg.fp_account_filter);
    }
    hal_cfg.sp_enabled = (g_eco.pair_cfg.flags & S40_ECO_PAIR_FLAG_SP_EN) != 0u;
    hal_cfg.sp_interval_ms = g_eco.pair_cfg.sp_interval_ms;
    hal_cfg.sp_icon = g_eco.pair_cfg.sp_icon;
    memcpy(hal_cfg.sp_name, g_eco.pair_cfg.sp_name, S40_SP_NAME_MAX_LEN);
    (void)s40_hal_bt_set_pairing_adv(&hal_cfg);
}

static void eco_build_apple_beacon(s40_hal_findmy_adv_cfg_t *out)
{
    uint8_t eff_key[S40_ECO_FM_APPLE_KEY_LEN];
    if (g_eco.rot_min == 0u) {
        memcpy(eff_key, g_eco.apple_key, sizeof(eff_key));
    } else {
        uint8_t in[S40_ECO_FM_APPLE_KEY_LEN + 8u];
        uint8_t digest[32];
        memcpy(in, g_eco.apple_key, S40_ECO_FM_APPLE_KEY_LEN);
        in[28] = 'A'; in[29] = 'P'; in[30] = 'F'; in[31] = 'M';
        put_le32(&in[32], g_eco.beacon_epoch);
        s40_sha256_compute(in, sizeof(in), digest);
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

static void eco_build_google_beacon(s40_hal_findmy_adv_cfg_t *out)
{
    uint8_t in[S40_ECO_FM_GOOGLE_KEY_LEN + 12u];
    uint8_t digest[32];
    memcpy(in, g_eco.google_key, S40_ECO_FM_GOOGLE_KEY_LEN);
    memcpy(&in[32], "FMDN-EID", 8u);
    put_le32(&in[40], g_eco.beacon_epoch);
    s40_sha256_compute(in, sizeof(in), digest);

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
    s40_hal_findmy_adv_cfg_t hal_cfg;
    memset(&hal_cfg, 0, sizeof(hal_cfg));
    hal_cfg.tx_dbm = g_eco.fm_tx_dbm;

    const bool apple_active = ((g_eco.fm_mode_flags & S40_ECO_FM_FLAG_APPLE_EN) != 0u) &&
                              g_eco.apple_key_loaded;
    const bool google_active = ((g_eco.fm_mode_flags & S40_ECO_FM_FLAG_GOOGLE_EN) != 0u) &&
                               g_eco.google_key_loaded;
    if (apple_active) {
        eco_build_apple_beacon(&hal_cfg);
    }
    if (google_active) {
        eco_build_google_beacon(&hal_cfg);
    }
    (void)s40_hal_bt_set_findmy_adv(&hal_cfg);

    const bool wake_en = ((g_eco.fm_mode_flags & S40_ECO_FM_FLAG_PERIODIC_WAKE) != 0u) &&
                         (apple_active || google_active);
    (void)s40_hal_bt_schedule_findmy_wake(wake_en, g_eco.wake_interval_s, g_eco.burst_s);
}

static void eco_notify_mp_if_changed(bool force)
{
    uint8_t wire[S40_ECO_MP_MAX_WIRE_LEN];
    const uint16_t len = s40_ecosystem_mp_encode_state(wire, (uint16_t)sizeof(wire));
    if (len == 0u) {
        return;
    }
    if (!force && len == g_eco.mp_last_wire_len &&
        memcmp(wire, g_eco.mp_last_wire, len) == 0) {
        return;
    }
    memcpy(g_eco.mp_last_wire, wire, len);
    g_eco.mp_last_wire_len = len;
    (void)s40_hal_gatt_notify_telemetry(S40_ECO_EVT_MULTIPOINT_CHANGED, wire, len);
}

static void eco_stop_siren_internal(void)
{
    g_eco.siren_on = false;
    g_eco.siren_end_ms = 0u;
    if (g_eco.cue_saved) {
        (void)s40_cues_set_config(g_eco.saved_cue_en, g_eco.saved_cue_vol, g_eco.saved_cue_mask);
        g_eco.cue_saved = false;
    }
}

int s40_ecosystem_init(void)
{
    g_eco.inited = false;
    eco_ensure_defaults();
    (void)s40_hal_bt_multipoint_set_enabled(g_eco.mp_enabled);
    (void)s40_hal_bt_multipoint_set_policy(g_eco.mp_policy);

    if (s40_hal_bt_was_findmy_wake()) {
        const uint32_t now_ms = s40_hal_uptime_ms();
        g_eco.burst_active = true;
        g_eco.burst_tx_started = false;
        g_eco.reenter_soff_ready = false;
        g_eco.burst_start_ms = now_ms;
        g_eco.burst_end_ms = now_ms + ((uint32_t)g_eco.burst_s * 1000u);
    }
    return S40_OK;
}

void s40_ecosystem_tick(uint32_t now_ms)
{
    eco_ensure_defaults();

    /* 1. Find-My loud siren cadence (zero-overhead branch when off) */
    if (g_eco.siren_on) {
        if ((int32_t)(now_ms - g_eco.siren_end_ms) >= 0) {
            eco_stop_siren_internal();
        } else if ((int32_t)(now_ms - g_eco.siren_next_pulse_ms) >= 0) {
            const s40_cue_id_t cue = ((g_eco.siren_pulse_idx++ & 1u) == 0u)
                ? S40_CUE_MODE_AURACAST : S40_CUE_DFU_OR_OTA;
            (void)s40_cues_play(cue, false);
            g_eco.siren_next_pulse_ms = now_ms + S40_ECO_SIREN_CADENCE_MS;
        }
    }

    /* 2. EID / key rotation when Find-My beacon is active and rot_min > 0 */
    if (g_eco.rot_min >= 15u &&
        (g_eco.fm_mode_flags & (S40_ECO_FM_FLAG_APPLE_EN | S40_ECO_FM_FLAG_GOOGLE_EN)) != 0u) {
        const uint32_t rot_ms = (uint32_t)g_eco.rot_min * 60000u;
        if ((now_ms - g_eco.last_rot_ms) >= rot_ms) {
            g_eco.last_rot_ms = now_ms;
            g_eco.beacon_epoch++;
            eco_push_findmy_adv_and_wake();
            if ((g_eco.pair_cfg.flags & S40_ECO_PAIR_FLAG_FP_EN) != 0u && g_eco.fp_key_loaded) {
                eco_push_pairing_adv();
            }
        }
    }

    /* 3. Periodic soft_poweroff wake burst timer:
     * Wait for BLE stack init (s40_hal_ble_diag().adv_requested) before counting down
     * burst_s so the beacon actually transmits on air after KV restore + BT_STATUS_INIT_OK.
     * On platforms without controller diagnostics (Mode A sim), count down immediately. */
    if (g_eco.burst_active) {
        if (!g_eco.burst_tx_started) {
            s40_ble_diag_t diag;
            memset(&diag, 0, sizeof(diag));
            if (!s40_hal_ble_diag(&diag)) {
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
    if ((now_ms - g_eco.mp_last_poll_ms) >= S40_ECO_MP_POLL_MS) {
        g_eco.mp_last_poll_ms = now_ms;
        eco_notify_mp_if_changed(false);
    }
}

/* ==================== D1: Dual-Mode Multipoint (0x25) ==================== */

void s40_ecosystem_mp_get_state(s40_eco_multipoint_state_t *out)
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
    uint8_t cnt = s40_hal_bt_multipoint_get_hosts(out->hosts, S40_BT_MAX_HOSTS, &active);
    if (cnt > S40_BT_MAX_HOSTS) {
        cnt = S40_BT_MAX_HOSTS;
    }
    out->host_count = cnt;
    out->active_slot = (active < cnt) ? active : 0xFFu;
}

int s40_ecosystem_mp_set_cfg(bool enabled, s40_bt_multipoint_policy_t policy)
{
    eco_ensure_defaults();
    if ((uint8_t)policy > (uint8_t)S40_BT_MP_POLICY_MANUAL_LOCK) {
        return S40_ERR_ARG;
    }
    g_eco.mp_enabled = enabled;
    g_eco.mp_policy = policy;
    int rc = s40_hal_bt_multipoint_set_enabled(enabled);
    if (rc == S40_OK) {
        rc = s40_hal_bt_multipoint_set_policy(policy);
    }
    eco_notify_mp_if_changed(true);
    return rc;
}

int s40_ecosystem_mp_switch_active(uint8_t slot)
{
    eco_ensure_defaults();
    if (slot >= S40_BT_MAX_HOSTS) {
        return S40_ERR_ARG;
    }
    int rc = s40_hal_bt_multipoint_switch_active(slot);
    if (rc == S40_OK) {
        eco_notify_mp_if_changed(true);
    }
    return rc;
}

int s40_ecosystem_mp_disconnect_host(uint8_t slot)
{
    eco_ensure_defaults();
    if (slot >= S40_BT_MAX_HOSTS) {
        return S40_ERR_ARG;
    }
    int rc = s40_hal_bt_multipoint_disconnect_host(slot);
    if (rc == S40_OK) {
        eco_notify_mp_if_changed(true);
    }
    return rc;
}

uint16_t s40_ecosystem_mp_encode_state(uint8_t *out, uint16_t cap)
{
    if (out == NULL || cap < 4u) {
        return 0u;
    }
    s40_eco_multipoint_state_t st;
    s40_ecosystem_mp_get_state(&st);
    const uint16_t needed = (uint16_t)(4u + (uint16_t)st.host_count * S40_ECO_MP_HOST_WIRE_LEN);
    if (cap < needed) {
        return 0u;
    }
    out[0] = st.enabled ? 1u : 0u;
    out[1] = (uint8_t)st.policy;
    out[2] = st.active_slot;
    out[3] = st.host_count;
    for (uint8_t i = 0u; i < st.host_count; ++i) {
        uint8_t *p = &out[4u + (size_t)i * S40_ECO_MP_HOST_WIRE_LEN];
        memcpy(&p[0], st.hosts[i].mac, 6u);
        p[6] = st.hosts[i].flags;
        p[7] = (uint8_t)st.hosts[i].rssi;
        memcpy(&p[8], st.hosts[i].name, S40_BT_HOST_NAME_LEN);
        p[8u + S40_BT_HOST_NAME_LEN - 1u] = '\0';
    }
    return needed;
}

/* ==================== D2: Fast Pair & Swift Pair (0x26) ==================== */

void s40_ecosystem_pairing_get_cfg(s40_eco_pairing_cfg_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    *out = g_eco.pair_cfg;
    out->flags = (uint8_t)((out->flags & S40_ECO_PAIR_WRITABLE_MASK) |
                           (g_eco.fp_key_loaded ? S40_ECO_PAIR_FLAG_FP_KEY_LOADED : 0u));
}

int s40_ecosystem_pairing_set_cfg(const s40_eco_pairing_cfg_t *cfg)
{
    eco_ensure_defaults();
    if (cfg == NULL) {
        return S40_ERR_ARG;
    }
    if (cfg->fp_tx_dbm < -100 || cfg->fp_tx_dbm > 20 ||
        cfg->sp_interval_ms < 100u || cfg->sp_interval_ms > 2000u ||
        cfg->sp_icon > 1u) {
        return S40_ERR_ARG;
    }
    g_eco.pair_cfg.flags = (uint8_t)(cfg->flags & S40_ECO_PAIR_WRITABLE_MASK);
    memcpy(g_eco.pair_cfg.fp_model_id, cfg->fp_model_id, 3u);
    g_eco.pair_cfg.fp_tx_dbm = cfg->fp_tx_dbm;
    g_eco.pair_cfg.sp_interval_ms = cfg->sp_interval_ms;
    g_eco.pair_cfg.sp_icon = cfg->sp_icon;
    memset(g_eco.pair_cfg.sp_name, 0, sizeof(g_eco.pair_cfg.sp_name));
    size_t n = 0u;
    while (n + 1u < S40_SP_NAME_MAX_LEN && cfg->sp_name[n] != '\0') {
        g_eco.pair_cfg.sp_name[n] = cfg->sp_name[n];
        ++n;
    }
    if (n == 0u) {
        memcpy(g_eco.pair_cfg.sp_name, S40_ECO_DEFAULT_SP_NAME, sizeof(S40_ECO_DEFAULT_SP_NAME));
    }
    eco_push_pairing_adv();
    return S40_OK;
}

int s40_ecosystem_pairing_set_fp_key(const uint8_t priv_key32[S40_ECO_FP_KEY_LEN])
{
    eco_ensure_defaults();
    if (priv_key32 == NULL) {
        return S40_ERR_ARG;
    }
    if (mem_is_nonzero(priv_key32, S40_ECO_FP_KEY_LEN)) {
        memcpy(g_eco.fp_priv_key, priv_key32, S40_ECO_FP_KEY_LEN);
        g_eco.fp_key_loaded = true;
    } else {
        memset(g_eco.fp_priv_key, 0, sizeof(g_eco.fp_priv_key));
        g_eco.fp_key_loaded = false;
    }
    if ((g_eco.pair_cfg.flags & S40_ECO_PAIR_FLAG_FP_EN) != 0u) {
        eco_push_pairing_adv();
    }
    return S40_OK;
}

bool s40_ecosystem_get_fp_priv_key(uint8_t out_key32[S40_ECO_FP_KEY_LEN])
{
    eco_ensure_defaults();
    if (!g_eco.fp_key_loaded || out_key32 == NULL) {
        return false;
    }
    memcpy(out_key32, g_eco.fp_priv_key, S40_ECO_FP_KEY_LEN);
    return true;
}

int s40_ecosystem_add_fp_account_key(const uint8_t key16[S40_ECO_FP_ACCOUNT_KEY_LEN])
{
    eco_ensure_defaults();
    if (key16 == NULL || key16[0] != 0x04u) {
        return S40_ERR_ARG;
    }
    for (uint8_t i = 0u; i < g_eco.fp_account_key_count; ++i) {
        if (memcmp(g_eco.fp_account_keys[i], key16, S40_ECO_FP_ACCOUNT_KEY_LEN) == 0) {
            return S40_OK;
        }
    }
    uint8_t slot = g_eco.fp_account_key_next % S40_ECO_FP_MAX_ACCOUNT_KEYS;
    memcpy(g_eco.fp_account_keys[slot], key16, S40_ECO_FP_ACCOUNT_KEY_LEN);
    g_eco.fp_account_key_next = (uint8_t)((slot + 1u) % S40_ECO_FP_MAX_ACCOUNT_KEYS);
    if (g_eco.fp_account_key_count < S40_ECO_FP_MAX_ACCOUNT_KEYS) {
        g_eco.fp_account_key_count++;
    }
    if ((g_eco.pair_cfg.flags & S40_ECO_PAIR_FLAG_FP_EN) != 0u) {
        eco_push_pairing_adv();
    }
    return S40_OK;
}

uint8_t s40_ecosystem_get_fp_account_keys(uint8_t out_keys[][S40_ECO_FP_ACCOUNT_KEY_LEN],
                                          uint8_t max_keys)
{
    eco_ensure_defaults();
    const uint8_t n = (g_eco.fp_account_key_count < max_keys)
        ? g_eco.fp_account_key_count : max_keys;
    if (out_keys != NULL && n > 0u) {
        memcpy(out_keys, g_eco.fp_account_keys, (size_t)n * S40_ECO_FP_ACCOUNT_KEY_LEN);
    }
    return g_eco.fp_account_key_count;
}

uint16_t s40_ecosystem_pairing_encode_cfg(uint8_t *out, uint16_t cap)
{
    if (out == NULL || cap < S40_ECO_PAIR_WIRE_LEN) {
        return 0u;
    }
    s40_eco_pairing_cfg_t cfg;
    s40_ecosystem_pairing_get_cfg(&cfg);
    out[0] = cfg.flags;
    memcpy(&out[1], cfg.fp_model_id, 3u);
    out[4] = (uint8_t)cfg.fp_tx_dbm;
    put_le16(&out[5], cfg.sp_interval_ms);
    out[7] = cfg.sp_icon;
    memcpy(&out[8], cfg.sp_name, S40_SP_NAME_MAX_LEN);
    return S40_ECO_PAIR_WIRE_LEN;
}

/* ==================== D3: Find-My Siren & Beacons (0x27) ==================== */

void s40_ecosystem_findmy_get_state(s40_eco_findmy_state_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    memset(out, 0, sizeof(*out));
    uint8_t flags = (uint8_t)(g_eco.fm_mode_flags & S40_ECO_FM_MODE_MASK);
    if (g_eco.siren_on) {
        flags |= S40_ECO_FM_FLAG_SIREN_ON;
    }
    if (g_eco.apple_key_loaded) {
        flags |= S40_ECO_FM_FLAG_APPLE_KEY_SET;
    }
    if (g_eco.google_key_loaded) {
        flags |= S40_ECO_FM_FLAG_GOOGLE_KEY_SET;
    }
    out->flags = flags;
    out->siren_vol_pct = g_eco.siren_vol_pct;
    if (g_eco.siren_on) {
        const uint32_t now_ms = s40_hal_uptime_ms();
        const int32_t rem_ms = (int32_t)(g_eco.siren_end_ms - now_ms);
        out->siren_rem_s = (rem_ms > 0) ? (uint16_t)(((uint32_t)rem_ms + 999u) / 1000u) : 0u;
    }
    out->wake_interval_s = g_eco.wake_interval_s;
    out->burst_s = g_eco.burst_s;
    out->tx_dbm = g_eco.fm_tx_dbm;
    out->rot_min = g_eco.rot_min;
}

int s40_ecosystem_findmy_set_siren(bool on, uint8_t vol_pct, uint8_t timeout_s)
{
    eco_ensure_defaults();
    if (!on) {
        eco_stop_siren_internal();
        return S40_OK;
    }
    if (vol_pct < 10u || vol_pct > 100u) {
        return S40_ERR_ARG;
    }
    const uint16_t eff_timeout_s = (timeout_s == 0u) ? S40_ECO_SIREN_DEFAULT_TIMEOUT_S : (uint16_t)timeout_s;
    if (!g_eco.cue_saved) {
        s40_cues_get_config(&g_eco.saved_cue_en, &g_eco.saved_cue_vol, &g_eco.saved_cue_mask);
        g_eco.cue_saved = true;
    }
    g_eco.siren_vol_pct = vol_pct;
    (void)s40_cues_set_config(true, vol_pct, S40_CUE_ALL_ENABLED_MASK);

    const uint32_t now_ms = s40_hal_uptime_ms();
    g_eco.siren_on = true;
    g_eco.siren_end_ms = now_ms + ((uint32_t)eff_timeout_s * 1000u);
    g_eco.siren_next_pulse_ms = now_ms + S40_ECO_SIREN_CADENCE_MS;
    g_eco.siren_pulse_idx = 1u;
    (void)s40_cues_play(S40_CUE_MODE_AURACAST, false);
    return S40_OK;
}

int s40_ecosystem_findmy_set_beacon_cfg(uint8_t mode_flags,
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
        return S40_ERR_ARG;
    }
    g_eco.fm_mode_flags = (uint8_t)(mode_flags & S40_ECO_FM_MODE_MASK);
    g_eco.wake_interval_s = wake_interval_s;
    g_eco.burst_s = burst_s;
    g_eco.fm_tx_dbm = tx_dbm;
    g_eco.rot_min = rot_min;
    const uint32_t now_ms = s40_hal_uptime_ms();
    g_eco.last_rot_ms = now_ms;
    if (g_eco.burst_active) {
        /* Honor restored burst_s after KV import (s40_proto_restore_saved_configs). */
        g_eco.burst_end_ms = now_ms + ((uint32_t)g_eco.burst_s * 1000u);
    }
    eco_push_findmy_adv_and_wake();
    return S40_OK;
}

int s40_ecosystem_findmy_set_key(uint8_t network, const uint8_t *key, uint8_t len)
{
    eco_ensure_defaults();
    if (len > 0u && key == NULL) {
        return S40_ERR_ARG;
    }
    if (network == S40_ECO_FM_NET_APPLE) {
        if (len != 0u && len != S40_ECO_FM_APPLE_KEY_LEN) {
            return S40_ERR_ARG;
        }
        if (len == S40_ECO_FM_APPLE_KEY_LEN && mem_is_nonzero(key, len)) {
            memcpy(g_eco.apple_key, key, S40_ECO_FM_APPLE_KEY_LEN);
            g_eco.apple_key_loaded = true;
        } else {
            memset(g_eco.apple_key, 0, sizeof(g_eco.apple_key));
            g_eco.apple_key_loaded = false;
        }
    } else if (network == S40_ECO_FM_NET_GOOGLE) {
        if (len != 0u && len != S40_ECO_FM_GOOGLE_KEY_LEN) {
            return S40_ERR_ARG;
        }
        if (len == S40_ECO_FM_GOOGLE_KEY_LEN && mem_is_nonzero(key, len)) {
            memcpy(g_eco.google_key, key, S40_ECO_FM_GOOGLE_KEY_LEN);
            g_eco.google_key_loaded = true;
        } else {
            memset(g_eco.google_key, 0, sizeof(g_eco.google_key));
            g_eco.google_key_loaded = false;
        }
    } else {
        return S40_ERR_ARG;
    }
    eco_push_findmy_adv_and_wake();
    return S40_OK;
}

uint16_t s40_ecosystem_findmy_encode_state(uint8_t *out, uint16_t cap)
{
    if (out == NULL || cap < S40_ECO_FM_WIRE_LEN) {
        return 0u;
    }
    s40_eco_findmy_state_t st;
    s40_ecosystem_findmy_get_state(&st);
    memset(out, 0, S40_ECO_FM_WIRE_LEN);
    out[0] = st.flags;
    out[1] = st.siren_vol_pct;
    put_le16(&out[2], st.siren_rem_s);
    put_le16(&out[4], st.wake_interval_s);
    out[6] = st.burst_s;
    out[7] = (uint8_t)st.tx_dbm;
    out[8] = st.rot_min;
    return S40_ECO_FM_WIRE_LEN;
}

bool s40_ecosystem_findmy_is_burst_active(void)
{
    eco_ensure_defaults();
    return g_eco.burst_active;
}

bool s40_ecosystem_findmy_should_reenter_soff(void)
{
    eco_ensure_defaults();
    return g_eco.reenter_soff_ready;
}

/* ==================== Async Persistence Helpers ==================== */

void s40_ecosystem_export_persist(s40_eco_persist_blob_t *out)
{
    if (out == NULL) {
        return;
    }
    eco_ensure_defaults();
    memset(out, 0, sizeof(*out));
    out->version = S40_ECO_PERSIST_VERSION;
    out->mp_enabled = g_eco.mp_enabled ? 1u : 0u;
    out->mp_policy = (uint8_t)g_eco.mp_policy;
    out->pair_flags = (uint8_t)(g_eco.pair_cfg.flags & S40_ECO_PAIR_WRITABLE_MASK);
    memcpy(out->fp_model_id, g_eco.pair_cfg.fp_model_id, 3u);
    out->fp_tx_dbm = g_eco.pair_cfg.fp_tx_dbm;
    out->sp_interval_ms = g_eco.pair_cfg.sp_interval_ms;
    out->sp_icon = g_eco.pair_cfg.sp_icon;
    memcpy(out->sp_name, g_eco.pair_cfg.sp_name, S40_SP_NAME_MAX_LEN);
    memcpy(out->fp_priv_key, g_eco.fp_priv_key, S40_ECO_FP_KEY_LEN);
    out->fm_mode_flags = (uint8_t)(g_eco.fm_mode_flags & S40_ECO_FM_MODE_MASK);
    out->fm_siren_vol_pct = g_eco.siren_vol_pct;
    out->fm_wake_interval_s = g_eco.wake_interval_s;
    out->fm_burst_s = g_eco.burst_s;
    out->fm_tx_dbm = g_eco.fm_tx_dbm;
    out->fm_rot_min = g_eco.rot_min;
    out->fm_key_flags = (uint8_t)((g_eco.apple_key_loaded ? 1u : 0u) |
                                  (g_eco.google_key_loaded ? 2u : 0u) |
                                  (g_eco.fp_key_loaded ? 4u : 0u));
    memcpy(out->fm_apple_key, g_eco.apple_key, S40_ECO_FM_APPLE_KEY_LEN);
    memcpy(out->fm_google_key, g_eco.google_key, S40_ECO_FM_GOOGLE_KEY_LEN);
}

int s40_ecosystem_import_persist(const s40_eco_persist_blob_t *in)
{
    eco_ensure_defaults();
    if (in == NULL || in->version != S40_ECO_PERSIST_VERSION) {
        return S40_ERR_ARG;
    }
    if (in->mp_policy <= (uint8_t)S40_BT_MP_POLICY_MANUAL_LOCK) {
        g_eco.mp_enabled = (in->mp_enabled != 0u);
        g_eco.mp_policy = (s40_bt_multipoint_policy_t)in->mp_policy;
        (void)s40_hal_bt_multipoint_set_enabled(g_eco.mp_enabled);
        (void)s40_hal_bt_multipoint_set_policy(g_eco.mp_policy);
    }

    s40_eco_pairing_cfg_t pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.flags = in->pair_flags;
    memcpy(pcfg.fp_model_id, in->fp_model_id, 3u);
    pcfg.fp_tx_dbm = in->fp_tx_dbm;
    pcfg.sp_interval_ms = in->sp_interval_ms;
    pcfg.sp_icon = in->sp_icon;
    memcpy(pcfg.sp_name, in->sp_name, S40_SP_NAME_MAX_LEN);
    if ((in->fm_key_flags & 4u) != 0u && mem_is_nonzero(in->fp_priv_key, S40_ECO_FP_KEY_LEN)) {
        memcpy(g_eco.fp_priv_key, in->fp_priv_key, S40_ECO_FP_KEY_LEN);
        g_eco.fp_key_loaded = true;
    } else {
        memset(g_eco.fp_priv_key, 0, sizeof(g_eco.fp_priv_key));
        g_eco.fp_key_loaded = false;
    }
    (void)s40_ecosystem_pairing_set_cfg(&pcfg);

    if ((in->fm_key_flags & 1u) != 0u && mem_is_nonzero(in->fm_apple_key, S40_ECO_FM_APPLE_KEY_LEN)) {
        memcpy(g_eco.apple_key, in->fm_apple_key, S40_ECO_FM_APPLE_KEY_LEN);
        g_eco.apple_key_loaded = true;
    } else {
        memset(g_eco.apple_key, 0, sizeof(g_eco.apple_key));
        g_eco.apple_key_loaded = false;
    }
    if ((in->fm_key_flags & 2u) != 0u && mem_is_nonzero(in->fm_google_key, S40_ECO_FM_GOOGLE_KEY_LEN)) {
        memcpy(g_eco.google_key, in->fm_google_key, S40_ECO_FM_GOOGLE_KEY_LEN);
        g_eco.google_key_loaded = true;
    } else {
        memset(g_eco.google_key, 0, sizeof(g_eco.google_key));
        g_eco.google_key_loaded = false;
    }
    if (in->fm_siren_vol_pct >= 10u && in->fm_siren_vol_pct <= 100u) {
        g_eco.siren_vol_pct = in->fm_siren_vol_pct;
    }
    (void)s40_ecosystem_findmy_set_beacon_cfg(in->fm_mode_flags, in->fm_wake_interval_s,
                                              in->fm_burst_s, in->fm_tx_dbm, in->fm_rot_min);
    return S40_OK;
}
