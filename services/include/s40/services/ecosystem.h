/*
 * Haylou S40 Open Firmware — Bluetooth Ecosystem Service (Wave 3: D1, D2, D3)
 *
 * D1: Dual-Mode Multipoint (1T2) host registry, source switch & call priority
 * D2: Developer Google Fast Pair (0xFE2C) & Microsoft Swift Pair (0xFF 0x06 0x00)
 * D3: Offline Find-My (Apple MaclessHaystack & Google FMDN) + Siren + P11 Wakeup
 *
 * All setters update RAM & radio state immediately without synchronous flash I/O.
 * Persistence uses export/import snapshot helpers flushed asynchronously by app_core.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_ECOSYSTEM_H
#define S40_SERVICES_ECOSYSTEM_H

#include "s40/hal/bt_radio.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Wire event ID & feature bits (matches Wave 3 contract 0x25 / 0x26 / 0x27) */
#define S40_ECO_EVT_MULTIPOINT_CHANGED  0x09u

/* D2 Pairing protocol flags */
#define S40_ECO_PAIR_FLAG_FP_EN         (1u << 0)
#define S40_ECO_PAIR_FLAG_SP_EN         (1u << 1)
#define S40_ECO_PAIR_FLAG_FP_KEY_LOADED (1u << 2) /* Read-only status bit */
#define S40_ECO_PAIR_FLAG_FP_DISC_ONLY  (1u << 3)
#define S40_ECO_PAIR_WRITABLE_MASK      (S40_ECO_PAIR_FLAG_FP_EN | \
                                         S40_ECO_PAIR_FLAG_SP_EN | \
                                         S40_ECO_PAIR_FLAG_FP_DISC_ONLY)

#define S40_ECO_FP_KEY_LEN              32u
#define S40_ECO_FP_ACCOUNT_KEY_LEN      16u
#define S40_ECO_FP_MAX_ACCOUNT_KEYS     5u
#define S40_ECO_PAIR_WIRE_LEN           40u

/* D3 Find-My flags & key sizes */
#define S40_ECO_FM_FLAG_SIREN_ON        (1u << 0)
#define S40_ECO_FM_FLAG_APPLE_EN        (1u << 1)
#define S40_ECO_FM_FLAG_GOOGLE_EN       (1u << 2)
#define S40_ECO_FM_FLAG_PERIODIC_WAKE   (1u << 3)
#define S40_ECO_FM_FLAG_APPLE_KEY_SET   (1u << 4) /* Read-only status bit */
#define S40_ECO_FM_FLAG_GOOGLE_KEY_SET  (1u << 5) /* Read-only status bit */
#define S40_ECO_FM_MODE_MASK            (S40_ECO_FM_FLAG_APPLE_EN | \
                                         S40_ECO_FM_FLAG_GOOGLE_EN | \
                                         S40_ECO_FM_FLAG_PERIODIC_WAKE)

#define S40_ECO_FM_NET_APPLE            0u
#define S40_ECO_FM_NET_GOOGLE           1u
#define S40_ECO_FM_APPLE_KEY_LEN        28u
#define S40_ECO_FM_GOOGLE_KEY_LEN       32u
#define S40_ECO_FM_WIRE_LEN             16u

#define S40_ECO_MP_HOST_WIRE_LEN        36u
#define S40_ECO_MP_MAX_WIRE_LEN         (4u + S40_BT_MAX_HOSTS * S40_ECO_MP_HOST_WIRE_LEN)

#define S40_ECO_PERSIST_VERSION         1u

typedef struct {
    bool                       enabled;
    s40_bt_multipoint_policy_t policy;
    uint8_t                    active_slot; /* 0, 1, or 0xFF if none */
    uint8_t                    host_count;  /* 0..2 */
    s40_bt_host_info_t         hosts[S40_BT_MAX_HOSTS];
} s40_eco_multipoint_state_t;

typedef struct {
    uint8_t  flags;
    uint8_t  fp_model_id[3];
    int8_t   fp_tx_dbm;      /* -100..20 */
    uint16_t sp_interval_ms; /* 100..2000 */
    uint8_t  sp_icon;        /* 0=Headphones, 1=Earbuds */
    char     sp_name[S40_SP_NAME_MAX_LEN];
} s40_eco_pairing_cfg_t;

typedef struct {
    uint8_t  flags;
    uint8_t  siren_vol_pct;   /* 10..100 */
    uint16_t siren_rem_s;
    uint16_t wake_interval_s; /* 30..3600 */
    uint8_t  burst_s;         /* 1..15 */
    int8_t   tx_dbm;          /* -40..8 */
    uint8_t  rot_min;         /* 0 (static) or 15..240 */
} s40_eco_findmy_state_t;

/* Compact versioned persistence snapshot (for async app_core KV flush) */
typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  mp_enabled;
    uint8_t  mp_policy;
    uint8_t  pair_flags;
    uint8_t  fp_model_id[3];
    int8_t   fp_tx_dbm;
    uint16_t sp_interval_ms;
    uint8_t  sp_icon;
    char     sp_name[S40_SP_NAME_MAX_LEN];
    uint8_t  fp_priv_key[S40_ECO_FP_KEY_LEN];
    uint8_t  fm_mode_flags;
    uint8_t  fm_siren_vol_pct;
    uint16_t fm_wake_interval_s;
    uint8_t  fm_burst_s;
    int8_t   fm_tx_dbm;
    uint8_t  fm_rot_min;
    uint8_t  fm_key_flags; /* bit0=apple_loaded, bit1=google_loaded, bit2=fp_loaded */
    uint8_t  fm_apple_key[S40_ECO_FM_APPLE_KEY_LEN];
    uint8_t  fm_google_key[S40_ECO_FM_GOOGLE_KEY_LEN];
} s40_eco_persist_blob_t;

/* Lifecycle */
int  s40_ecosystem_init(void);
void s40_ecosystem_tick(uint32_t now_ms);

/* D1: Dual-Mode Multipoint (0x25 + async evt 0x09) */
void     s40_ecosystem_mp_get_state(s40_eco_multipoint_state_t *out);
int      s40_ecosystem_mp_set_cfg(bool enabled, s40_bt_multipoint_policy_t policy);
int      s40_ecosystem_mp_switch_active(uint8_t slot);
int      s40_ecosystem_mp_disconnect_host(uint8_t slot);
uint16_t s40_ecosystem_mp_encode_state(uint8_t *out, uint16_t cap);

/* D2: Google Fast Pair & Microsoft Swift Pair (0x26 + GFPS v2 GATT helpers) */
void     s40_ecosystem_pairing_get_cfg(s40_eco_pairing_cfg_t *out);
int      s40_ecosystem_pairing_set_cfg(const s40_eco_pairing_cfg_t *cfg);
int      s40_ecosystem_pairing_set_fp_key(const uint8_t priv_key32[S40_ECO_FP_KEY_LEN]);
bool     s40_ecosystem_get_fp_priv_key(uint8_t out_key32[S40_ECO_FP_KEY_LEN]);
int      s40_ecosystem_add_fp_account_key(const uint8_t key16[S40_ECO_FP_ACCOUNT_KEY_LEN]);
uint8_t  s40_ecosystem_get_fp_account_keys(uint8_t out_keys[][S40_ECO_FP_ACCOUNT_KEY_LEN],
                                           uint8_t max_keys);
uint16_t s40_ecosystem_pairing_encode_cfg(uint8_t *out, uint16_t cap);

/* D3: Find-My Siren, Apple/Google Offline Beacons & Periodic Wakeup (0x27) */
void     s40_ecosystem_findmy_get_state(s40_eco_findmy_state_t *out);
int      s40_ecosystem_findmy_set_siren(bool on, uint8_t vol_pct, uint8_t timeout_s);
int      s40_ecosystem_findmy_set_beacon_cfg(uint8_t mode_flags,
                                             uint16_t wake_interval_s,
                                             uint8_t burst_s,
                                             int8_t tx_dbm,
                                             uint8_t rot_min);
int      s40_ecosystem_findmy_set_key(uint8_t network, const uint8_t *key, uint8_t len);
uint16_t s40_ecosystem_findmy_encode_state(uint8_t *out, uint16_t cap);

/* Periodic soft_poweroff wakeup helpers */
bool     s40_ecosystem_findmy_is_burst_active(void);
bool     s40_ecosystem_findmy_should_reenter_soff(void);

/* Async persistence export/import (no flash I/O inside ecosystem.c) */
void     s40_ecosystem_export_persist(s40_eco_persist_blob_t *out);
int      s40_ecosystem_import_persist(const s40_eco_persist_blob_t *in);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_ECOSYSTEM_H */
