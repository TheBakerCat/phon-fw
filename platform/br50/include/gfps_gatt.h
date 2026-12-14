/*
 * Phon S40 (br50) — Google Fast Pair Service v2 (0xFE2C) GATT Server &
 * Primary/Secondary BLE Advertising Coordination
 *
 * Implements GFPS v2 Characteristics under Primary Service 0xFE2C:
 *   - FE2C1233-8366-4814-8EB0-01DE32100BEA : Model ID (READ, 3B BE)
 *   - FE2C1234-8366-4814-8EB0-01DE32100BEA : Key-Based Pairing (WRITE | NOTIFY)
 *   - FE2C1235-8366-4814-8EB0-01DE32100BEA : Passkey (WRITE | NOTIFY)
 *   - FE2C1236-8366-4814-8EB0-01DE32100BEA : Account Key (WRITE)
 *
 * Uses already-linked crypto_toolbox_Osize.a (uECC_secp256r1 / uECC_shared_secret
 * + Rijndael AES-128) and s40_sha256_compute (ota_crypto.c).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef S40_BR50_GFPS_GATT_H
#define S40_BR50_GFPS_GATT_H

#include <stdbool.h>
#include <stdint.h>

/* ATT handles in k_s40_att_profile_db (0x0020..0x002C) */
#define S40_ATT_HDL_GFPS_SVC         0x0020u
#define S40_ATT_HDL_GFPS_MODEL_DECL  0x0021u
#define S40_ATT_HDL_GFPS_MODEL_VAL   0x0022u
#define S40_ATT_HDL_GFPS_KBP_DECL    0x0023u
#define S40_ATT_HDL_GFPS_KBP_VAL     0x0024u
#define S40_ATT_HDL_GFPS_KBP_CCC     0x0025u
#define S40_ATT_HDL_GFPS_PK_DECL     0x0026u
#define S40_ATT_HDL_GFPS_PK_VAL      0x0027u
#define S40_ATT_HDL_GFPS_PK_CCC      0x0028u
#define S40_ATT_HDL_GFPS_AK_DECL     0x0029u
#define S40_ATT_HDL_GFPS_AK_VAL      0x002Au
#define S40_ATT_HDL_GFPS_FW_DECL     0x002Bu
#define S40_ATT_HDL_GFPS_FW_VAL      0x002Cu

bool     s40_br50_gfps_handles_att(uint16_t att_handle);
uint16_t s40_br50_gfps_att_read(void *hdl, uint16_t att_handle, uint16_t offset,
                                uint8_t *buffer, uint16_t buffer_size);
int      s40_br50_gfps_att_write(void *hdl, uint16_t att_handle,
                                 const uint8_t *buf, uint16_t len);
void     s40_br50_gfps_on_disconnect(void *hdl);
bool     s40_br50_gfps_is_session_active(void);

/* BLE Core Spec Vol 3 Part H §2.2.2 AES-128 ah() Resolvable Private Address (0b01 MSB) */
void     s40_br50_gfps_compute_rpa_from_irk(const uint8_t irk_be[16],
                                            const uint8_t prand_be[3],
                                            uint8_t out_rpa_le[6]);
void     s40_br50_gfps_generate_rpa(uint8_t out_rpa_le[6]);

/* Secondary connectable GFP GATT handle accessor (owned by hal_ble_gatt.c) */
void    *s40_br50_ble_get_or_alloc_fp_gatt_hdl(const uint8_t mac_le[6]);
void    *s40_br50_ble_peek_fp_gatt_hdl(void);

/* Poll-time reconciliation between primary g_ble_hdl and secondary g_fp_gatt_hdl */
void     s40_br50_ble_set_base_mac(const uint8_t mac_le[6]);
void     s40_br50_ble_reconcile_adv_poll(void *primary_hdl, bool primary_connected, uint32_t now_ms);
void     s40_br50_ble_stop_fp_legacy_adv(void);
void     s40_br50_ble_mark_adv_dirty(void);

#endif /* S40_BR50_GFPS_GATT_H */
