/*
 * Phon S40 (br50) — Google Fast Pair Service v2 (0xFE2C) GATT Server
 *
 * Implements GFPS v2 Key-Based Pairing (ECDH P-256 + SHA-256 + AES-128),
 * Passkey verification, and Account Key provisioning over crypto_toolbox_Osize.a.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "gfps_gatt.h"

#include <string.h>

#include "app_ble_spp_api.h"
#include "btstack/avctp_user.h"
#include "btstack/le/att.h"
#include "phon/services/ecosystem.h"
#include "phon/services/ota_dualbank.h"
#include "phon/util/crypto.h"

extern const u8 *bt_get_mac_addr(void);
extern u8 bt_get_total_connect_dev(void);
extern void bt_set_user_ctrl_conn_num(u8 num) __attribute__((weak));
extern void set_lmp_support_dual_con(u8 en) __attribute__((weak));
extern void get_random_number(u8 *ptr, u8 len);
extern void phon_log(const char *fmt, ...);

static struct {
    void    *session_hdl;
    uint16_t ccc_kbp;
    uint16_t ccc_pk;
    bool     session_valid;
    bool     irk_ready;
    uint8_t  aes_key[16];
    uint8_t  irk[16];
} g_gfps;

static __attribute__((noinline)) void gfps_aes128_encrypt(const uint8_t key[16],
                                                          const uint8_t plain[16],
                                                          uint8_t cipher[16])
{
    phon_aes128_ctx_t ctx;
    phon_aes128_init(&ctx, key);
    phon_aes128_encrypt_block(&ctx, plain, cipher);
    memset(&ctx, 0, sizeof(ctx));
}

static __attribute__((noinline)) void gfps_aes128_decrypt(const uint8_t key[16],
                                                          const uint8_t cipher[16],
                                                          uint8_t plain[16])
{
    phon_aes128_ctx_t ctx;
    phon_aes128_init(&ctx, key);
    phon_aes128_decrypt_block(&ctx, cipher, plain);
    memset(&ctx, 0, sizeof(ctx));
}

static void gfps_reverse_mac(const uint8_t in_le[6], uint8_t out_be[6])
{
    for (size_t i = 0u; i < 6u; ++i) {
        out_be[i] = in_le[5u - i];
    }
}

static bool gfps_matches_le_addr(const uint8_t req_be[6], const u8 *cand_le)
{
    if (cand_le == NULL) {
        return false;
    }
    uint8_t cand_be[6];
    gfps_reverse_mac(cand_le, cand_be);
    return memcmp(req_be, cand_be, 6u) == 0;
}

static bool gfps_matches_local_addr(const uint8_t req_be[6], void *hdl)
{
    if (gfps_matches_le_addr(req_be, bt_get_mac_addr())) {
        return true;
    }
    if (hdl != NULL) {
        /* app_ble_set_mac_addr stores RPA at hdl+0x7c (app_ble_adv_addr_get);
         * app_ble_local_mac_addr_get reads hci_con+0x1c (only set on Enhanced Conn). */
        if (gfps_matches_le_addr(req_be, app_ble_adv_addr_get(hdl)) ||
            gfps_matches_le_addr(req_be, app_ble_local_mac_addr_get(hdl))) {
            return true;
        }
    }
    void *fp_hdl = phon_br50_ble_peek_fp_gatt_hdl();
    if (fp_hdl != NULL && fp_hdl != hdl &&
        gfps_matches_le_addr(req_be, app_ble_adv_addr_get(fp_hdl))) {
        return true;
    }
    return false;
}

static __attribute__((noinline)) bool gfps_derive_ecdh_aes_key(const uint8_t seeker_pub64[64],
                                                               uint8_t out_aes16[16])
{
    uint8_t priv32[PHON_ECO_FP_KEY_LEN];
    if (!phon_ecosystem_get_fp_priv_key(priv32)) {
        return false;
    }
    uint8_t shared_x[32];
    const bool ok = phon_p256_ecdh(seeker_pub64, priv32, shared_x);
    memset(priv32, 0, sizeof(priv32));
    if (!ok) {
        memset(shared_x, 0, sizeof(shared_x));
        return false;
    }
    uint8_t digest[32];
    phon_sha256_compute(shared_x, sizeof(shared_x), digest);
    memcpy(out_aes16, digest, 16u);
    memset(shared_x, 0, sizeof(shared_x));
    memset(digest, 0, sizeof(digest));
    return true;
}

static void gfps_handle_kbp_write(void *hdl, const uint8_t *buf, uint16_t len)
{
    uint8_t cand_key[16];
    uint8_t plain[16];
    bool verified = false;

    if (len == 80u) {
        if (gfps_derive_ecdh_aes_key(&buf[16], cand_key)) {
            gfps_aes128_decrypt(cand_key, buf, plain);
            if ((plain[0] == 0x00u || plain[0] == 0x10u) &&
                gfps_matches_local_addr(&plain[2], hdl)) {
                verified = true;
            }
        }
    } else if (len == 16u) {
        uint8_t keys[PHON_ECO_FP_MAX_ACCOUNT_KEYS][PHON_ECO_FP_ACCOUNT_KEY_LEN];
        const uint8_t n = phon_ecosystem_get_fp_account_keys(keys, PHON_ECO_FP_MAX_ACCOUNT_KEYS);
        for (uint8_t i = 0u; i < n && i < PHON_ECO_FP_MAX_ACCOUNT_KEYS; ++i) {
            gfps_aes128_decrypt(keys[i], buf, plain);
            if ((plain[0] == 0x00u || plain[0] == 0x10u) &&
                gfps_matches_local_addr(&plain[2], hdl)) {
                memcpy(cand_key, keys[i], 16u);
                verified = true;
                break;
            }
        }
        memset(keys, 0, sizeof(keys));
    }

    if (!verified) {
        phon_log("[PHON:GFPS kbp_reject len=%u]\n", (unsigned)len);
        memset(cand_key, 0, sizeof(cand_key));
        memset(plain, 0, sizeof(plain));
        return;
    }

    memcpy(g_gfps.aes_key, cand_key, 16u);
    g_gfps.session_valid = true;
    g_gfps.session_hdl = hdl;

    /* Enable Classic BR/EDR discoverable + connectable so Seeker can bond immediately */
    if (plain[0] == 0x00u && bt_get_total_connect_dev() < 2u) {
        if (bt_set_user_ctrl_conn_num != NULL) { bt_set_user_ctrl_conn_num(2u); }
        if (set_lmp_support_dual_con != NULL)  { set_lmp_support_dual_con(2u); }
        (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_ENABLE, 0, NULL);
        (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
    }

    uint8_t rsp_plain[16];
    uint8_t rsp_enc[16];
    rsp_plain[0] = 0x01u; /* Key-Based Pairing Response */
    const u8 *edr_le = bt_get_mac_addr();
    if (edr_le != NULL) {
        gfps_reverse_mac(edr_le, &rsp_plain[1]);
    } else {
        memset(&rsp_plain[1], 0, 6u);
    }
    get_random_number(&rsp_plain[7], 9u);
    gfps_aes128_encrypt(g_gfps.aes_key, rsp_plain, rsp_enc);

    if (hdl != NULL) {
        (void)app_ble_att_send_data(hdl, PHON_ATT_HDL_GFPS_KBP_VAL,
                                    rsp_enc, sizeof(rsp_enc), ATT_OP_NOTIFY);
    }
    phon_log("[PHON:GFPS kbp_ok type=0x%02x]\n", (unsigned)plain[0]);
    memset(cand_key, 0, sizeof(cand_key));
    memset(plain, 0, sizeof(plain));
}

static void gfps_handle_passkey_write(void *hdl, const uint8_t *buf, uint16_t len)
{
    if (!g_gfps.session_valid || len != 16u) {
        return;
    }
    uint8_t plain[16];
    gfps_aes128_decrypt(g_gfps.aes_key, buf, plain);
    if (plain[0] != 0x02u) { /* Seeker's Passkey block */
        memset(plain, 0, sizeof(plain));
        return;
    }

    uint8_t rsp_plain[16];
    uint8_t rsp_enc[16];
    rsp_plain[0] = 0x03u; /* Provider's Passkey block */
    rsp_plain[1] = plain[1];
    rsp_plain[2] = plain[2];
    rsp_plain[3] = plain[3];
    get_random_number(&rsp_plain[4], 12u);
    gfps_aes128_encrypt(g_gfps.aes_key, rsp_plain, rsp_enc);

    if (hdl != NULL) {
        (void)app_ble_att_send_data(hdl, PHON_ATT_HDL_GFPS_PK_VAL,
                                    rsp_enc, sizeof(rsp_enc), ATT_OP_NOTIFY);
    }
    memset(plain, 0, sizeof(plain));
}

static void gfps_handle_account_key_write(const uint8_t *buf, uint16_t len)
{
    if (!g_gfps.session_valid || len != 16u) {
        return;
    }
    uint8_t plain[16];
    gfps_aes128_decrypt(g_gfps.aes_key, buf, plain);
    if (plain[0] == 0x04u) {
        (void)phon_ecosystem_add_fp_account_key(plain);
        phon_log("[PHON:GFPS account_key_saved]\n");
    }
    memset(plain, 0, sizeof(plain));
}

bool phon_br50_gfps_handles_att(uint16_t att_handle)
{
    return att_handle >= PHON_ATT_HDL_GFPS_SVC && att_handle <= PHON_ATT_HDL_GFPS_FW_VAL;
}

uint16_t phon_br50_gfps_att_read(void *hdl, uint16_t att_handle, uint16_t offset,
                                uint8_t *buffer, uint16_t buffer_size)
{
    (void)hdl;
    if (att_handle == PHON_ATT_HDL_GFPS_MODEL_VAL) {
        phon_eco_pairing_cfg_t cfg;
        phon_ecosystem_pairing_get_cfg(&cfg);
        if (offset >= 3u) { return 0u; }
        uint16_t rem = (uint16_t)(3u - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, &cfg.fp_model_id[offset], rem);
        }
        return rem;
    }
    if (att_handle == PHON_ATT_HDL_GFPS_FW_VAL) {
        static const uint8_t k_fw_rev[5] = {'1', '.', '0', '.', '0'};
        if (offset >= sizeof(k_fw_rev)) { return 0u; }
        uint16_t rem = (uint16_t)(sizeof(k_fw_rev) - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            memcpy(buffer, &k_fw_rev[offset], rem);
        }
        return rem;
    }
    if (att_handle == PHON_ATT_HDL_GFPS_KBP_CCC || att_handle == PHON_ATT_HDL_GFPS_PK_CCC) {
        const uint16_t ccc = (att_handle == PHON_ATT_HDL_GFPS_KBP_CCC) ? g_gfps.ccc_kbp : g_gfps.ccc_pk;
        if (offset >= 2u) { return 0u; }
        uint16_t rem = (uint16_t)(2u - offset);
        if (buffer != NULL) {
            if (rem > buffer_size) { rem = buffer_size; }
            const uint8_t bytes[2] = {(uint8_t)(ccc & 0xFFu), (uint8_t)(ccc >> 8u)};
            memcpy(buffer, &bytes[offset], rem);
        }
        return rem;
    }
    return 0u;
}

int phon_br50_gfps_att_write(void *hdl, uint16_t att_handle,
                            const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u) { return 0; }
    if (att_handle == PHON_ATT_HDL_GFPS_KBP_CCC && len >= 2u) {
        g_gfps.ccc_kbp = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
    } else if (att_handle == PHON_ATT_HDL_GFPS_PK_CCC && len >= 2u) {
        g_gfps.ccc_pk = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8u));
    } else if (att_handle == PHON_ATT_HDL_GFPS_KBP_VAL) {
        gfps_handle_kbp_write(hdl, buf, len);
    } else if (att_handle == PHON_ATT_HDL_GFPS_PK_VAL) {
        gfps_handle_passkey_write(hdl, buf, len);
    } else if (att_handle == PHON_ATT_HDL_GFPS_AK_VAL) {
        gfps_handle_account_key_write(buf, len);
    }
    return 0;
}

void phon_br50_gfps_on_disconnect(void *hdl)
{
    if (hdl == NULL || hdl == g_gfps.session_hdl) {
        g_gfps.ccc_kbp = 0u;
        g_gfps.ccc_pk = 0u;
        g_gfps.session_valid = false;
        g_gfps.session_hdl = NULL;
        memset(g_gfps.aes_key, 0, sizeof(g_gfps.aes_key));
    }
}

bool phon_br50_gfps_is_session_active(void)
{
    return g_gfps.session_valid;
}

void phon_br50_gfps_compute_rpa_from_irk(const uint8_t irk_be[16],
                                        const uint8_t prand_be[3],
                                        uint8_t out_rpa_le[6])
{
    if (irk_be == NULL || prand_be == NULL || out_rpa_le == NULL) {
        return;
    }
    uint8_t p0 = (uint8_t)((prand_be[0] & 0x3Fu) | 0x40u); /* Top 2 bits 0b01 = RPA */
    uint8_t p1 = prand_be[1];
    uint8_t p2 = prand_be[2];
    /* BLE Core Spec Vol 3 Part B §1.3.2.2: random 22 bits must not be all 0 or all 1 */
    if ((p0 & 0x3Fu) == 0x00u && p1 == 0x00u && p2 == 0x00u) {
        p2 = 0x01u;
    } else if ((p0 & 0x3Fu) == 0x3Fu && p1 == 0xFFu && p2 == 0xFFu) {
        p2 = 0xFEu;
    }

    uint8_t r_pad[16];
    uint8_t hash_block[16];
    memset(r_pad, 0, sizeof(r_pad));
    r_pad[13] = p0;
    r_pad[14] = p1;
    r_pad[15] = p2;
    gfps_aes128_encrypt(irk_be, r_pad, hash_block);

    /* Little-endian on br50: out_rpa_le[5] is MSB on air (0x40..0x7F) */
    out_rpa_le[5] = p0;
    out_rpa_le[4] = p1;
    out_rpa_le[3] = p2;
    out_rpa_le[2] = hash_block[13];
    out_rpa_le[1] = hash_block[14];
    out_rpa_le[0] = hash_block[15];
}

void phon_br50_gfps_generate_rpa(uint8_t out_rpa_le[6])
{
    if (out_rpa_le == NULL) {
        return;
    }
    if (!g_gfps.irk_ready) {
        uint8_t seed[24];
        uint8_t digest[32];
        get_random_number(seed, 16u);
        const u8 *edr = bt_get_mac_addr();
        if (edr != NULL) {
            memcpy(&seed[16], edr, 6u);
        } else {
            memset(&seed[16], 0x5Au, 6u);
        }
        seed[22] = 'R';
        seed[23] = 'P';
        phon_sha256_compute(seed, sizeof(seed), digest);
        memcpy(g_gfps.irk, digest, sizeof(g_gfps.irk));
        g_gfps.irk_ready = true;
        memset(seed, 0, sizeof(seed));
        memset(digest, 0, sizeof(digest));
    }

    uint8_t prand_be[3];
    get_random_number(prand_be, sizeof(prand_be));
    phon_br50_gfps_compute_rpa_from_irk(g_gfps.irk, prand_be, out_rpa_le);
}
