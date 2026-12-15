/*
 * Portable Clean-Room C11 LE Audio GATT DB, CSIS Crypto, ExtAdv & BASE Parser
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/le_audio_profile.h"
#include "phon/util/bits.h"
#include "phon/util/crypto.h"

#include <string.h>

/* =========================================================================
 * BTstack ATT Profile Database (12 Services, Handles 0x1000..0x1066)
 * ========================================================================= */

#define U16_LE(v) (uint8_t)((v) & 0xFFu), (uint8_t)(((v) >> 8) & 0xFFu)

#define ATT_PROP_RD     0x02u
#define ATT_PROP_WR_NR  0x04u
#define ATT_PROP_WR     0x08u
#define ATT_PROP_NTF    0x10u
#define ATT_PROP_DYN    0x0100u

#define REC_PRIM_SVC(hdl, uuid16) \
    0x0Au, 0x00u, U16_LE(ATT_PROP_RD), U16_LE(hdl), 0x00u, 0x28u, U16_LE(uuid16)

#define REC_INCLUDE(hdl, start_hdl, end_hdl, svc_uuid16) \
    0x0Eu, 0x00u, U16_LE(ATT_PROP_RD), U16_LE(hdl), 0x02u, 0x28u, \
    U16_LE(start_hdl), U16_LE(end_hdl), U16_LE(svc_uuid16)

#define REC_CHAR_DECL(hdl, props, val_hdl, uuid16) \
    0x0Du, 0x00u, U16_LE(ATT_PROP_RD), U16_LE(hdl), 0x03u, 0x28u, \
    (uint8_t)(props), U16_LE(val_hdl), U16_LE(uuid16)

#define REC_CHAR_VAL_DYN(hdl, props, uuid16) \
    0x08u, 0x00u, U16_LE((uint16_t)(props) | ATT_PROP_DYN), U16_LE(hdl), U16_LE(uuid16)

#define REC_CCC_DYN(hdl) \
    0x0Au, 0x00u, U16_LE(ATT_PROP_RD | ATT_PROP_WR | ATT_PROP_DYN), U16_LE(hdl), \
    0x02u, 0x29u, 0x00u, 0x00u

const uint8_t phon_lea_att_profile_db[] = {
    /* 1. GATT (0x1801): 0x1000..0x1004 */
    REC_PRIM_SVC(PHON_LEA_HDL_GATT_SVC, 0x1801u),
    REC_CHAR_DECL(0x1001u, ATT_PROP_RD, PHON_LEA_HDL_GATT_SERVER_SUP_FEAT, 0x2B3Au),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_GATT_SERVER_SUP_FEAT, ATT_PROP_RD, 0x2B3Au),
    REC_CHAR_DECL(0x1003u, ATT_PROP_RD | ATT_PROP_WR, PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT, 0x2B29u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT, ATT_PROP_RD | ATT_PROP_WR, 0x2B29u),

    /* 2. GAP (0x1800): 0x1005..0x100B */
    REC_PRIM_SVC(PHON_LEA_HDL_GAP_SVC, 0x1800u),
    REC_CHAR_DECL(0x1006u, ATT_PROP_RD, PHON_LEA_HDL_GAP_DEV_NAME, 0x2A00u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_GAP_DEV_NAME, ATT_PROP_RD, 0x2A00u),
    REC_CHAR_DECL(0x1008u, ATT_PROP_RD, PHON_LEA_HDL_GAP_APPEARANCE, 0x2A01u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_GAP_APPEARANCE, ATT_PROP_RD, 0x2A01u),
    REC_CHAR_DECL(0x100Au, ATT_PROP_RD, PHON_LEA_HDL_GAP_CENTRAL_ADDR_RES, 0x2AA6u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_GAP_CENTRAL_ADDR_RES, ATT_PROP_RD, 0x2AA6u),

    /* 3. DIS (0x180A): 0x100C..0x101E */
    REC_PRIM_SVC(PHON_LEA_HDL_DIS_SVC, 0x180Au),
    REC_CHAR_DECL(0x100Du, ATT_PROP_RD, PHON_LEA_HDL_DIS_SYSTEM_ID, 0x2A23u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_SYSTEM_ID, ATT_PROP_RD, 0x2A23u),
    REC_CHAR_DECL(0x100Fu, ATT_PROP_RD, PHON_LEA_HDL_DIS_MODEL_NUM, 0x2A24u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_MODEL_NUM, ATT_PROP_RD, 0x2A24u),
    REC_CHAR_DECL(0x1011u, ATT_PROP_RD, PHON_LEA_HDL_DIS_SERIAL_NUM, 0x2A25u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_SERIAL_NUM, ATT_PROP_RD, 0x2A25u),
    REC_CHAR_DECL(0x1013u, ATT_PROP_RD, PHON_LEA_HDL_DIS_FW_REV, 0x2A26u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_FW_REV, ATT_PROP_RD, 0x2A26u),
    REC_CHAR_DECL(0x1015u, ATT_PROP_RD, PHON_LEA_HDL_DIS_HW_REV, 0x2A27u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_HW_REV, ATT_PROP_RD, 0x2A27u),
    REC_CHAR_DECL(0x1017u, ATT_PROP_RD, PHON_LEA_HDL_DIS_SW_REV, 0x2A28u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_SW_REV, ATT_PROP_RD, 0x2A28u),
    REC_CHAR_DECL(0x1019u, ATT_PROP_RD, PHON_LEA_HDL_DIS_MFR_NAME, 0x2A29u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_MFR_NAME, ATT_PROP_RD, 0x2A29u),
    REC_CHAR_DECL(0x101Bu, ATT_PROP_RD, PHON_LEA_HDL_DIS_REG_CERT, 0x2A2Au),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_REG_CERT, ATT_PROP_RD, 0x2A2Au),
    REC_CHAR_DECL(0x101Du, ATT_PROP_RD, PHON_LEA_HDL_DIS_PNP_ID, 0x2A50u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_DIS_PNP_ID, ATT_PROP_RD, 0x2A50u),

    /* 4. PACS (0x1850): 0x101F..0x1031 */
    REC_PRIM_SVC(PHON_LEA_HDL_PACS_SVC, 0x1850u),
    REC_CHAR_DECL(0x1020u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_PACS_SINK_PAC, 0x2BC9u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_PACS_SINK_PAC, ATT_PROP_RD | ATT_PROP_NTF, 0x2BC9u),
    REC_CCC_DYN(PHON_LEA_HDL_PACS_SINK_PAC_CCC),
    REC_CHAR_DECL(0x1023u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_PACS_SINK_LOC, 0x2BCAu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_PACS_SINK_LOC, ATT_PROP_RD | ATT_PROP_NTF, 0x2BCAu),
    REC_CCC_DYN(PHON_LEA_HDL_PACS_SINK_LOC_CCC),
    REC_CHAR_DECL(0x1026u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_PACS_SRC_PAC, 0x2BCBu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_PACS_SRC_PAC, ATT_PROP_RD | ATT_PROP_NTF, 0x2BCBu),
    REC_CCC_DYN(PHON_LEA_HDL_PACS_SRC_PAC_CCC),
    REC_CHAR_DECL(0x1029u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_PACS_SRC_LOC, 0x2BCCu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_PACS_SRC_LOC, ATT_PROP_RD | ATT_PROP_NTF, 0x2BCCu),
    REC_CCC_DYN(PHON_LEA_HDL_PACS_SRC_LOC_CCC),
    REC_CHAR_DECL(0x102Cu, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_PACS_AVAIL_CTX, 0x2BCDu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_PACS_AVAIL_CTX, ATT_PROP_RD | ATT_PROP_NTF, 0x2BCDu),
    REC_CCC_DYN(PHON_LEA_HDL_PACS_AVAIL_CTX_CCC),
    REC_CHAR_DECL(0x102Fu, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_PACS_SUP_CTX, 0x2BCEu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_PACS_SUP_CTX, ATT_PROP_RD | ATT_PROP_NTF, 0x2BCEu),
    REC_CCC_DYN(PHON_LEA_HDL_PACS_SUP_CTX_CCC),

    /* 5. ASCS (0x184E): 0x1032..0x103E */
    REC_PRIM_SVC(PHON_LEA_HDL_ASCS_SVC, 0x184Eu),
    REC_CHAR_DECL(0x1033u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_ASCS_SINK_ASE1, 0x2BC4u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_ASCS_SINK_ASE1, ATT_PROP_RD | ATT_PROP_NTF, 0x2BC4u),
    REC_CCC_DYN(PHON_LEA_HDL_ASCS_SINK_ASE1_CCC),
    REC_CHAR_DECL(0x1036u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_ASCS_SINK_ASE2, 0x2BC4u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_ASCS_SINK_ASE2, ATT_PROP_RD | ATT_PROP_NTF, 0x2BC4u),
    REC_CCC_DYN(PHON_LEA_HDL_ASCS_SINK_ASE2_CCC),
    REC_CHAR_DECL(0x1039u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_ASCS_SRC_ASE, 0x2BC5u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_ASCS_SRC_ASE, ATT_PROP_RD | ATT_PROP_NTF, 0x2BC5u),
    REC_CCC_DYN(PHON_LEA_HDL_ASCS_SRC_ASE_CCC),
    REC_CHAR_DECL(0x103Cu, ATT_PROP_WR_NR | ATT_PROP_WR | ATT_PROP_NTF, PHON_LEA_HDL_ASCS_CP, 0x2BC6u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_ASCS_CP, ATT_PROP_WR_NR | ATT_PROP_WR | ATT_PROP_NTF, 0x2BC6u),
    REC_CCC_DYN(PHON_LEA_HDL_ASCS_CP_CCC),

    /* 6. CSIS (0x1846): 0x103F..0x104A */
    REC_PRIM_SVC(PHON_LEA_HDL_CSIS_SVC, 0x1846u),
    REC_CHAR_DECL(0x1040u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_CSIS_SIRK, 0x2B84u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_CSIS_SIRK, ATT_PROP_RD | ATT_PROP_NTF, 0x2B84u),
    REC_CCC_DYN(PHON_LEA_HDL_CSIS_SIRK_CCC),
    REC_CHAR_DECL(0x1043u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_CSIS_SET_SIZE, 0x2B85u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_CSIS_SET_SIZE, ATT_PROP_RD | ATT_PROP_NTF, 0x2B85u),
    REC_CCC_DYN(PHON_LEA_HDL_CSIS_SET_SIZE_CCC),
    REC_CHAR_DECL(0x1046u, ATT_PROP_RD | ATT_PROP_WR | ATT_PROP_NTF, PHON_LEA_HDL_CSIS_LOCK, 0x2B86u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_CSIS_LOCK, ATT_PROP_RD | ATT_PROP_WR | ATT_PROP_NTF, 0x2B86u),
    REC_CCC_DYN(PHON_LEA_HDL_CSIS_LOCK_CCC),
    REC_CHAR_DECL(0x1049u, ATT_PROP_RD, PHON_LEA_HDL_CSIS_RANK, 0x2B87u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_CSIS_RANK, ATT_PROP_RD, 0x2B87u),

    /* 7. VCS (0x1844): 0x104B..0x1053 */
    REC_PRIM_SVC(PHON_LEA_HDL_VCS_SVC, 0x1844u),
    REC_CHAR_DECL(0x104Cu, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_VCS_VOL_STATE, 0x2B7Du),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_VCS_VOL_STATE, ATT_PROP_RD | ATT_PROP_NTF, 0x2B7Du),
    REC_CCC_DYN(PHON_LEA_HDL_VCS_VOL_STATE_CCC),
    REC_CHAR_DECL(0x104Fu, ATT_PROP_WR, PHON_LEA_HDL_VCS_VOL_CP, 0x2B7Eu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_VCS_VOL_CP, ATT_PROP_WR, 0x2B7Eu),
    REC_CHAR_DECL(0x1051u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_VCS_VOL_FLAGS, 0x2B7Fu),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_VCS_VOL_FLAGS, ATT_PROP_RD | ATT_PROP_NTF, 0x2B7Fu),
    REC_CCC_DYN(PHON_LEA_HDL_VCS_VOL_FLAGS_CCC),

    /* 8. BASS (0x184F): 0x1054..0x1059 */
    REC_PRIM_SVC(PHON_LEA_HDL_BASS_SVC, 0x184Fu),
    REC_CHAR_DECL(0x1055u, ATT_PROP_WR_NR | ATT_PROP_WR, PHON_LEA_HDL_BASS_SCAN_CP, 0x2BC7u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_BASS_SCAN_CP, ATT_PROP_WR_NR | ATT_PROP_WR, 0x2BC7u),
    REC_CHAR_DECL(0x1057u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_BASS_RECV_STATE, 0x2BC8u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_BASS_RECV_STATE, ATT_PROP_RD | ATT_PROP_NTF, 0x2BC8u),
    REC_CCC_DYN(PHON_LEA_HDL_BASS_RECV_STATE_CCC),

    /* 9. CAS (0x1853): 0x105A..0x105B */
    REC_PRIM_SVC(PHON_LEA_HDL_CAS_SVC, 0x1853u),
    REC_INCLUDE(PHON_LEA_HDL_CAS_INCLUDE_CSIS, PHON_LEA_HDL_CSIS_SVC, PHON_LEA_HDL_CSIS_RANK, 0x1846u),

    /* 10. TMAS (0x1855): 0x105C..0x105E */
    REC_PRIM_SVC(PHON_LEA_HDL_TMAS_SVC, 0x1855u),
    REC_CHAR_DECL(0x105Du, ATT_PROP_RD, PHON_LEA_HDL_TMAS_ROLE, 0x2B51u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_TMAS_ROLE, ATT_PROP_RD, 0x2B51u),

    /* 11. MICS (0x184D): 0x105F..0x1062 */
    REC_PRIM_SVC(PHON_LEA_HDL_MICS_SVC, 0x184Du),
    REC_CHAR_DECL(0x1060u, ATT_PROP_RD | ATT_PROP_WR | ATT_PROP_NTF, PHON_LEA_HDL_MICS_MUTE, 0x2BC3u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_MICS_MUTE, ATT_PROP_RD | ATT_PROP_WR | ATT_PROP_NTF, 0x2BC3u),
    REC_CCC_DYN(PHON_LEA_HDL_MICS_MUTE_CCC),

    /* 12. BAS (0x180F): 0x1063..0x1066 */
    REC_PRIM_SVC(PHON_LEA_HDL_BAS_SVC, 0x180Fu),
    REC_CHAR_DECL(0x1064u, ATT_PROP_RD | ATT_PROP_NTF, PHON_LEA_HDL_BAS_BATTERY_LEVEL, 0x2A19u),
    REC_CHAR_VAL_DYN(PHON_LEA_HDL_BAS_BATTERY_LEVEL, ATT_PROP_RD | ATT_PROP_NTF, 0x2A19u),
    REC_CCC_DYN(PHON_LEA_HDL_BAS_BATTERY_LEVEL_CCC),

    /* End of database */
    0x00u, 0x00u
};

const uint16_t phon_lea_att_profile_db_len = (uint16_t)sizeof(phon_lea_att_profile_db);

/* =========================================================================
 * CSIS Crypto Helpers (BT-SIG CSIS v1.0 §4.3 - §4.7)
 * ========================================================================= */

void phon_lea_csis_s1(const uint8_t *m, size_t m_len, uint8_t out16[16])
{
    static const uint8_t k_zero16[16] = {0};
    if (out16 == NULL) {
        return;
    }
    phon_aes128_cmac(k_zero16, m, m_len, out16);
}

void phon_lea_csis_k1(const uint8_t n[16], const uint8_t salt[16],
                      const uint8_t *p, size_t p_len, uint8_t out16[16])
{
    uint8_t t[16];
    if (n == NULL || salt == NULL || out16 == NULL) {
        return;
    }
    phon_aes128_cmac(salt, n, 16u, t);
    phon_aes128_cmac(t, p, p_len, out16);
}

void phon_lea_csis_sef(const uint8_t k_msb[16], const uint8_t sirk_msb[16],
                       uint8_t out_enc_msb[16])
{
    static const uint8_t k_sirk_enc[7] = {'S', 'I', 'R', 'K', 'e', 'n', 'c'};
    static const uint8_t k_csis[4] = {'c', 's', 'i', 's'};
    uint8_t salt[16];
    uint8_t mask[16];

    if (k_msb == NULL || sirk_msb == NULL || out_enc_msb == NULL) {
        return;
    }
    phon_lea_csis_s1(k_sirk_enc, sizeof(k_sirk_enc), salt);
    phon_lea_csis_k1(k_msb, salt, k_csis, sizeof(k_csis), mask);
    for (size_t i = 0u; i < 16u; ++i) {
        out_enc_msb[i] = (uint8_t)(mask[i] ^ sirk_msb[i]);
    }
}

void phon_lea_csis_generate_rsi(const uint8_t sirk_msb[16],
                                const uint8_t prand3_lsb[3],
                                uint8_t out_rsi6[6])
{
    phon_aes128_ctx_t ctx;
    uint8_t block[16];
    uint8_t enc[16];
    uint8_t prand_lsb[3];

    if (sirk_msb == NULL || prand3_lsb == NULL || out_rsi6 == NULL) {
        return;
    }
    prand_lsb[0] = prand3_lsb[0];
    prand_lsb[1] = prand3_lsb[1];
    prand_lsb[2] = (uint8_t)((prand3_lsb[2] & 0x3Fu) | 0x40u);

    memset(block, 0, 13u);
    block[13] = prand_lsb[2];
    block[14] = prand_lsb[1];
    block[15] = prand_lsb[0];

    phon_aes128_init(&ctx, sirk_msb);
    phon_aes128_encrypt_block(&ctx, block, enc);

    out_rsi6[0] = enc[15];
    out_rsi6[1] = enc[14];
    out_rsi6[2] = enc[13];
    out_rsi6[3] = prand_lsb[0];
    out_rsi6[4] = prand_lsb[1];
    out_rsi6[5] = prand_lsb[2];
}

bool phon_lea_csis_verify_rsi(const uint8_t sirk_msb[16], const uint8_t rsi6[6])
{
    uint8_t expected[6];
    if (sirk_msb == NULL || rsi6 == NULL) {
        return false;
    }
    if ((rsi6[5] & 0xC0u) != 0x40u) {
        return false;
    }
    phon_lea_csis_generate_rsi(sirk_msb, &rsi6[3], expected);
    return (expected[0] == rsi6[0]) &&
           (expected[1] == rsi6[1]) &&
           (expected[2] == rsi6[2]);
}

/* =========================================================================
 * Extended Advertising AD Payload Builder
 * ========================================================================= */

uint16_t phon_lea_build_ext_adv_data(const char *device_name,
                                     const uint8_t rsi6[6],
                                     bool targeted,
                                     bool discoverable,
                                     uint16_t sink_ctx,
                                     uint16_t src_ctx,
                                     uint16_t tmap_role,
                                     uint8_t *out,
                                     uint16_t out_cap)
{
    static const uint16_t k_svc_uuids[] = {
        0x184Eu, /* ASCS */
        0x1850u, /* PACS */
        0x1844u, /* VCS */
        0x184Fu, /* BASS */
        0x1853u, /* CAS */
        0x1855u, /* TMAS */
    };
    uint8_t name_len = 0u;
    uint16_t needed;
    uint16_t pos = 0u;

    if (device_name != NULL) {
        size_t sl = strlen(device_name);
        if (sl > 24u) {
            sl = 24u;
        }
        name_len = (uint8_t)sl;
    }

    /* Fixed AD structures: Flags(3) + UUID16s(14) + Appearance(4) +
     * ASCS(10) + TMAS(6) + CAS(5) + BASS(4) = 46 B */
    needed = 46u;
    if (name_len > 0u) {
        needed = (uint16_t)(needed + 2u + name_len);
    }
    if (rsi6 != NULL) {
        needed = (uint16_t)(needed + 8u);
    }
    if (out == NULL || out_cap < needed) {
        return 0u;
    }

    /* 1. Flags (0x01) */
    out[pos++] = 2u;
    out[pos++] = 0x01u;
    out[pos++] = discoverable ? 0x06u : 0x04u;

    /* 2. Complete List of 16-bit Service Class UUIDs (0x03) */
    out[pos++] = (uint8_t)(1u + sizeof(k_svc_uuids));
    out[pos++] = 0x03u;
    for (size_t i = 0u; i < PHON_ARRAY_SIZE(k_svc_uuids); ++i) {
        phon_le16_write(&out[pos], k_svc_uuids[i]);
        pos = (uint16_t)(pos + 2u);
    }

    /* 3. Complete Local Name (0x09) */
    if (name_len > 0u) {
        out[pos++] = (uint8_t)(1u + name_len);
        out[pos++] = 0x09u;
        memcpy(&out[pos], device_name, name_len);
        pos = (uint16_t)(pos + name_len);
    }

    /* 4. Appearance (0x19) = 0x0942 (Earbud) */
    out[pos++] = 3u;
    out[pos++] = 0x19u;
    phon_le16_write(&out[pos], PHON_LEA_APPEARANCE_EARBUD);
    pos = (uint16_t)(pos + 2u);

    /* 5. Service Data ASCS (0x184E): Announcement Type + Sink/Src Ctx + MetaLen=0 */
    out[pos++] = 9u;
    out[pos++] = 0x16u;
    phon_le16_write(&out[pos], 0x184Eu);
    pos = (uint16_t)(pos + 2u);
    out[pos++] = targeted ? 0x01u : 0x00u;
    phon_le16_write(&out[pos], sink_ctx);
    pos = (uint16_t)(pos + 2u);
    phon_le16_write(&out[pos], src_ctx);
    pos = (uint16_t)(pos + 2u);
    out[pos++] = 0x00u;

    /* 6. Service Data TMAS (0x1855) */
    out[pos++] = 5u;
    out[pos++] = 0x16u;
    phon_le16_write(&out[pos], 0x1855u);
    pos = (uint16_t)(pos + 2u);
    phon_le16_write(&out[pos], tmap_role);
    pos = (uint16_t)(pos + 2u);

    /* 7. Service Data CAS (0x1853) */
    out[pos++] = 4u;
    out[pos++] = 0x16u;
    phon_le16_write(&out[pos], 0x1853u);
    pos = (uint16_t)(pos + 2u);
    out[pos++] = targeted ? 0x01u : 0x00u;

    /* 8. Service Data BASS (0x184F) */
    out[pos++] = 3u;
    out[pos++] = 0x16u;
    phon_le16_write(&out[pos], 0x184Fu);
    pos = (uint16_t)(pos + 2u);

    /* 9. Resolvable Set Identifier (0x2E) */
    if (rsi6 != NULL) {
        out[pos++] = 7u;
        out[pos++] = 0x2Eu;
        memcpy(&out[pos], rsi6, 6u);
        pos = (uint16_t)(pos + 6u);
    }

    return pos;
}

/* =========================================================================
 * BASE (0x1851) Auracast Broadcast Audio Announcement LTV Parser
 * ========================================================================= */

static uint32_t lea_sr_from_code(uint8_t code)
{
    static const uint32_t k_sr_hz[] = {
        0u, 8000u, 11025u, 16000u, 22050u, 24000u, 32000u,
        44100u, 48000u, 88200u, 96000u, 176400u, 192000u, 384000u
    };
    if (code >= PHON_ARRAY_SIZE(k_sr_hz)) {
        return 0u;
    }
    return k_sr_hz[code];
}

static bool lea_parse_codec_ltv(const uint8_t *ltv, uint8_t len,
                                uint32_t *sr_hz, uint8_t *frame_dms,
                                uint32_t *audio_loc, uint16_t *octets,
                                uint8_t *blocks_per_sdu)
{
    uint8_t pos = 0u;
    while (pos < len) {
        uint8_t item_len = ltv[pos];
        if (item_len == 0u || (uint16_t)pos + 1u + item_len > len) {
            return false;
        }
        uint8_t type = ltv[pos + 1u];
        const uint8_t *val = &ltv[pos + 2u];
        uint8_t vlen = (uint8_t)(item_len - 1u);

        if (type == 0x01u && vlen == 1u && sr_hz != NULL) {
            *sr_hz = lea_sr_from_code(val[0]);
        } else if (type == 0x02u && vlen == 1u && frame_dms != NULL) {
            *frame_dms = (val[0] == 0u) ? 75u : (val[0] == 1u ? 100u : 0u);
        } else if (type == 0x03u && vlen == 4u && audio_loc != NULL) {
            *audio_loc = phon_le32_read(val);
        } else if (type == 0x04u && vlen == 2u && octets != NULL) {
            *octets = phon_le16_read(val);
        } else if (type == 0x05u && vlen == 1u && blocks_per_sdu != NULL) {
            *blocks_per_sdu = val[0];
        }
        pos = (uint8_t)(pos + 1u + item_len);
    }
    return true;
}

static bool lea_validate_ltv_stream(const uint8_t *ltv, uint8_t len)
{
    uint8_t pos = 0u;
    while (pos < len) {
        uint8_t item_len = ltv[pos];
        if (item_len == 0u || (uint16_t)pos + 1u + item_len > len) {
            return false;
        }
        pos = (uint8_t)(pos + 1u + item_len);
    }
    return true;
}

bool phon_lea_base_parse(const uint8_t *data, uint16_t len, phon_lea_base_info_t *out)
{
    uint16_t pos = 0u;
    uint8_t raw_subgroups;

    if (data == NULL || out == NULL || len < 4u) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    out->presentation_delay_us = (uint32_t)data[0] |
                                 ((uint32_t)data[1] << 8) |
                                 ((uint32_t)data[2] << 16);
    raw_subgroups = data[3];
    if (raw_subgroups == 0u) {
        return false;
    }
    pos = 4u;

    for (uint8_t sg_idx = 0u; sg_idx < raw_subgroups; ++sg_idx) {
        if ((uint16_t)(pos + 7u) > len) {
            return false;
        }
        uint8_t raw_bis = data[pos++];
        if (raw_bis == 0u) {
            return false;
        }
        const uint8_t *codec_id = &data[pos];
        pos = (uint16_t)(pos + 5u);

        uint8_t cfg_len = data[pos++];
        if ((uint16_t)(pos + cfg_len + 1u) > len) {
            return false;
        }
        const uint8_t *cfg = &data[pos];
        pos = (uint16_t)(pos + cfg_len);

        uint32_t sg_sr = 0u;
        uint8_t  sg_dms = 0u;
        uint32_t sg_loc = 0u;
        uint16_t sg_oct = 0u;
        uint8_t  sg_blk = 1u;
        if (!lea_parse_codec_ltv(cfg, cfg_len, &sg_sr, &sg_dms, &sg_loc, &sg_oct, &sg_blk)) {
            return false;
        }

        uint8_t meta_len = data[pos++];
        if ((uint16_t)(pos + meta_len) > len) {
            return false;
        }
        const uint8_t *meta = &data[pos];
        pos = (uint16_t)(pos + meta_len);
        if (!lea_validate_ltv_stream(meta, meta_len)) {
            return false;
        }

        phon_lea_base_subgroup_t *sg = NULL;
        if (sg_idx < PHON_LEA_BASE_MAX_SUBGROUPS) {
            sg = &out->subgroups[sg_idx];
            memcpy(sg->codec_id, codec_id, 5u);
            sg->sr_hz = sg_sr;
            sg->frame_dms = sg_dms;
            sg->audio_loc = sg_loc;
            sg->octets = sg_oct;
            sg->blocks_per_sdu = sg_blk;
            sg->metadata_len = (meta_len > PHON_LEA_BASE_MAX_META)
                             ? (uint8_t)PHON_LEA_BASE_MAX_META
                             : meta_len;
            if (sg->metadata_len > 0u) {
                memcpy(sg->metadata, meta, sg->metadata_len);
            }
        }

        for (uint8_t b = 0u; b < raw_bis; ++b) {
            if ((uint16_t)(pos + 2u) > len) {
                return false;
            }
            uint8_t bis_index = data[pos++];
            uint8_t bis_cfg_len = data[pos++];
            if (bis_index == 0u || bis_index > 31u || (uint16_t)(pos + bis_cfg_len) > len) {
                return false;
            }
            const uint8_t *bis_cfg = &data[pos];
            pos = (uint16_t)(pos + bis_cfg_len);

            uint32_t bis_loc = sg_loc;
            if (!lea_parse_codec_ltv(bis_cfg, bis_cfg_len, NULL, NULL, &bis_loc, NULL, NULL)) {
                return false;
            }
            if (sg != NULL && b < PHON_LEA_BASE_MAX_BIS) {
                sg->bis[b].bis_index = bis_index;
                sg->bis[b].audio_loc = bis_loc;
                sg->num_bis = (uint8_t)(b + 1u);
            }
        }
        if (sg != NULL) {
            out->num_subgroups = (uint8_t)(sg_idx + 1u);
        }
    }

    return (pos == len);
}
