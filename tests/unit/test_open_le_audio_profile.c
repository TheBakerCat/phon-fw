/*
 * Host Unit Test: Portable C11 LE Audio Profile Core (Layer A)
 *
 * Covers: ATT DB record walk (0x1000..0x1066), CSIS crypto (s1/k1/sef/sih),
 * ExtAdv builder, BASE 0x1851 LTV parser, PACS, ASCS multi-ASE + CIS reuse,
 * VCS, MICS, CSIS lock/SIRK, BASS, BAS, DIS, GAP, GATT, and TMAS.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/le_audio_profile.h"
#include "phon/util/bits.h"
#include "phon/util/crypto.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures;

#define CHECK(cond, msg) do {                                            \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        ++g_failures;                                                    \
    }                                                                    \
} while (0)

/* =========================================================================
 * Callback Test Fixture
 * ========================================================================= */

typedef struct {
    bool     provide_ltk;
    uint8_t  ltk_msb[16];
    uint32_t req_notify_cnt;
    uint16_t req_notify_last_hdl;

    uint32_t ascs_evt_cnt;
    uint8_t  last_ascs_ase_id;
    uint8_t  last_ascs_evt_type;
    uint8_t  last_ascs_status;
    uint8_t  last_ascs_meta[PHON_LEA_MAX_META_LEN];
    uint8_t  last_ascs_meta_len;

    uint32_t vcs_evt_cnt;
    uint8_t  last_vcs_vol;
    uint8_t  last_vcs_cnt;
    uint8_t  last_vcs_mute;

    uint32_t mics_evt_cnt;
    uint8_t  last_mics_mute;

    uint32_t bass_evt_cnt;
    uint8_t  last_bass_op;
    phon_lea_bass_event_t last_bass_evt;
} test_ctx_t;

static bool cb_get_ltk(void *user, uint16_t con_hdl, uint8_t out_ltk_msb[16])
{
    (void)con_hdl;
    test_ctx_t *ctx = (test_ctx_t *)user;
    if (!ctx->provide_ltk) {
        return false;
    }
    memcpy(out_ltk_msb, ctx->ltk_msb, 16u);
    return true;
}

static void cb_on_ascs_event(void *user, uint16_t con_hdl, uint8_t ase_id,
                             uint8_t evt_type, uint8_t status,
                             const uint8_t *meta, uint8_t meta_len)
{
    (void)con_hdl;
    test_ctx_t *ctx = (test_ctx_t *)user;
    ++ctx->ascs_evt_cnt;
    ctx->last_ascs_ase_id = ase_id;
    ctx->last_ascs_evt_type = evt_type;
    ctx->last_ascs_status = status;
    ctx->last_ascs_meta_len = meta_len;
    if (meta != NULL && meta_len > 0u && meta_len <= sizeof(ctx->last_ascs_meta)) {
        memcpy(ctx->last_ascs_meta, meta, meta_len);
    }
}

static void cb_on_vcs_change(void *user, uint16_t con_hdl,
                             uint8_t volume, uint8_t change_cnt, uint8_t mute)
{
    (void)con_hdl;
    test_ctx_t *ctx = (test_ctx_t *)user;
    ++ctx->vcs_evt_cnt;
    ctx->last_vcs_vol = volume;
    ctx->last_vcs_cnt = change_cnt;
    ctx->last_vcs_mute = mute;
}

static void cb_on_mics_change(void *user, uint16_t con_hdl, uint8_t mute)
{
    (void)con_hdl;
    test_ctx_t *ctx = (test_ctx_t *)user;
    ++ctx->mics_evt_cnt;
    ctx->last_mics_mute = mute;
}

static void cb_on_bass_cp(void *user, uint16_t con_hdl,
                          uint8_t opcode, const phon_lea_bass_event_t *evt)
{
    (void)con_hdl;
    test_ctx_t *ctx = (test_ctx_t *)user;
    ++ctx->bass_evt_cnt;
    ctx->last_bass_op = opcode;
    if (evt != NULL) {
        ctx->last_bass_evt = *evt;
    }
}

static void cb_request_notify(void *user, uint16_t con_hdl)
{
    test_ctx_t *ctx = (test_ctx_t *)user;
    ++ctx->req_notify_cnt;
    ctx->req_notify_last_hdl = con_hdl;
}

static void init_test_server(phon_lea_server_t *srv, test_ctx_t *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    const phon_lea_server_cbs_t cbs = {
        .get_ltk        = cb_get_ltk,
        .on_ascs_event  = cb_on_ascs_event,
        .on_vcs_change  = cb_on_vcs_change,
        .on_mics_change = cb_on_mics_change,
        .on_bass_cp     = cb_on_bass_cp,
        .request_notify = cb_request_notify,
    };
    phon_lea_server_init(srv, &cbs, ctx);
}

static void enable_ccc(phon_lea_server_t *srv, uint16_t con_hdl, uint16_t ccc_hdl)
{
    const uint8_t on[2] = { 0x01u, 0x00u };
    CHECK(phon_lea_server_att_write(srv, con_hdl, ccc_hdl, on, 2u) == 0, "Enable CCC");
}

/* =========================================================================
 * 1. ATT Profile DB Walk (0x1000..0x1066)
 * ========================================================================= */

static void test_att_db_layout_and_handles(void)
{
    const uint8_t *db = phon_lea_att_profile_db;
    const uint16_t db_len = phon_lea_att_profile_db_len;
    uint16_t pos = 0u;
    uint16_t expected_hdl = 0x1000u;
    uint16_t svc_mask = 0u;
    bool cas_include_ok = false;

    static const uint16_t k_expected_svcs[12] = {
        0x1801u, 0x1800u, 0x180Au, 0x1850u, 0x184Eu, 0x1846u,
        0x1844u, 0x184Fu, 0x1853u, 0x1855u, 0x184Du, 0x180Fu
    };

    while (pos + 2u <= db_len) {
        uint16_t rec_size = phon_le16_read(&db[pos]);
        if (rec_size == 0u) {
            break;
        }
        CHECK(rec_size >= 8u && pos + rec_size <= db_len, "ATT record size within bounds");
        uint16_t flags  = phon_le16_read(&db[pos + 2u]);
        uint16_t handle = phon_le16_read(&db[pos + 4u]);
        uint16_t uuid16 = phon_le16_read(&db[pos + 6u]);
        (void)flags;

        CHECK(handle == expected_hdl, "Contiguous ATT handle 0x1000..0x1066");
        ++expected_hdl;

        if (uuid16 == 0x2800u && rec_size == 10u) {
            uint16_t svc_uuid = phon_le16_read(&db[pos + 8u]);
            for (size_t s = 0u; s < 12u; ++s) {
                if (k_expected_svcs[s] == svc_uuid) {
                    svc_mask |= (uint16_t)(1u << s);
                }
            }
        }
        if (handle == PHON_LEA_HDL_CAS_INCLUDE_CSIS && uuid16 == 0x2802u && rec_size == 14u) {
            uint16_t inc_start = phon_le16_read(&db[pos + 8u]);
            uint16_t inc_end   = phon_le16_read(&db[pos + 10u]);
            uint16_t inc_uuid  = phon_le16_read(&db[pos + 12u]);
            cas_include_ok = (inc_start == 0x103Fu && inc_end == 0x104Au && inc_uuid == 0x1846u);
        }

        pos = (uint16_t)(pos + rec_size);
    }

    CHECK(pos + 2u == db_len && db[pos] == 0x00u && db[pos + 1u] == 0x00u,
          "ATT DB terminates cleanly with 0x0000");
    CHECK(expected_hdl == 0x1067u, "All 103 ATT handles 0x1000..0x1066 present");
    CHECK(svc_mask == 0x0FFFu, "All 12 primary service UUIDs present");
    CHECK(cas_include_ok, "CAS 0x105B includes CSIS 0x103F..0x104A (0x1846)");
}

/* =========================================================================
 * 2. CSIS Crypto (s1, k1, sef, sih/RSI) & Encrypted SIRK / Lock
 * ========================================================================= */

static void test_csis_crypto_and_server_sirk_lock(void)
{
    /* CSIS v1.0 Appendix A test vectors (big-endian / MSB-first):
     * s1("SIRKenc") = AES-CMAC(0^16, "SIRKenc")
     * k1(N, SALT, P) = AES-CMAC(AES-CMAC(SALT, N), P) */
    const uint8_t sirk_msb[16] = {
        0x45u,0x7Du,0x7Du,0x09u,0x21u,0xA1u,0xFDu,0x22u,
        0xCEu,0xCDu,0x8Cu,0x86u,0xDDu,0x72u,0xCCu,0xCDu
    };
    const uint8_t k_msb[16] = {
        0x67u,0x6Eu,0x1Bu,0x9Bu,0xD4u,0xE2u,0x01u,0x9Du,
        0x66u,0x25u,0x22u,0x25u,0x7Bu,0xE3u,0x31u,0x5Fu
    };
    const uint8_t zero16[16] = {0};

    uint8_t s1_out[16], s1_ref[16];
    const uint8_t msg[7] = {'S', 'I', 'R', 'K', 'e', 'n', 'c'};
    phon_lea_csis_s1(msg, sizeof(msg), s1_out);
    phon_aes128_cmac(zero16, msg, sizeof(msg), s1_ref);
    CHECK(memcmp(s1_out, s1_ref, 16u) == 0, "CSIS s1 matches AES-CMAC(0, m)");

    uint8_t k1_out[16], t_ref[16], k1_ref[16];
    const uint8_t p[4] = {'c', 's', 'i', 's'};
    phon_lea_csis_k1(k_msb, s1_out, p, sizeof(p), k1_out);
    phon_aes128_cmac(s1_out, k_msb, 16u, t_ref);
    phon_aes128_cmac(t_ref, p, sizeof(p), k1_ref);
    CHECK(memcmp(k1_out, k1_ref, 16u) == 0, "CSIS k1 matches two-step AES-CMAC");

    uint8_t enc1[16], dec1[16];
    phon_lea_csis_sef(k_msb, sirk_msb, enc1);
    for (size_t i = 0u; i < 16u; ++i) {
        CHECK(enc1[i] == (uint8_t)(k1_out[i] ^ sirk_msb[i]), "CSIS sef XORs k1 mask with SIRK");
    }
    phon_lea_csis_sef(k_msb, enc1, dec1);
    CHECK(memcmp(dec1, sirk_msb, 16u) == 0, "CSIS sef involution decrypts SIRK");

    /* RSI generation & verification */
    const uint8_t prand3[3] = {0x9Au, 0xBCu, 0xFFu}; /* top 2 bits masked to 01 -> 0x7F */
    uint8_t rsi[6];
    phon_lea_csis_generate_rsi(sirk_msb, prand3, rsi);
    CHECK(rsi[3] == 0x9Au && rsi[4] == 0xBCu && rsi[5] == 0x7Fu, "RSI prand top 2 bits masked to 01");
    CHECK(phon_lea_csis_verify_rsi(sirk_msb, rsi), "RSI verifies with matching SIRK");

    /* Cross-check RSI hash against direct AES-128 */
    phon_aes128_ctx_t aes;
    uint8_t blk[16] = {0}, aes_out[16];
    blk[13] = rsi[5]; blk[14] = rsi[4]; blk[15] = rsi[3];
    phon_aes128_init(&aes, sirk_msb);
    phon_aes128_encrypt_block(&aes, blk, aes_out);
    CHECK(rsi[0] == aes_out[15] && rsi[1] == aes_out[14] && rsi[2] == aes_out[13],
          "RSI hash matches LSB-reversed AES-128[13..15]");

    uint8_t bad_rsi[6];
    memcpy(bad_rsi, rsi, 6u);
    bad_rsi[0] ^= 0x01u;
    CHECK(!phon_lea_csis_verify_rsi(sirk_msb, bad_rsi), "Tampered RSI hash rejected");
    memcpy(bad_rsi, rsi, 6u);
    bad_rsi[5] = (uint8_t)((bad_rsi[5] & 0x3Fu) | 0x80u);
    CHECK(!phon_lea_csis_verify_rsi(sirk_msb, bad_rsi), "Invalid RSI prand tag (10) rejected");

    /* Server CSIS SIRK (plaintext vs encrypted) & Lock */
    phon_lea_server_t srv;
    test_ctx_t ctx;
    init_test_server(&srv, &ctx);
    phon_lea_server_on_connect(&srv, 0x0010u);
    phon_lea_server_on_connect(&srv, 0x0011u);
    phon_lea_server_set_sirk(&srv, sirk_msb, false);

    uint8_t buf[32];
    uint16_t n = phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_CSIS_SIRK, 0u, buf, sizeof(buf));
    CHECK(n == 17u && buf[0] == 0x01u, "Plaintext SIRK type 0x01");
    for (size_t i = 0u; i < 16u; ++i) {
        CHECK(buf[1u + i] == sirk_msb[15u - i], "Plaintext SIRK wire order LSB-first");
    }

    phon_lea_server_set_sirk(&srv, sirk_msb, true);
    ctx.provide_ltk = false;
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_CSIS_SIRK, 0u, buf, sizeof(buf)) == 0u,
          "Encrypted SIRK blocked without LTK");

    ctx.provide_ltk = true;
    memcpy(ctx.ltk_msb, k_msb, 16u);
    n = phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_CSIS_SIRK, 0u, buf, sizeof(buf));
    CHECK(n == 17u && buf[0] == 0x00u, "Encrypted SIRK type 0x00 with LTK");
    for (size_t i = 0u; i < 16u; ++i) {
        CHECK(buf[1u + i] == enc1[15u - i], "Encrypted SIRK matches sef(LTK, SIRK)");
    }

    /* CSIS SetSize, Rank, Lock */
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_CSIS_SET_SIZE, 0u, buf, sizeof(buf)) == 1u &&
          buf[0] == 1u, "CSIS SetSize == 1");
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_CSIS_RANK, 0u, buf, sizeof(buf)) == 1u &&
          buf[0] == 1u, "CSIS Rank == 1");
    const uint8_t lock_req[1] = {0x02u};
    const uint8_t unlock_req[1] = {0x01u};
    CHECK(phon_lea_server_att_write(&srv, 0x0010u, PHON_LEA_HDL_CSIS_LOCK, lock_req, 1u) == 0,
          "Conn1 acquires CSIS lock");
    CHECK(phon_lea_server_att_write(&srv, 0x0011u, PHON_LEA_HDL_CSIS_LOCK, lock_req, 1u) == PHON_LEA_CSIS_ERR_LOCK_DENIED,
          "Conn2 denied CSIS lock");
    CHECK(phon_lea_server_att_write(&srv, 0x0011u, PHON_LEA_HDL_CSIS_LOCK, unlock_req, 1u) == PHON_LEA_CSIS_ERR_LOCK_RELEASE,
          "Conn2 cannot release Conn1 lock");
    phon_lea_server_on_disconnect(&srv, 0x0010u);
    CHECK(phon_lea_server_att_read(&srv, 0x0011u, PHON_LEA_HDL_CSIS_LOCK, 0u, buf, sizeof(buf)) == 1u &&
          buf[0] == 1u, "Disconnect auto-releases CSIS lock");
}

/* =========================================================================
 * 3. Extended Advertising AD Payload Builder
 * ========================================================================= */

static void test_ext_adv_builder(void)
{
    const uint8_t rsi[6] = {0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u};
    uint8_t adv[128];

    CHECK(phon_lea_build_ext_adv_data("Phon-S40 LE", rsi, false, true,
                                      0x000Fu, 0x0003u, 0x002Au, NULL, 0u) == 0u,
          "NULL out returns 0");
    CHECK(phon_lea_build_ext_adv_data("Phon-S40 LE", rsi, false, true,
                                      0x000Fu, 0x0003u, 0x002Au, adv, 10u) == 0u,
          "Undersized out_cap returns 0");

    for (int targeted = 0; targeted <= 1; ++targeted) {
        uint16_t len = phon_lea_build_ext_adv_data("Phon-S40 LE", rsi,
                                                   targeted != 0, true,
                                                   0x000Fu, 0x0003u, 0x002Au,
                                                   adv, sizeof(adv));
        CHECK(len > 0u && len <= 96u, "ExtAdv payload fits <= 96 B");

        bool seen_flags = false, seen_uuids = false, seen_name = false, seen_app = false;
        bool seen_ascs = false, seen_tmas = false, seen_cas = false, seen_bass = false, seen_rsi = false;
        uint16_t pos = 0u;
        while (pos < len) {
            uint8_t ad_len = adv[pos];
            CHECK(ad_len >= 1u && (uint16_t)(pos + 1u + ad_len) <= len, "Valid AD TLV length");
            uint8_t ad_type = adv[pos + 1u];
            const uint8_t *val = &adv[pos + 2u];
            uint8_t vlen = (uint8_t)(ad_len - 1u);

            if (ad_type == 0x01u && vlen == 1u) {
                seen_flags = (val[0] == 0x06u);
            } else if (ad_type == 0x03u && vlen >= 12u) {
                seen_uuids = true;
            } else if (ad_type == 0x09u && vlen == 11u) {
                seen_name = (memcmp(val, "Phon-S40 LE", 11u) == 0);
            } else if (ad_type == 0x19u && vlen == 2u) {
                seen_app = (phon_le16_read(val) == 0x0942u);
            } else if (ad_type == 0x2Eu && vlen == 6u) {
                seen_rsi = (memcmp(val, rsi, 6u) == 0);
            } else if (ad_type == 0x16u && vlen >= 2u) {
                uint16_t uuid = phon_le16_read(val);
                if (uuid == 0x184Eu && vlen == 8u) {
                    seen_ascs = (val[2] == (uint8_t)targeted) &&
                                (phon_le16_read(&val[3]) == 0x000Fu) &&
                                (phon_le16_read(&val[5]) == 0x0003u);
                } else if (uuid == 0x1855u && vlen == 4u) {
                    seen_tmas = (phon_le16_read(&val[2]) == 0x002Au);
                } else if (uuid == 0x1853u && vlen == 3u) {
                    seen_cas = (val[2] == (uint8_t)targeted);
                } else if (uuid == 0x184Fu && vlen == 2u) {
                    seen_bass = true;
                }
            }
            pos = (uint16_t)(pos + 1u + ad_len);
        }
        CHECK(pos == len, "ExtAdv AD structures consume exact length");
        CHECK(seen_flags && seen_uuids && seen_name && seen_app &&
              seen_ascs && seen_tmas && seen_cas && seen_bass && seen_rsi,
              "All required ExtAdv AD structures present and valid");
    }
}

/* =========================================================================
 * 4. BASE (0x1851) Auracast Parser
 * ========================================================================= */

static void test_base_parser(void)
{
    /* 1-subgroup, 2-BIS stereo 48kHz 10ms 100-octet LC3, presentation delay 40000 us */
    const uint8_t base_stereo[] = {
        0x40u, 0x9Cu, 0x00u, /* Presentation Delay = 40000 us */
        0x01u,               /* Num_Subgroups = 1 */
        0x02u,               /* Num_BIS = 2 */
        0x06u, 0x00u, 0x00u, 0x00u, 0x00u, /* Codec ID: LC3 */
        0x0Du,               /* Codec_Specific_Config_Len = 13 */
        0x02u, 0x01u, 0x08u, /* Sampling Freq = 48 kHz (code 8) */
        0x02u, 0x02u, 0x01u, /* Frame Duration = 10 ms (code 1) */
        0x03u, 0x04u, 0x64u, 0x00u, /* Octets/Frame = 100 */
        0x02u, 0x05u, 0x01u, /* Blocks/SDU = 1 */
        0x04u,               /* Metadata_Len = 4 */
        0x03u, 0x02u, 0x04u, 0x00u, /* Streaming Audio Contexts = Media (0x0004) */
        /* BIS 1: FL (0x01) */
        0x01u, 0x06u,
        0x05u, 0x03u, 0x01u, 0x00u, 0x00u, 0x00u,
        /* BIS 2: FR (0x02) */
        0x02u, 0x06u,
        0x05u, 0x03u, 0x02u, 0x00u, 0x00u, 0x00u
    };

    phon_lea_base_info_t info;
    CHECK(phon_lea_base_parse(base_stereo, (uint16_t)sizeof(base_stereo), &info),
          "Parse valid 2-BIS stereo BASE");
    CHECK(info.presentation_delay_us == 40000u, "BASE presentation delay 40000 us");
    CHECK(info.num_subgroups == 1u, "BASE 1 subgroup");
    CHECK(info.subgroups[0].sr_hz == 48000u, "BASE 48 kHz");
    CHECK(info.subgroups[0].frame_dms == 100u, "BASE 10 ms (100 dms)");
    CHECK(info.subgroups[0].octets == 100u, "BASE 100 octets/frame");
    CHECK(info.subgroups[0].num_bis == 2u, "BASE 2 BIS entries");
    CHECK(info.subgroups[0].bis[0].bis_index == 1u && info.subgroups[0].bis[0].audio_loc == 0x01u,
          "BASE BIS 1 = FL");
    CHECK(info.subgroups[0].bis[1].bis_index == 2u && info.subgroups[0].bis[1].audio_loc == 0x02u,
          "BASE BIS 2 = FR");
    CHECK(info.subgroups[0].metadata_len == 4u, "BASE subgroup metadata len == 4");

    /* Truncated / malformed fuzz checks */
    CHECK(!phon_lea_base_parse(NULL, 10u, &info), "BASE NULL data rejected");
    CHECK(!phon_lea_base_parse(base_stereo, 3u, &info), "BASE < 4 bytes rejected");
    for (uint16_t tlen = 4u; tlen < (uint16_t)sizeof(base_stereo); ++tlen) {
        CHECK(!phon_lea_base_parse(base_stereo, tlen, &info), "Truncated BASE rejected");
    }
    uint8_t bad_ltv[sizeof(base_stereo)];
    memcpy(bad_ltv, base_stereo, sizeof(base_stereo));
    bad_ltv[11] = 0x00u; /* 0-length LTV item */
    CHECK(!phon_lea_base_parse(bad_ltv, (uint16_t)sizeof(bad_ltv), &info), "0-len LTV rejected");
    memcpy(bad_ltv, base_stereo, sizeof(base_stereo));
    bad_ltv[3] = 0x00u; /* 0 subgroups */
    CHECK(!phon_lea_base_parse(bad_ltv, (uint16_t)sizeof(bad_ltv), &info), "0 subgroups rejected");
}

/* =========================================================================
 * 5. PACS Reads & Notifications
 * ========================================================================= */

static void test_pacs_reads_and_notifications(void)
{
    phon_lea_server_t srv;
    test_ctx_t ctx;
    init_test_server(&srv, &ctx);
    phon_lea_server_on_connect(&srv, 0x0010u);

    /* Size query + full read + partial offset read */
    uint16_t sz = phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_PACS_SINK_PAC, 0u, NULL, 0u);
    CHECK(sz == 31u, "Sink PAC size query == 31 B");

    uint8_t pac[31];
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_PACS_SINK_PAC, 0u, pac, 16u) == 16u,
          "Sink PAC first 16 B chunk");
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_PACS_SINK_PAC, 16u, &pac[16], 16u) == 15u,
          "Sink PAC remaining 15 B offset read");
    CHECK(pac[0] == 1u && pac[1] == 0x06u && pac[16] == 0x03u, "Sink PAC LC3 1|2ch record");

    uint8_t loc[4];
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_PACS_SINK_LOC, 0u, loc, 4u) == 4u &&
          phon_le32_read(loc) == 0x00000003u, "Default SinkLoc == 0x00000003");
    CHECK(phon_lea_server_att_read(&srv, 0x0010u, PHON_LEA_HDL_PACS_SRC_LOC, 0u, loc, 4u) == 4u &&
          phon_le32_read(loc) == 0x00000001u, "Default SourceLoc == 0x00000001");

    enable_ccc(&srv, 0x0010u, PHON_LEA_HDL_PACS_AVAIL_CTX_CCC);
    phon_lea_server_set_pacs_contexts(&srv, 0x000Eu, 0x0002u, 0x0FFFu, 0x0FFFu);
    CHECK(ctx.req_notify_cnt == 1u, "PACS context update triggered request_notify");

    uint16_t nhdl = 0u, nlen = 0u;
    uint8_t nbuf[32];
    CHECK(phon_lea_server_pop_notification(&srv, 0x0010u, &nhdl, nbuf, sizeof(nbuf), &nlen),
          "PACS avail ctx notification popped");
    CHECK(nhdl == PHON_LEA_HDL_PACS_AVAIL_CTX && nlen == 4u &&
          phon_le16_read(&nbuf[0]) == 0x000Eu && phon_le16_read(&nbuf[2]) == 0x0002u,
          "PACS avail ctx notification payload matches");
}

/* =========================================================================
 * 6. ASCS Full Lifecycle, Notification Priority & CIS Reuse
 * ========================================================================= */

static void test_ascs_full_lifecycle_and_cis_reuse(void)
{
    phon_lea_server_t srv;
    test_ctx_t ctx;
    init_test_server(&srv, &ctx);
    const uint16_t con = 0x0020u;
    phon_lea_server_on_connect(&srv, con);
    CHECK(!phon_lea_server_is_ascs_connected(&srv, con), "ASCS not connected initially");

    enable_ccc(&srv, con, PHON_LEA_HDL_ASCS_CP_CCC);
    enable_ccc(&srv, con, PHON_LEA_HDL_ASCS_SINK_ASE1_CCC);
    enable_ccc(&srv, con, PHON_LEA_HDL_ASCS_SINK_ASE2_CCC);
    enable_ccc(&srv, con, PHON_LEA_HDL_ASCS_SRC_ASE_CCC);
    CHECK(phon_lea_server_is_ascs_connected(&srv, con), "ASCS connected after CCC enable");

    /* Multi-ASE Config Codec: ASE 1 (Sink), ASE 2 (Sink), ASE 3 (Source) in one write */
    const uint8_t cfg_codec_3[] = {
        0x01u, 0x03u,
        /* ASE 1: 48kHz, 10ms, FL, 100 octets */
        0x01u, 0x02u, 0x02u, 0x06u,0x00u,0x00u,0x00u,0x00u, 16u,
        0x02u,0x01u,0x08u, 0x02u,0x02u,0x01u, 0x05u,0x03u,0x01u,0x00u,0x00u,0x00u, 0x03u,0x04u,0x64u,0x00u,
        /* ASE 2: 48kHz, 10ms, FR, 100 octets */
        0x02u, 0x02u, 0x02u, 0x06u,0x00u,0x00u,0x00u,0x00u, 16u,
        0x02u,0x01u,0x08u, 0x02u,0x02u,0x01u, 0x05u,0x03u,0x02u,0x00u,0x00u,0x00u, 0x03u,0x04u,0x64u,0x00u,
        /* ASE 3: 32kHz, 10ms, FL, 80 octets */
        0x03u, 0x02u, 0x02u, 0x06u,0x00u,0x00u,0x00u,0x00u, 16u,
        0x02u,0x01u,0x06u, 0x02u,0x02u,0x01u, 0x05u,0x03u,0x01u,0x00u,0x00u,0x00u, 0x03u,0x04u,0x50u,0x00u
    };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, cfg_codec_3, sizeof(cfg_codec_3)) == 0,
          "Multi-ASE Config Codec write");
    CHECK(ctx.ascs_evt_cnt == 3u, "3 ASCS events fired for 3-ASE batch");

    /* Verify notification priority: ASE_CP MUST pop FIRST before ASE 1, 2, 3! */
    uint16_t nhdl = 0u, nlen = 0u;
    uint8_t nbuf[96];
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen) &&
          nhdl == PHON_LEA_HDL_ASCS_CP && nlen == 11u &&
          nbuf[0] == 0x01u && nbuf[1] == 3u && nbuf[3] == 0u && nbuf[6] == 0u && nbuf[9] == 0u,
          "ASE CP response popped FIRST before ASE state notifications");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen) &&
          nhdl == PHON_LEA_HDL_ASCS_SINK_ASE1 && nbuf[0] == 1u && nbuf[1] == PHON_LEA_ASE_STATE_CODEC_CFG &&
          nbuf[4] == 5u && nbuf[5] == 100u && nbuf[6] == 0u,
          "ASE 1 state CodecCfg popped 2nd (48 kHz media pref RTN=5 MaxLat=100ms)");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen) &&
          nhdl == PHON_LEA_HDL_ASCS_SINK_ASE2 && nbuf[0] == 2u && nbuf[1] == PHON_LEA_ASE_STATE_CODEC_CFG &&
          nbuf[4] == 5u && nbuf[5] == 100u && nbuf[6] == 0u,
          "ASE 2 state CodecCfg popped 3rd (48 kHz media pref RTN=5 MaxLat=100ms)");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen) &&
          nhdl == PHON_LEA_HDL_ASCS_SRC_ASE && nbuf[0] == 3u && nbuf[1] == PHON_LEA_ASE_STATE_CODEC_CFG &&
          nbuf[4] == 5u && nbuf[5] == 100u && nbuf[6] == 0u,
          "ASE 3 state CodecCfg popped 4th (32 kHz media pref RTN=5 MaxLat=100ms)");
    CHECK(!phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen),
          "Notification queue empty after drain");

    /* Config QoS for all 3 ASEs */
    const uint8_t cfg_qos_3[] = {
        0x02u, 0x03u,
        0x01u, 0x00u, 0x01u, 0x10u,0x27u,0x00u, 0x00u, 0x02u, 0x64u,0x00u, 0x02u, 0x14u,0x00u, 0x40u,0x9Cu,0x00u,
        0x02u, 0x00u, 0x02u, 0x10u,0x27u,0x00u, 0x00u, 0x02u, 0x64u,0x00u, 0x02u, 0x14u,0x00u, 0x40u,0x9Cu,0x00u,
        0x03u, 0x00u, 0x01u, 0x10u,0x27u,0x00u, 0x00u, 0x02u, 0x50u,0x00u, 0x02u, 0x14u,0x00u, 0x40u,0x9Cu,0x00u
    };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, cfg_qos_3, sizeof(cfg_qos_3)) == 0,
          "Multi-ASE Config QoS write");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* Enable ASE 1 & ASE 3 (both share cig=0, cis=1) */
    const uint8_t enable_1_3[] = {
        0x03u, 0x02u,
        0x01u, 0x04u, 0x03u,0x02u,0x02u,0x00u,
        0x03u, 0x04u, 0x03u,0x02u,0x02u,0x00u
    };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, enable_1_3, sizeof(enable_1_3)) == 0,
          "Enable ASE 1 + 3");
    CHECK(phon_lea_server_get_ase(&srv, con, 1u)->state == PHON_LEA_ASE_STATE_ENABLING, "ASE 1 Enabling");
    CHECK(phon_lea_server_get_ase(&srv, con, 3u)->state == PHON_LEA_ASE_STATE_ENABLING, "ASE 3 Enabling");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* Establish CIS (cig=0, cis=1 -> cis_hdl=0x0060): Sink ASE 1 -> STREAMING, Source ASE 3 -> ENABLING */
    phon_lea_server_on_cis_established(&srv, con, 0u, 1u, 0x0060u);
    CHECK(phon_lea_server_is_sink_ase_streaming(&srv, 1u), "Sink ASE 1 Streaming on CIS established");
    CHECK(phon_lea_server_get_ase(&srv, con, 3u)->state == PHON_LEA_ASE_STATE_ENABLING,
          "Source ASE 3 stays Enabling until Receiver Start Ready");

    uint16_t found_con = 0u;
    uint8_t found_ase = 0u;
    CHECK(phon_lea_server_find_source_ase_by_cis(&srv, 0x0060u, &found_con, &found_ase) &&
          found_con == con && found_ase == 3u,
          "find_source_ase_by_cis locates ASE 3");

    /* Receiver Start Ready on ASE 3 -> Streaming */
    const uint8_t start_ready_3[] = { 0x04u, 0x01u, 0x03u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, start_ready_3, sizeof(start_ready_3)) == 0,
          "Receiver Start Ready on Source ASE 3");
    CHECK(phon_lea_server_get_ase(&srv, con, 3u)->state == PHON_LEA_ASE_STATE_STREAMING,
          "Source ASE 3 Streaming");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* Update Metadata on ASE 1 */
    const uint8_t upd_meta[] = { 0x07u, 0x01u, 0x01u, 0x04u, 0x03u, 0x02u, 0x04u, 0x00u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, upd_meta, sizeof(upd_meta)) == 0,
          "Update Metadata on ASE 1");
    CHECK(ctx.last_ascs_evt_type == PHON_LEA_ASCS_EVT_UPDATE_META &&
          ctx.last_ascs_meta_len == 4u && ctx.last_ascs_meta[2] == 0x04u,
          "Update Metadata callback received new metadata");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* Disable ASE 1 (Sink -> QOS_CFG) & ASE 3 (Source -> DISABLING -> Receiver Stop Ready -> QOS_CFG) */
    const uint8_t disable_1_3[] = { 0x05u, 0x02u, 0x01u, 0x03u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, disable_1_3, sizeof(disable_1_3)) == 0,
          "Disable ASE 1 + 3");
    CHECK(phon_lea_server_get_ase(&srv, con, 1u)->state == PHON_LEA_ASE_STATE_QOS_CFG,
          "Sink ASE 1 -> QoS Configured on Disable");
    CHECK(phon_lea_server_get_ase(&srv, con, 3u)->state == PHON_LEA_ASE_STATE_DISABLING,
          "Source ASE 3 -> Disabling on Disable");
    const uint8_t stop_ready_3[] = { 0x06u, 0x01u, 0x03u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, stop_ready_3, sizeof(stop_ready_3)) == 0,
          "Receiver Stop Ready on Source ASE 3");
    CHECK(phon_lea_server_get_ase(&srv, con, 3u)->state == PHON_LEA_ASE_STATE_QOS_CFG,
          "Source ASE 3 -> QoS Configured on Stop Ready");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* CONV <-> MEDIA CIS reuse: ASE 1 re-enabled while CIS 0x0060 (cig=0, cis=1) is STILL established */
    const uint8_t re_enable_1[] = { 0x03u, 0x01u, 0x01u, 0x04u, 0x03u, 0x02u, 0x04u, 0x00u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, re_enable_1, sizeof(re_enable_1)) == 0,
          "Re-enable Sink ASE 1 with existing CIS");
    CHECK(phon_lea_server_get_ase(&srv, con, 1u)->state == PHON_LEA_ASE_STATE_STREAMING,
          "CONV<->MEDIA CIS reuse transitions Sink ASE 1 directly to STREAMING");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* Release ASE 1 (with cis_hdl != 0 -> RELEASING -> on_cis_disconnected -> IDLE & cig/cis=0xFF) */
    const uint8_t release_1_2[] = { 0x08u, 0x02u, 0x01u, 0x02u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, release_1_2, sizeof(release_1_2)) == 0,
          "Release ASE 1 (active CIS) and ASE 2 (no CIS)");
    CHECK(phon_lea_server_get_ase(&srv, con, 1u)->state == PHON_LEA_ASE_STATE_RELEASING,
          "ASE 1 with active CIS enters RELEASING");
    CHECK(phon_lea_server_get_ase(&srv, con, 2u)->state == PHON_LEA_ASE_STATE_IDLE &&
          phon_lea_server_get_ase(&srv, con, 2u)->cig_id == 0xFFu &&
          phon_lea_server_get_ase(&srv, con, 2u)->cis_id == 0xFFu,
          "ASE 2 without CIS transitions immediately to IDLE with cig/cis=0xFF");

    phon_lea_server_on_cis_disconnected(&srv, 0x0060u);
    CHECK(phon_lea_server_get_ase(&srv, con, 1u)->state == PHON_LEA_ASE_STATE_IDLE &&
          phon_lea_server_get_ase(&srv, con, 1u)->cig_id == 0xFFu &&
          phon_lea_server_get_ase(&srv, con, 1u)->cis_id == 0xFFu,
          "ASE 1 transitions RELEASING -> IDLE on CIS disconnect with cig/cis=0xFF");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}

    /* Fuzz / Error paths */
    const uint8_t bad_op[] = { 0x7Fu, 0x01u, 0x01u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, bad_op, sizeof(bad_op)) == 0,
          "Unsupported ASCS opcode accepted for CP error notification");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen) &&
          nhdl == PHON_LEA_HDL_ASCS_CP && nbuf[3] == PHON_LEA_ASCS_RSP_UNSUP_OPCODE,
          "Unsupported ASCS opcode responds 0x01");

    const uint8_t short_cp[] = { 0x01u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, short_cp, sizeof(short_cp)) == PHON_LEA_ATT_ERR_INVALID_LEN,
          "1-byte ASCS CP rejected with 0x0D");

    const uint8_t trunc_qos[] = { 0x02u, 0x01u, 0x01u, 0x00u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, trunc_qos, sizeof(trunc_qos)) == PHON_LEA_ATT_ERR_INVALID_LEN,
          "Truncated Config QoS rejected with 0x0D");

    const uint8_t bad_state[] = { 0x03u, 0x01u, 0x02u, 0x00u }; /* Enable ASE 2 while IDLE */
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, bad_state, sizeof(bad_state)) == 0,
          "Invalid state transition produces CP notification");
    CHECK(phon_lea_server_has_pending_notifications(&srv, con),
          "has_pending_notifications is true before pop");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen) &&
          nbuf[3] == PHON_LEA_ASCS_RSP_INVALID_STATE,
          "Invalid state transition reports 0x04");
    CHECK(!phon_lea_server_has_pending_notifications(&srv, con),
          "has_pending_notifications clears after draining queue");

    /* bind_cis_handle on Source ASE 3 prior to CIS Established (at 0x3E/0x1A CIS Request) */
    const uint8_t cfg_src3[] = {
        0x01u, 0x01u, 0x03u, 0x02u, 0x02u, 0x06u,0x00u,0x00u,0x00u,0x00u,
        16u, 2u,0x01u,0x06u, 2u,0x02u,0x01u, 5u,0x03u,0x01u,0x00u,0x00u,0x00u, 3u,0x04u,0x3Cu,0x00u
    };
    const uint8_t qos_src3[] = {
        0x02u, 0x01u, 0x03u, 0x02u, 0x09u, 0x10u,0x27u,0x00u, 0x00u, 0x02u,
        60u,0x00u, 2u, 20u,0x00u, 0x40u,0x9Cu,0x00u
    };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, cfg_src3, sizeof(cfg_src3)) == 0 &&
          phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_ASCS_CP, qos_src3, sizeof(qos_src3)) == 0 &&
          phon_lea_server_bind_cis_handle(&srv, con, 0x02u, 0x09u, 0x0065u) &&
          phon_lea_server_find_source_ase_by_cis(&srv, 0x0065u, NULL, NULL),
          "bind_cis_handle maps Source ASE 3 by (cig, cis) -> cis_hdl before CIS Est");
    CHECK(!phon_lea_server_bind_cis_handle(&srv, con, 0x02u, 0x77u, 0x0066u),
          "bind_cis_handle returns false for unmatched (cig, cis)");
    while (phon_lea_server_pop_notification(&srv, con, &nhdl, nbuf, sizeof(nbuf), &nlen)) {}
}

/* =========================================================================
 * 7. VCS, MICS, BASS, BAS, GAP, DIS, GATT, TMAS
 * ========================================================================= */

static void test_vcs_mics_bass_and_misc(void)
{
    phon_lea_server_t srv;
    test_ctx_t ctx;
    init_test_server(&srv, &ctx);
    const uint16_t con = 0x0030u;
    phon_lea_server_on_connect(&srv, con);
    enable_ccc(&srv, con, PHON_LEA_HDL_VCS_VOL_STATE_CCC);
    enable_ccc(&srv, con, PHON_LEA_HDL_MICS_MUTE_CCC);
    enable_ccc(&srv, con, PHON_LEA_HDL_BASS_RECV_STATE_CCC);
    enable_ccc(&srv, con, PHON_LEA_HDL_BAS_BATTERY_LEVEL_CCC);

    uint8_t buf[64];
    uint16_t nhdl = 0u, nlen = 0u;

    /* VCS */
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_VCS_VOL_FLAGS, 0u, buf, sizeof(buf)) == 1u &&
          buf[0] == 0x01u, "VCS Volume Flags == 0x01");
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_VCS_VOL_STATE, 0u, buf, sizeof(buf)) == 3u &&
          buf[0] == 128u && buf[1] == 0u && buf[2] == 0u, "VCS initial state (128, 0, cnt=0)");

    const uint8_t vcs_bad_cnt[] = { PHON_LEA_VCS_OP_SET_ABS_VOL, 0x55u, 200u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_bad_cnt, sizeof(vcs_bad_cnt)) == PHON_LEA_VCS_ERR_INVALID_CNT,
          "VCS change counter mismatch -> 0x80");
    const uint8_t vcs_bad_op[] = { 0x09u, 0x00u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_bad_op, sizeof(vcs_bad_op)) == PHON_LEA_VCS_ERR_UNSUP_OPCODE,
          "VCS unsupported opcode -> 0x81");

    const uint8_t vcs_abs[] = { PHON_LEA_VCS_OP_SET_ABS_VOL, 0u, 240u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_abs, sizeof(vcs_abs)) == 0, "VCS SetAbsVol 240");
    const uint8_t vcs_up[] = { PHON_LEA_VCS_OP_REL_VOL_UP, 1u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_up, sizeof(vcs_up)) == 0 &&
          ctx.last_vcs_vol == 255u && ctx.last_vcs_cnt == 2u, "VCS RelVolUp clamps to 255");
    const uint8_t vcs_dn[] = { PHON_LEA_VCS_OP_REL_VOL_DOWN, 2u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_dn, sizeof(vcs_dn)) == 0 &&
          ctx.last_vcs_vol == 239u && ctx.last_vcs_cnt == 3u, "VCS RelVolDown steps by 16");
    const uint8_t vcs_mute[] = { PHON_LEA_VCS_OP_MUTE, 3u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_mute, sizeof(vcs_mute)) == 0 &&
          ctx.last_vcs_mute == 1u && ctx.last_vcs_cnt == 4u, "VCS Mute");
    const uint8_t vcs_unmute[] = { PHON_LEA_VCS_OP_UNMUTE, 4u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_unmute, sizeof(vcs_unmute)) == 0 &&
          ctx.last_vcs_mute == 0u && ctx.last_vcs_cnt == 5u, "VCS Unmute");
    const uint8_t vcs_unm_dn[] = { PHON_LEA_VCS_OP_UNMUTE_REL_DOWN, 5u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_unm_dn, sizeof(vcs_unm_dn)) == 0 &&
          ctx.last_vcs_vol == 223u, "VCS UnmuteRelDown");
    const uint8_t vcs_unm_up[] = { PHON_LEA_VCS_OP_UNMUTE_REL_UP, 6u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_VCS_VOL_CP, vcs_unm_up, sizeof(vcs_unm_up)) == 0 &&
          ctx.last_vcs_vol == 239u, "VCS UnmuteRelUp");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, buf, sizeof(buf), &nlen) &&
          nhdl == PHON_LEA_HDL_VCS_VOL_STATE && nlen == 3u && buf[0] == 239u && buf[2] == 7u,
          "VCS notification carries latest state");

    /* MICS */
    const uint8_t mics_on[1] = {0x01u}, mics_off[1] = {0x00u}, mics_bad[1] = {0x02u};
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_MICS_MUTE, mics_bad, 1u) == PHON_LEA_MICS_ERR_OUT_OF_RANGE,
          "MICS invalid value -> 0x81");
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_MICS_MUTE, mics_on, 1u) == 0 &&
          ctx.last_mics_mute == 1u, "MICS mute 1");
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_MICS_MUTE, mics_off, 1u) == 0 &&
          ctx.last_mics_mute == 0u, "MICS mute 0");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, buf, sizeof(buf), &nlen) &&
          nhdl == PHON_LEA_HDL_MICS_MUTE && buf[0] == 0u, "MICS notification popped");

    /* BASS */
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_BASS_RECV_STATE, 0u, buf, sizeof(buf)) == 0u,
          "BASS Receive State initially empty (0 B)");
    const uint8_t scan_start[1] = { PHON_LEA_BASS_OP_SCAN_STARTED };
    const uint8_t scan_stop[1]  = { PHON_LEA_BASS_OP_SCAN_STOPPED };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_BASS_SCAN_CP, scan_start, 1u) == 0 &&
          ctx.last_bass_op == PHON_LEA_BASS_OP_SCAN_STARTED, "BASS ScanStarted");
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_BASS_SCAN_CP, scan_stop, 1u) == 0 &&
          ctx.last_bass_op == PHON_LEA_BASS_OP_SCAN_STOPPED, "BASS ScanStopped");

    const uint8_t add_src[] = {
        PHON_LEA_BASS_OP_ADD_SOURCE,
        0x01u, 0xAAu,0xBBu,0xCCu,0xDDu,0xEEu,0xFFu, 0x02u,
        0x33u,0x22u,0x11u, /* broadcast_id = 0x112233 */
        0x02u, 0x50u,0x00u,
        0x01u, /* 1 subgroup */
        0x03u,0x00u,0x00u,0x00u, 0x00u /* bis_sync=0x03, meta_len=0 */
    };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_BASS_SCAN_CP, add_src, sizeof(add_src)) == 0 &&
          ctx.last_bass_evt.broadcast_id == 0x112233u, "BASS AddSource");
    phon_lea_server_set_bass_state(&srv, 0x02u, 0x02u, 0x00000003u);
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, buf, sizeof(buf), &nlen) &&
          nhdl == PHON_LEA_HDL_BASS_RECV_STATE && nlen == 20u &&
          buf[0] == 1u && buf[12] == 0x02u && buf[13] == 0x02u &&
          phon_le32_read(&buf[15]) == 0x00000003u,
          "BASS Receive State notification carries PA/BIG/BIS sync");

    const uint8_t mod_src[] = {
        PHON_LEA_BASS_OP_MODIFY_SOURCE, 0x01u, 0x00u, 0x00u,0x00u,
        0x01u, 0x00u,0x00u,0x00u,0x00u, 0x00u
    };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_BASS_SCAN_CP, mod_src, sizeof(mod_src)) == 0,
          "BASS ModifySource");
    const uint8_t set_code[18] = { PHON_LEA_BASS_OP_SET_BCAST_CODE, 0x01u, 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16 };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_BASS_SCAN_CP, set_code, sizeof(set_code)) == 0 &&
          ctx.last_bass_evt.broadcast_code[15] == 16u, "BASS SetBroadcastCode");
    const uint8_t rm_src[2] = { PHON_LEA_BASS_OP_REMOVE_SOURCE, 0x01u };
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_BASS_SCAN_CP, rm_src, sizeof(rm_src)) == 0,
          "BASS RemoveSource");
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, buf, sizeof(buf), &nlen) &&
          nhdl == PHON_LEA_HDL_BASS_RECV_STATE && nlen == 0u,
          "BASS RemoveSource emits empty 0-byte Receive State notification");

    /* BAS 1% dedup + clamp + notify */
    phon_lea_server_set_battery(&srv, con, 100u); /* same as initial 100% -> dedup */
    CHECK(!phon_lea_server_pop_notification(&srv, con, &nhdl, buf, sizeof(buf), &nlen), "BAS dedup unchanged");
    phon_lea_server_set_battery(&srv, con, 73u);
    CHECK(phon_lea_server_pop_notification(&srv, con, &nhdl, buf, sizeof(buf), &nlen) &&
          nhdl == PHON_LEA_HDL_BAS_BATTERY_LEVEL && buf[0] == 73u, "BAS 1% notify");

    /* GAP / DIS / GATT / TMAS */
    phon_lea_server_set_fw_version(&srv, "1.2.3");
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_DIS_FW_REV, 0u, buf, sizeof(buf)) == 5u &&
          memcmp(buf, "1.2.3", 5u) == 0, "DIS FW revision");
    phon_lea_server_set_pnp_id(&srv, true, 0x01u, 0x004Cu, 0x200Au, 0x0100u);
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_DIS_PNP_ID, 0u, buf, sizeof(buf)) == 7u &&
          buf[0] == 0x01u && phon_le16_read(&buf[1]) == 0x004Cu &&
          phon_le16_read(&buf[3]) == 0x200Au && phon_le16_read(&buf[5]) == 0x0100u,
          "DIS PnP ID override applied (7B LE)");
    phon_lea_server_set_pnp_id(&srv, false, 0u, 0u, 0u, 0u);
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_DIS_PNP_ID, 0u, buf, sizeof(buf)) == 7u &&
          buf[0] == 0x01u && phon_le16_read(&buf[1]) == 0x00E0u &&
          phon_le16_read(&buf[3]) == 0x0040u && phon_le16_read(&buf[5]) == 0x0001u,
          "DIS PnP ID reset restores default 0x00E0:0x0040");
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_TMAS_ROLE, 0u, buf, sizeof(buf)) == 2u &&
          phon_le16_read(buf) == 0x002Au, "TMAP Role == 0x002A");
    CHECK(phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_GAP_APPEARANCE, 0u, buf, sizeof(buf)) == 2u &&
          phon_le16_read(buf) == 0x0942u, "GAP Appearance == 0x0942");
    const uint8_t csf[1] = {0x07u};
    CHECK(phon_lea_server_att_write(&srv, con, PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT, csf, 1u) == 0 &&
          phon_lea_server_att_read(&srv, con, PHON_LEA_HDL_GATT_CLIENT_SUP_FEAT, 0u, buf, sizeof(buf)) == 1u &&
          buf[0] == 0x07u, "GATT ClientSupFeat roundtrip");
}

int main(void)
{
    test_att_db_layout_and_handles();
    test_csis_crypto_and_server_sirk_lock();
    test_ext_adv_builder();
    test_base_parser();
    test_pacs_reads_and_notifications();
    test_ascs_full_lifecycle_and_cis_reuse();
    test_vcs_mics_bass_and_misc();

    printf("test_open_le_audio_profile: %s (%d failures)\n",
           g_failures == 0 ? "PASS" : "FAIL", g_failures);
    return g_failures == 0 ? 0 : 1;
}
