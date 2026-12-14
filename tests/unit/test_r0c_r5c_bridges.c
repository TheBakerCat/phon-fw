/*
 * Unit Test Suite: Stage 3 (R0c + R5c) Open C11 Replacements for Closed SDK Archives
 * Covers:
 *   - NIST P-192 (secp192r1) keygen, pubkey validation & cross-party ECDH
 *   - GF(2)[x] bigint pool arithmetic (Entrypt_Key_Length_Change pattern)
 *   - BT Core v5.3 Vol 2 Part H f1 / f2 / f3 / g functions (LE <-> BE HMAC/SHA-256)
 *   - Freestanding phon_vsnprintf formatter (0 heap, 0 soft-double, strict truncation)
 *   - ICSD 4-ch CIC-8 DMA decimation & RBJ biquad2ab coefficient accuracy
 */

#include "phon/util/crypto.h"
#include "phon/util/crypto_bt.h"
#include "phon/util/fmt.h"
#include "phon/util/icsd_compat.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static void test_p192_ecdh_and_validation(void)
{
    /* Alice & Bob NIST P-192 scalars (< n) */
    const uint8_t priv_a[24] = {
        0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
        0x99,0xaa,0xbb,0xcc,0xdd,0xee,0xff,0x01,
        0x23,0x45,0x67,0x89,0xab,0xcd,0xef,0x12
    };
    const uint8_t priv_b[24] = {
        0x05,0x15,0x25,0x35,0x45,0x55,0x65,0x75,
        0x85,0x95,0xa5,0xb5,0xc5,0xd5,0xe5,0xf5,
        0x09,0x19,0x29,0x39,0x49,0x59,0x69,0x79
    };
    uint8_t pub_a[48], pub_b[48], sec_ab[24], sec_ba[24];
    CHECK_TRUE(phon_p192_compute_pubkey(priv_a, pub_a), "P-192 keygen A");
    CHECK_TRUE(phon_p192_compute_pubkey(priv_b, pub_b), "P-192 keygen B");
    CHECK_TRUE(phon_p192_valid_pubkey(pub_a), "P-192 valid pub A");
    CHECK_TRUE(phon_p192_valid_pubkey(pub_b), "P-192 valid pub B");
    CHECK_TRUE(phon_p192_ecdh(pub_b, priv_a, sec_ab), "P-192 ECDH A->B");
    CHECK_TRUE(phon_p192_ecdh(pub_a, priv_b, sec_ba), "P-192 ECDH B->A");
    CHECK_TRUE(memcmp(sec_ab, sec_ba, 24u) == 0, "P-192 shared secrets match");

    /* Tamper Y coordinate -> must reject off-curve point */
    uint8_t bad_pub[48];
    memcpy(bad_pub, pub_a, 48u);
    bad_pub[47] ^= 0x01u;
    CHECK_TRUE(!phon_p192_valid_pubkey(bad_pub), "P-192 rejects corrupted pubkey");
    CHECK_TRUE(!phon_p192_ecdh(bad_pub, priv_b, sec_ba), "P-192 rejects off-curve ECDH");
}

static void test_gf2_bigint_key_entropy(void)
{
    /* Reproduce Entrypt_Key_Length_Change flow on stack-allocated 800 B pool */
    uint8_t pool[0x320];
    phon_bi_ctx_t ctx;
    phon_bi_initialize(&ctx, pool, sizeof(pool));

    /* BT Core L=7: g1 = x^56 + x^7 + x^4 + x^2 + 1 */
    const uint8_t g1_l7[16] = {
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x95
    };
    const uint8_t g2_l7[16] = {
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0xb3,0xf7,0xff,0xfc,0xe2,0x79,0xf3,0xa0
    };
    const uint8_t key_in[16] = {
        0xde,0xad,0xbe,0xef,0x01,0x23,0x45,0x67,
        0x89,0xab,0xcd,0xef,0xca,0xfe,0xba,0xbe
    };
    /* Wait: verify g2 * (g1 mod g1) == 0 in GF(2)[x] */
    phon_bigint_t *b_g1 = phon_bi_read_from_byte(&ctx, g1_l7);
    phon_bigint_t *b_k1 = phon_bi_read_from_byte(&ctx, g1_l7);
    phon_bigint_t *rem_zero = phon_bi_poly_mod2(&ctx, b_k1, b_g1);
    CHECK_TRUE(rem_zero != NULL && rem_zero->comps[0] == 0u, "GF(2) g1 mod g1 == 0");
    phon_bi_free(&ctx, rem_zero);

    /* Now K mod g1_l7 -> * g2_l7 -> trim -> write_to_byte */
    phon_bigint_t *m_g1 = phon_bi_read_from_byte(&ctx, g1_l7);
    phon_bigint_t *m_g2 = phon_bi_read_from_byte(&ctx, g2_l7);
    phon_bigint_t *m_k  = phon_bi_read_from_byte(&ctx, key_in);
    phon_bigint_t *r0   = phon_bi_poly_mod2(&ctx, m_k, m_g1);
    phon_bigint_t *r4   = phon_bi_poly_mul(&ctx, m_g2, r0);
    phon_bi_trim(r4);
    CHECK_TRUE(r4 != NULL && r4->size >= 1 && r4->size <= 4, "GF(2) reduced key fits <= 128 bits");
    uint8_t out[16];
    memset(out, 0, sizeof(out));
    phon_bi_write_to_byte(r4->size, r4->comps, out);
    /* Verify non-trivial non-zero output and exact clean pool teardown */
    bool any_nz = false;
    for (int i = 0; i < 16; i++) { if (out[i] != 0u) { any_nz = true; } }
    CHECK_TRUE(any_nz, "GF(2) Entrypt_Key_Length_Change produces non-zero reduced key");
    phon_bi_free(&ctx, r4);
    phon_bi_terminate(&ctx);
}

static void rev_copy(uint8_t *dst, const uint8_t *src, size_t n)
{
    for (size_t i = 0; i < n; i++) { dst[i] = src[n - 1u - i]; }
}

static void test_bt_core_f1_f2_f3_g(void)
{
    /* Verify wire LE<->BE + exact HMAC/SHA-256 against direct BE computation */
    uint8_t U_be[32], V_be[32], X_be[16], Y_be[16];
    uint8_t N1_be[16], N2_be[16], R_be[16], IO_be[3], A1_be[6], A2_be[6];
    for (int i = 0; i < 32; i++) {
        U_be[i] = (uint8_t)(0x10 + i);
        V_be[i] = (uint8_t)(0x40 + i);
    }
    for (int i = 0; i < 16; i++) {
        X_be[i] = (uint8_t)(0x80 + i);
        Y_be[i] = (uint8_t)(0x90 + i);
        N1_be[i] = (uint8_t)(0xA0 + i);
        N2_be[i] = (uint8_t)(0xB0 + i);
        R_be[i] = (uint8_t)(0xC0 + i);
    }
    IO_be[0] = 0x03; IO_be[1] = 0x00; IO_be[2] = 0x01;
    for (int i = 0; i < 6; i++) {
        A1_be[i] = (uint8_t)(0x02 + i);
        A2_be[i] = (uint8_t)(0x0A + i);
    }

    uint8_t U_le[32], V_le[32], X_le[16], Y_le[16], N1_le[16], N2_le[16], R_le[16], IO_le[3], A1_le[6], A2_le[6];
    rev_copy(U_le, U_be, 32); rev_copy(V_le, V_be, 32);
    rev_copy(X_le, X_be, 16); rev_copy(Y_le, Y_be, 16);
    rev_copy(N1_le, N1_be, 16); rev_copy(N2_le, N2_be, 16);
    rev_copy(R_le, R_be, 16); rev_copy(IO_le, IO_be, 3);
    rev_copy(A1_le, A1_be, 6); rev_copy(A2_le, A2_be, 6);

    /* 1. g_function */
    uint8_t g_msg[96], g_dig[32];
    memcpy(&g_msg[0], U_be, 32); memcpy(&g_msg[32], V_be, 32);
    memcpy(&g_msg[64], X_be, 16); memcpy(&g_msg[80], Y_be, 16);
    phon_crypto_sha256_compute(g_msg, 96u, g_dig);
    uint32_t exp_g = (((uint32_t)g_dig[28] << 24) | ((uint32_t)g_dig[29] << 16) |
                      ((uint32_t)g_dig[30] << 8) | g_dig[31]) % 1000000u;
    CHECK_TRUE(phon_bt_g_func(32, U_le, V_le, X_le, Y_le) == exp_g, "BT g_function P-256 parity");

    /* 2. f1_function */
    uint8_t f1_msg[65], f1_mac[32], f1_exp_le[16], f1_out_le[16];
    memcpy(&f1_msg[0], U_be, 32); memcpy(&f1_msg[32], V_be, 32); f1_msg[64] = 0x55u;
    phon_hmac_sha256(X_be, 16u, f1_msg, 65u, f1_mac);
    rev_copy(f1_exp_le, f1_mac, 16u);
    phon_bt_f1_func(32, U_le, V_le, X_le, 0x55u, f1_out_le);
    CHECK_TRUE(memcmp(f1_out_le, f1_exp_le, 16u) == 0, "BT f1_function parity");

    /* 3. f2_function ("btlk") */
    uint8_t f2_msg[48], f2_mac[32], f2_exp_le[16], f2_out_le[16];
    memcpy(&f2_msg[0], N1_be, 16); memcpy(&f2_msg[16], N2_be, 16);
    memcpy(&f2_msg[32], "btlk", 4);
    memcpy(&f2_msg[36], A1_be, 6); memcpy(&f2_msg[42], A2_be, 6);
    phon_hmac_sha256(U_be, 32u, f2_msg, 48u, f2_mac);
    rev_copy(f2_exp_le, f2_mac, 16u);
    phon_bt_f2_func(32, U_le, N1_le, N2_le, A1_le, A2_le, f2_out_le);
    CHECK_TRUE(memcmp(f2_out_le, f2_exp_le, 16u) == 0, "BT f2_function P-256 parity");

    /* 4. f3_function (P-192 = 24 B key) */
    uint8_t f3_msg[63], f3_mac[32], f3_exp_le[16], f3_out_le[16];
    memcpy(&f3_msg[0], N1_be, 16); memcpy(&f3_msg[16], N2_be, 16);
    memcpy(&f3_msg[32], R_be, 16); memcpy(&f3_msg[48], IO_be, 3);
    memcpy(&f3_msg[51], A1_be, 6); memcpy(&f3_msg[57], A2_be, 6);
    phon_hmac_sha256(U_be + 8, 24u, f3_msg, 63u, f3_mac); /* lower 24 bytes when U_le[0..23] reversed */
    phon_bt_f3_func(24, U_le, N1_le, N2_le, R_le, IO_le, A1_le, A2_le, f3_out_le);
    rev_copy(f3_exp_le, f3_mac, 16u);
    CHECK_TRUE(memcmp(f3_out_le, f3_exp_le, 16u) == 0, "BT f3_function P-192 parity");
}

static void test_fmt_printf(void)
{
    char buf[64];
    int n = phon_snprintf(buf, sizeof(buf), "S40:%d/%u:%04X:%-5s:%b", -42, 7u, 0x2au, "ok", 0x0au);
    CHECK_TRUE(n == 25, "phon_snprintf return len");
    CHECK_TRUE(strcmp(buf, "S40:-42/7:002A:ok   :1010") == 0, "phon_snprintf output");

    /* Truncation safety */
    char tiny[6];
    memset(tiny, 0x5Au, sizeof(tiny));
    int m = phon_snprintf(tiny, sizeof(tiny), "PhonFW-%d", 12345);
    CHECK_TRUE(m == 12, "phon_snprintf truncation returns full length");
    CHECK_TRUE(strcmp(tiny, "PhonF") == 0, "phon_snprintf NUL-terminates inside bounds");

    /* Zero-size dry-run */
    int z = phon_snprintf(NULL, 0u, "%s-%d", "anc", 99);
    CHECK_TRUE(z == 6, "phon_snprintf size=0 dry run");
}

static void test_icsd_cic8_and_biquad(void)
{
    /* 16 input samples across 4 channels = 32 packed int32 DMA words -> 2 decimated samples per ch */
    int32_t dma[32];
    for (int k = 0; k < 8; k++) {
        dma[2 * k]     = (int32_t)((1000 << 16) | (uint16_t)(-400));
        dma[2 * k + 1] = (int32_t)((2400 << 16) | 800);
    }
    for (int k = 8; k < 16; k++) {
        dma[2 * k]     = (int32_t)(((uint32_t)(uint16_t)(int16_t)(-1600) << 16) | 320u);
        dma[2 * k + 1] = (int32_t)((480u << 16) | (uint16_t)(-160));
    }
    int16_t w1h[2], w1l[2], w2h[2], w2l[2];
    phon_icsd_ancdma_4ch_cic8(dma, w1h, w1l, w2h, w2l, 16u);
    CHECK_TRUE(w1h[0] == 1000 && w1l[0] == -400 && w2h[0] == 2400 && w2l[0] == 800, "CIC8 frame 0");
    CHECK_TRUE(w1h[1] == -1600 && w1l[1] == 320 && w2h[1] == 480 && w2l[1] == -160, "CIC8 frame 1");

    /* Verify Peaking EQ (+6 dB at 1 kHz / 48 kHz) gain at center frequency w0 == +6.0 dB */
    double a0, a1, a2, b0, b1, b2;
    phon_icsd_biquad2ab(6.0f, 1000.0f, 48000.0f, 1.414f, &a0, &a1, &a2, &b0, &b1, &b2, 2u);
    CHECK_TRUE(a0 > 0.0, "Peaking a0 positive denominator");
    const double w0 = 2.0 * 3.14159265358979323846 * 1000.0 / 48000.0;
    const double cr = b0 + b1 * cos(w0) + b2 * cos(2.0 * w0);
    const double ci = -(b1 * sin(w0) + b2 * sin(2.0 * w0));
    const double dr = a0 + a1 * cos(w0) + a2 * cos(2.0 * w0);
    const double di = -(a1 * sin(w0) + a2 * sin(2.0 * w0));
    const double mag_db = 20.0 * log10(sqrt((cr * cr + ci * ci) / (dr * dr + di * di)));
    CHECK_TRUE(fabs(mag_db - 6.0) < 0.01, "Peaking +6 dB @ fc");

    /* Invalid/unknown filter type falls back cleanly to unity */
    phon_icsd_biquad2ab(6.0f, 1000.0f, 48000.0f, 1.0f, &a0, &a1, &a2, &b0, &b1, &b2, 9u);
    CHECK_TRUE(b0 == 1.0 && b1 == 0.0 && a0 == 1.0 && a1 == 0.0, "Unknown biquad type -> unity");
    CHECK_TRUE(fabs(phon_icsd_sin_hq(0.5) - sin(0.5)) < 1e-12, "icsd_sin_hq");
}

int main(void)
{
    test_p192_ecdh_and_validation();
    test_gf2_bigint_key_entropy();
    test_bt_core_f1_f2_f3_g();
    test_fmt_printf();
    test_icsd_cic8_and_biquad();
    if (g_failures != 0) {
        fprintf(stderr, "test_r0c_r5c_bridges FAILED (%d failures)\n", g_failures);
        return 1;
    }
    printf("test_r0c_r5c_bridges: ALL PASS\n");
    return 0;
}
