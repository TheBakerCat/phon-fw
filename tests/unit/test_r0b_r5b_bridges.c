/*
 * Unit Test Suite: R0b Open Utility & R5b SHA-256/HMAC Bridge Verification
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/r0b_compat.h"
#include "phon/util/crypto.h"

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

static void test_ascii_and_hash(void)
{
    CHECK_TRUE(phon_r0b_djb_hash("", 0) == 5381u, "JBHash empty == 5381");
    CHECK_TRUE(phon_r0b_djb_hash("EQ0", 3) == 193454859u, "JBHash EQ0 matches DJB2");

    CHECK_TRUE(phon_r0b_ascii_strcmp("stream.bin", "stream.bin", 16u) == 0u, "StrCmp exact");
    CHECK_TRUE(phon_r0b_ascii_strcmp("file_01.txt", "file_??.txt", 16u) == 0u, "StrCmp '?' wildcard");
    CHECK_TRUE(phon_r0b_ascii_strcmp("abcXef", "abc*ef", 16u) == 0u, "StrCmp '*' wildcard");
    CHECK_TRUE(phon_r0b_ascii_strcmp("abc1", "abc2", 16u) == 4u, "StrCmp 1-based mismatch idx");
    CHECK_TRUE(phon_r0b_ascii_strcmp("ab", "abcd", 16u) == 3u, "StrCmp early NUL mismatch");

    CHECK_TRUE(phon_r0b_ascii_strcmp_nocase("HeLLo?", "hello!", 8) == 0, "StrCmpNoCase '?'");
    CHECK_TRUE(phon_r0b_ascii_strcmp_nocase_all("HeLLo?", "hello!", 8) == 6, "StrCmpNoCaseAll no wildcard");
    CHECK_TRUE(phon_r0b_ascii_strcmp_nocase_all("PhonFW", "phonfw", 10) == 0, "StrCmpNoCaseAll exact");

    uint32_t v = 999u;
    CHECK_TRUE(phon_r0b_ascii_str_to_int("00425", &v, 5u) == 0u && v == 425u, "StrToInt valid");
    CHECK_TRUE(phon_r0b_ascii_str_to_int("12x45", &v, 5u) == 2u, "StrToInt non-digit index");

    char num_buf[16];
    memset(num_buf, 0x55, sizeof(num_buf));
    phon_r0b_ascii_int_to_str(num_buf, 42u, 4u, sizeof(num_buf));
    CHECK_TRUE(strcmp(num_buf, "0042") == 0, "IntToStr zero padded");
    phon_r0b_ascii_int_to_str(num_buf, 12345u, 0u, sizeof(num_buf));
    CHECK_TRUE(strcmp(num_buf, "12345") == 0, "IntToStr auto width");

    CHECK_TRUE(phon_r0b_ascii_str_to_hex("0x1A2b") == 0x1A2Bu, "StrToHex lower/upper");
    CHECK_TRUE(phon_r0b_ascii_str_to_hex("1234") == 0u, "StrToHex requires 0x prefix");

    char case_buf[] = "AbCd12!";
    phon_r0b_ascii_to_lower(case_buf, sizeof(case_buf));
    CHECK_TRUE(strcmp(case_buf, "abcd12!") == 0, "ToLower");
    phon_r0b_ascii_to_upper(case_buf, sizeof(case_buf));
    CHECK_TRUE(strcmp(case_buf, "ABCD12!") == 0, "ToUpper");

    CHECK_TRUE(phon_r0b_ascii_strlen("hello", 32u) == 5u, "StrLen normal");
    CHECK_TRUE(phon_r0b_ascii_strlen("hello", 3u) == 3u, "StrLen bounded");
    const uint8_t utf16[8] = { 'A', 0, 'B', 0, 0, 0, 'C', 0 };
    CHECK_TRUE(phon_r0b_ascii_wstrlen(utf16, sizeof(utf16)) == 4u, "WStrLen UTF-16LE");
}

static void test_fast_math_and_gain_mix(void)
{
    CHECK_TRUE(fabsf(phon_r0b_db_to_mag(0.0f) - 1.0f) < 1e-6f, "0 dB == 1.0");
    CHECK_TRUE(fabsf(phon_r0b_db_to_mag(20.0f) - 10.0f) < 1e-5f, "+20 dB == 10.0");
    CHECK_TRUE(fabsf(phon_r0b_db_to_mag(-6.0205999f) - 0.5f) < 1e-4f, "-6.02 dB == 0.5");
    CHECK_TRUE(phon_r0b_db_to_mag(900.0f) == phon_r0b_db_to_mag(400.0f), "dB_Convert_Mag upper clamp");
    CHECK_TRUE(phon_r0b_db_to_mag(-900.0f) == phon_r0b_db_to_mag(-400.0f), "dB_Convert_Mag lower clamp");

    CHECK_TRUE(fabsf(phon_r0b_log10f(1.0f)) < 1e-6f, "log10(1) == 0");
    CHECK_TRUE(fabsf(phon_r0b_log10f(1000.0f) - 3.0f) < 1e-5f, "log10(1000) == 3");
    CHECK_TRUE(isfinite(phon_r0b_log10f(0.0f)) && phon_r0b_log10f(-5.0f) < -18.0f, "log10(<=0) clamped cleanly");

    /* Interleaved stereo 16-bit (in_inc=2, out_inc=2) with clamp */
    const int16_t in16[6] = { 1000, -2000, 20000, -25000, 0, 123 };
    int16_t out16[6] = {0};
    phon_r0b_gain_process_16(in16, out16, 2.0f, 2, 2, 2, 3);
    CHECK_TRUE(out16[0] == 2000 && out16[1] == -4000 &&
               out16[2] == 32767 && out16[3] == -32768 && out16[5] == 246,
               "GainProcess_16Bit interleaved + clamp");

    /* Planar split gain 32-bit (in_inc=1, out_inc=1) */
    const int32_t in32[4] = { 100000, 200000, -100000, -200000 };
    int32_t out32[4] = {0};
    const float gains[2] = { 0.5f, -1.5f };
    phon_r0b_split_gain_process_32(in32, out32, gains, 2, 1, 1, 2);
    CHECK_TRUE(out32[0] == 50000 && out32[1] == 100000 &&
               out32[2] == 150000 && out32[3] == 300000,
               "SplitGainProcess_32Bit planar");
}

static void test_cbuf_lifecycle_and_wrap(void)
{
    uint8_t backing[16];
    phon_r0b_cbuf_t cb;
    phon_r0b_cbuf_init(&cb, backing, sizeof(backing));
    CHECK_TRUE(phon_r0b_cbuf_is_write_able(&cb, 16u) == 16u, "cbuf writable full");
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 0u, "cbuf empty");

    const uint8_t a[10] = { 0,1,2,3,4,5,6,7,8,9 };
    CHECK_TRUE(phon_r0b_cbuf_write_locked(&cb, a, 10u) == 10u, "write 10");
    uint8_t tmp[12] = {0};
    CHECK_TRUE(phon_r0b_cbuf_read_locked(&cb, tmp, 6u) == 6u, "read 6");
    CHECK_TRUE(memcmp(tmp, a, 6u) == 0, "read 6 content");

    /* Write 10 more -> wraps past end(16) cleanly */
    const uint8_t b[10] = { 10,11,12,13,14,15,16,17,18,19 };
    CHECK_TRUE(phon_r0b_cbuf_write_locked(&cb, b, 10u) == 10u, "wrap write 10");
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 14u, "14 bytes queued");

    /* Peek/alloc_len across wrap + goback */
    uint8_t peek[12] = {0};
    CHECK_TRUE(phon_r0b_cbuf_read_alloc_len_locked(&cb, peek, 12u) == 12u, "read_alloc_len across wrap");
    CHECK_TRUE(peek[0] == 6 && peek[3] == 9 && peek[4] == 10 && peek[11] == 17, "wrap peek content");
    phon_r0b_cbuf_read_alloc_len_updata_locked(&cb, 12u);
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 2u, "2 bytes left after updata");
    CHECK_TRUE(phon_r0b_cbuf_read_goback_locked(&cb, 4u) == 4u, "goback across wrap");
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 6u, "6 bytes after goback");
    CHECK_TRUE(phon_r0b_cbuf_read_locked(&cb, tmp, 6u) == 6u &&
               tmp[0] == 14 && tmp[5] == 19, "read after goback");

    /* Prewrite commit & discard */
    const uint8_t p1[5] = { 0xA1, 0xA2, 0xA3, 0xA4, 0xA5 };
    CHECK_TRUE(phon_r0b_cbuf_prewrite_locked(&cb, p1, 5u) == 5u, "prewrite 5");
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 0u, "prewrite invisible before commit");
    phon_r0b_cbuf_discard_prewrite_locked(&cb);
    CHECK_TRUE(phon_r0b_cbuf_prewrite_locked(&cb, p1, 5u) == 5u, "prewrite 5 retry");
    phon_r0b_cbuf_updata_prewrite_locked(&cb);
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 5u, "prewrite committed");

    /* Alloc write/read single contiguous span */
    uint32_t wlen = 0u;
    uint8_t *wp = (uint8_t *)phon_r0b_cbuf_write_alloc_locked(&cb, &wlen);
    CHECK_TRUE(wp != NULL && wlen > 0u, "write_alloc non-empty");
    wp[0] = 0xEEu;
    phon_r0b_cbuf_write_updata_locked(&cb, 1u);
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 6u, "write_updata 1");
    CHECK_TRUE(phon_r0b_cbuf_get_readptr_locked(&cb) != NULL &&
               phon_r0b_cbuf_get_writeptr_locked(&cb) != NULL, "read/write ptr getters");

    /* Rewrite existing queued slot & clear */
    void *rp0 = phon_r0b_cbuf_get_readptr_locked(&cb);
    const uint8_t patch[2] = { 0x5A, 0x6B };
    CHECK_TRUE(phon_r0b_cbuf_rewrite_locked(&cb, rp0, patch, 2u) == 2u, "rewrite 2");
    CHECK_TRUE(phon_r0b_cbuf_read_locked(&cb, tmp, 6u) == 6u && tmp[0] == 0x5A && tmp[5] == 0xEEu,
               "read patched + write_alloc byte");
    phon_r0b_cbuf_clear_locked(&cb);
    CHECK_TRUE(phon_r0b_cbuf_get_data_size(&cb) == 0u, "cbuf_clear");
}

static void test_r5b_sha_hmac_abi_invariants(void)
{
    CHECK_TRUE(sizeof(phon_crypto_sha256_ctx_t) <= 300u,
               "phon_crypto_sha256_ctx_t fits SDK 300 B Sha256Context");

    /* RFC 4231 Test Case 1 HMAC-SHA-256 */
    const uint8_t key[20] = {
        0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,
        0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b
    };
    const uint8_t msg[8] = { 'H','i',' ','T','h','e','r','e' };
    const uint8_t exp_hmac[32] = {
        0xb0,0x34,0x4c,0x61,0xd8,0xdb,0x38,0x53,0x5c,0xa8,0xaf,0xce,0xaf,0x0b,0xf1,0x2b,
        0x88,0x1d,0xc2,0x00,0xc9,0x83,0x3d,0xa7,0x26,0xe9,0x37,0x6c,0x2e,0x32,0xcf,0xf7
    };
    uint8_t mac[32] = {0};
    phon_hmac_sha256(key, sizeof(key), msg, sizeof(msg), mac);
    CHECK_TRUE(memcmp(mac, exp_hmac, 32u) == 0, "RFC 4231 HMAC-SHA-256 vector");
}

int main(void)
{
    test_ascii_and_hash();
    test_fast_math_and_gain_mix();
    test_cbuf_lifecycle_and_wrap();
    test_r5b_sha_hmac_abi_invariants();
    if (g_failures == 0) {
        printf("[PASS] test_r0b_r5b_bridges\n");
        return 0;
    }
    fprintf(stderr, "[FAIL] test_r0b_r5b_bridges: %d failure(s)\n", g_failures);
    return 1;
}
