/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Host Unit & Integration Test Suite: Bluetooth Stack, GATT v1 Protocol,
 * 1% Battery Telemetry, 64-Band Float PEQ Batching, LDAC/CIS/Auracast, & OTA
 *
 * Build & Run (Standalone or Unified CTest):
 *   clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *         -DS40_HOST_TEST=1 -Iinclude src/bt_and_gatt/<all>.c tests/test_gatt_proto.c
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_gatt_proto.h"

#if defined(__has_include)
#if __has_include("s40/s40_board.h")
#include "s40/s40_board.h"
#define TEST_HAS_BOARD_H 1
#endif
#if __has_include("s40/s40_ota_rescue.h")
#include "s40/s40_ota_rescue.h"
#define TEST_HAS_OTA_H 1
#endif
#if __has_include("s40/s40_audio_eq.h")
#include "s40/s40_audio_eq.h"
#define TEST_HAS_AUDIO_EQ_H 1
#endif
#if __has_include("s40/s40_imu_p11.h")
#include "s40/s40_imu_p11.h"
#define TEST_HAS_IMU_H 1
#endif
#endif

#ifdef S40_TEST_SINGLE_TU
#include "../src/bt_and_gatt/s40_battery.c"
#include "../src/bt_and_gatt/s40_bt_manager.c"
#include "../src/bt_and_gatt/s40_gatt_server.c"
#include "../src/bt_and_gatt/s40_le_audio_auracast.c"
#endif

#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ==========================================================================
 * 1. Self-Contained CRC16-XMODEM & SHA-256 (for End-to-End GATT OTA Test)
 * ========================================================================== */
static uint16_t test_crc16_xmodem(const uint8_t *data, size_t len)
{
    uint16_t crc = 0x0000U;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (unsigned b = 0U; b < 8U; b++) {
            crc = ((crc & 0x8000U) != 0U)
                  ? (uint16_t)(((uint32_t)crc << 1U) ^ 0x1021U)
                  : (uint16_t)((uint32_t)crc << 1U);
        }
    }
    return crc;
}

static void test_sha256(const uint8_t *msg, size_t len, uint8_t out[32])
{
    static const uint32_t k[64] = {
        0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U,
        0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
        0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
        0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
        0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
        0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
        0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
        0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
        0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
        0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
        0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U,
        0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
        0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U,
        0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
        0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
        0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
    };
    uint32_t h[8] = {
        0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
        0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U
    };

    size_t padded_len = ((len + 9U + 63U) / 64U) * 64U;
    uint8_t *buf = (uint8_t *)calloc(padded_len, 1U);
    if (buf == NULL) {
        abort();
    }
    if (len > 0U) {
        memcpy(buf, msg, len);
    }
    buf[len] = 0x80U;
    uint64_t bits = (uint64_t)len * 8ULL;
    for (unsigned i = 0U; i < 8U; i++) {
        buf[padded_len - 1U - i] = (uint8_t)((bits >> (i * 8U)) & 0xFFULL);
    }

    for (size_t off = 0U; off < padded_len; off += 64U) {
        uint32_t w[64];
        for (unsigned i = 0U; i < 16U; i++) {
            const uint8_t *blk = &buf[off + i * 4U];
            w[i] = ((uint32_t)blk[0] << 24U) | ((uint32_t)blk[1] << 16U) |
                   ((uint32_t)blk[2] << 8U)  | ((uint32_t)blk[3]);
        }
        for (unsigned i = 16U; i < 64U; i++) {
            uint32_t s0 = ((w[i - 15U] >> 7U) | (w[i - 15U] << 25U)) ^
                          ((w[i - 15U] >> 18U) | (w[i - 15U] << 14U)) ^
                          (w[i - 15U] >> 3U);
            uint32_t s1 = ((w[i - 2U] >> 17U) | (w[i - 2U] << 15U)) ^
                          ((w[i - 2U] >> 19U) | (w[i - 2U] << 13U)) ^
                          (w[i - 2U] >> 10U);
            w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3];
        uint32_t e = h[4], f = h[5], g = h[6], hh = h[7];
        for (unsigned i = 0U; i < 64U; i++) {
            uint32_t S1 = ((e >> 6U) | (e << 26U)) ^ ((e >> 11U) | (e << 21U)) ^
                          ((e >> 25U) | (e << 7U));
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t t1 = hh + S1 + ch + k[i] + w[i];
            uint32_t S0 = ((a >> 2U) | (a << 30U)) ^ ((a >> 13U) | (a << 19U)) ^
                          ((a >> 22U) | (a << 10U));
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }

    for (unsigned i = 0U; i < 8U; i++) {
        out[i * 4U + 0U] = (uint8_t)((h[i] >> 24U) & 0xFFU);
        out[i * 4U + 1U] = (uint8_t)((h[i] >> 16U) & 0xFFU);
        out[i * 4U + 2U] = (uint8_t)((h[i] >> 8U) & 0xFFU);
        out[i * 4U + 3U] = (uint8_t)(h[i] & 0xFFU);
    }
    free(buf);
}

/* ==========================================================================
 * 2. Weak Mock Stubs for Sibling Subsystems (Standalone Compilation Support)
 *    Automatically overridden by real implementations in unified CMake builds!
 * ========================================================================== */
#ifndef S40_NO_WEAK_STUBS

#ifndef TEST_HAS_AUDIO_EQ_H
typedef enum {
    S40_ANC_OFF = 0, S40_ANC_ON = 1, S40_ANC_TRANSPARENCY = 2, S40_ANC_ADAPTIVE = 3
} s40_anc_mode_t;
typedef enum {
    S40_ANC_DEPTH_MILD = 1, S40_ANC_DEPTH_MODERATE = 2, S40_ANC_DEPTH_DEEP = 3
} s40_anc_depth_t;
typedef struct {
    uint8_t enabled; uint8_t type; float freq_hz; float q; float gain_db;
} s40_peq_band_t;
#endif

#ifndef TEST_HAS_IMU_H
typedef enum {
    S40_PWR_ACTIVE = 0, S40_PWR_LIGHT_IDLE = 1,
    S40_PWR_LAYFLAT_STANDBY = 2, S40_PWR_P11_DEEP_SLEEP = 3
} s40_power_tier_t;
#endif

static s40_anc_mode_t g_mock_anc_mode = S40_ANC_OFF;
static uint8_t        g_mock_ota_buf[65536];
static uint32_t       g_mock_ota_expected_size = 0U;
static uint16_t       g_mock_ota_expected_crc  = 0U;
static uint8_t        g_mock_ota_expected_sha[32];
static bool           g_mock_dfu_called = false;

__attribute__((weak)) void s40_log(const char *fmt, ...)
{
    (void)fmt;
}

__attribute__((weak)) uint32_t s40_board_uptime_ms(void)
{
    return 1234U;
}

__attribute__((weak)) uint32_t s40_ota_get_active_bank_base(void)
{
    return 0x00001000UL;
}

__attribute__((weak)) int s40_ota_confirm_running_bank(void)
{
    return 0;
}

__attribute__((weak)) int s40_ota_begin(uint32_t image_size, uint32_t expected_crc16,
                                        const uint8_t sha256[32], const uint8_t ecdsa_sig[64])
{
    (void)ecdsa_sig;
    if (image_size == 0U || image_size > sizeof(g_mock_ota_buf) || sha256 == NULL) {
        return -1;
    }
    memset(g_mock_ota_buf, 0xFF, sizeof(g_mock_ota_buf));
    g_mock_ota_expected_size = image_size;
    g_mock_ota_expected_crc  = (uint16_t)expected_crc16;
    memcpy(g_mock_ota_expected_sha, sha256, 32U);
    return 0;
}

__attribute__((weak)) int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (data == NULL || offset + len > g_mock_ota_expected_size) {
        return -1;
    }
    memcpy(&g_mock_ota_buf[offset], data, len);
    return 0;
}

__attribute__((weak)) int s40_ota_finalize_and_arm_tentative(void)
{
    uint16_t crc = test_crc16_xmodem(g_mock_ota_buf, g_mock_ota_expected_size);
    if (crc != g_mock_ota_expected_crc) {
        return -6;
    }
    uint8_t digest[32];
    test_sha256(g_mock_ota_buf, g_mock_ota_expected_size, digest);
    if (memcmp(digest, g_mock_ota_expected_sha, 32U) != 0) {
        return -7;
    }
    return 0;
}

__attribute__((weak)) int s40_ota_force_rollback(void)
{
    return 0;
}

__attribute__((weak)) void s40_reboot_to_maskrom_dfu(void)
{
    g_mock_dfu_called = true;
}

__attribute__((weak)) int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len)
{
    static const uint8_t fake_crash[16] = {
        'S', '4', '0', '!', 0x01, 0x00, 0xAA, 0x55,
        0x00, 0x10, 0x00, 0x00, 0xEF, 0xBE, 0xAD, 0xDE
    };
    if (out_buf == NULL || max_len == 0U) {
        return 0;
    }
    uint32_t n = (max_len < sizeof(fake_crash)) ? max_len : (uint32_t)sizeof(fake_crash);
    memcpy(out_buf, fake_crash, n);
    return (int)n;
}

__attribute__((weak)) int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth,
                                           bool wind_noise_cancel)
{
    (void)depth;
    (void)wind_noise_cancel;
    if ((uint32_t)mode > 3U) {
        return -1;
    }
    g_mock_anc_mode = mode;
    return 0;
}

__attribute__((weak)) s40_anc_mode_t s40_anc_get_mode(void)
{
    return g_mock_anc_mode;
}

__attribute__((weak)) int s40_peq_set_preamp(float preamp_l_db, float preamp_r_db)
{
    (void)preamp_l_db;
    (void)preamp_r_db;
    return 0;
}

__attribute__((weak)) int s40_peq_set_band(uint8_t channel_mask, uint8_t band_idx,
                                           const s40_peq_band_t *band)
{
    if (channel_mask == 0U || channel_mask > 3U || band_idx >= 64U || band == NULL) {
        return -1;
    }
    return 0;
}

__attribute__((weak)) int s40_peq_commit(uint32_t sample_rate_hz)
{
    return (sample_rate_hz == 0U) ? -1 : 0;
}

__attribute__((weak)) int s40_peq_set_driver_comp_enabled(bool enabled)
{
    (void)enabled;
    return 0;
}

__attribute__((weak)) int s40_sleep_set_config(uint16_t idle_to_standby_sec,
                                               uint16_t layflat_to_deep_sec,
                                               uint8_t wom_threshold_mg,
                                               uint8_t gestures_mask)
{
    (void)idle_to_standby_sec;
    (void)layflat_to_deep_sec;
    (void)wom_threshold_mg;
    (void)gestures_mask;
    return 0;
}

__attribute__((weak)) s40_power_tier_t s40_sleep_get_tier(void)
{
    return S40_PWR_ACTIVE;
}

__attribute__((weak)) void s40_sleep_notify_audio_or_bt_activity(uint32_t now_ms,
                                                                 bool audio_streaming,
                                                                 bool call_active)
{
    (void)now_ms;
    (void)audio_streaming;
    (void)call_active;
}

__attribute__((weak)) int s40_imu_get_detected_int_pin(void)
{
    return -1;
}

#endif /* !S40_NO_WEAK_STUBS */

/* ==========================================================================
 * 3. Assertion & Little-Endian Packing Helpers
 * ========================================================================== */
#define TEST_ASSERT(cond, msg)                                                      \
    do {                                                                            \
        if (!(cond)) {                                                              \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg));       \
            exit(EXIT_FAILURE);                                                     \
        }                                                                           \
    } while (0)

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static void wr_f32_le(uint8_t *p, float f)
{
    uint32_t u = 0U;
    memcpy(&u, &f, sizeof(u));
    wr_le32(p, u);
}

static uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static uint32_t rd_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

/* Convert desired terminal mV into synthetic 10-bit SARADC vbat_raw given vbg_raw=260 */
static uint16_t mv_to_saradc_raw(uint16_t vbat_mv, uint16_t vbg_raw)
{
    uint32_t raw = ((uint32_t)vbat_mv * (uint32_t)vbg_raw + 1600U) / 3200U;
    return (raw > 1023U) ? 1023U : (uint16_t)raw;
}

/* ==========================================================================
 * Test 1: Zero-RCSP Stack Diagnostics, Sony LDAC SEP, & Bank Confirmation
 * ========================================================================== */
static void test_stack_init_and_trap_fixes(void)
{
    TEST_ASSERT(s40_bt_gatt_init() == 0, "s40_bt_gatt_init must succeed");

    s40_bt_stack_diag_t diag;
    memset(&diag, 0, sizeof(diag));
    s40_bt_get_stack_diag(&diag);

    TEST_ASSERT(diag.zero_rcsp_enforced, "RCSP must be 0-byte disabled");
    TEST_ASSERT(diag.zero_spp_enforced, "Classic SPP must be 0-byte disabled");
    TEST_ASSERT(diag.full_ble_gatt_enabled, "Trap 1 fix: BT_BTSTACK_LE active");
    TEST_ASSERT(diag.le_2m_phy_in_default, "Trap 3 fix: LE_2M_PHY | CIS | BIS enabled");
    TEST_ASSERT(diag.ctkd_aes_ccm_edr_enabled, "Commit a313dca CTKD fix enabled");
    TEST_ASSERT(diag.android_lea_adv_flag_fix, "Commit 397e4fa adv flag fix enabled");
    TEST_ASSERT(diag.ota_bank_confirmed, "s40_ota_confirm_running_bank called on init");

    const uint8_t expected_ldac_sep[10] = {
        0x00, 0xFF, 0x2D, 0x01, 0x00, 0x00, 0xAA, 0x00, 0x3C, 0x07
    };
    TEST_ASSERT(memcmp(diag.ldac_sep_bytes, expected_ldac_sep, 10U) == 0,
                "Sony LDAC 96 kHz AVDTP SEP bytes must match S40 v1.0.3.0");
    TEST_ASSERT(s40_bt_get_audio_mode() == S40_AUDIO_MODE_CLASSIC_LDAC,
                "Default audio mode must be Classic LDAC");
    TEST_ASSERT(s40_bt_get_active_sample_rate_hz() == 96000U,
                "Default LDAC sample rate must be 96 kHz");
}

/* ==========================================================================
 * Test 2: 1% Battery Curve Interpolation (3000..4250 mV) + IR Sag & Monotonicity
 * ========================================================================== */
static void test_battery_1pct_curve_and_ir_sag(void)
{
    /* Verify exact 12-point S40 curve anchor points & 1% monotonicity across 3000..4250 mV */
    TEST_ASSERT(s40_battery_curve_lookup_1pct(3000U) == 0U, "3000 mV -> 0%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(3100U) == 0U, "3100 mV -> 0%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(3200U) == 5U, "3200 mV -> 5%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(3400U) == 10U, "3400 mV -> 10%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(3710U) == 50U, "3710 mV -> 50%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(3940U) == 90U, "3940 mV -> 90%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(4120U) == 100U, "4120 mV -> 100%");
    TEST_ASSERT(s40_battery_curve_lookup_1pct(4250U) == 100U, "4250 mV -> 100%");

    /* Check intermediate 1%-resolution steps (not coarse 10% steps!) */
    uint8_t p_3740 = s40_battery_curve_lookup_1pct(3740U); /* Midpoint 3710..3770 -> 55% */
    TEST_ASSERT(p_3740 == 55U, "3740 mV midpoint must interpolate to 55% (1% resolution)");

    uint8_t prev = 0U;
    uint32_t distinct_steps = 0U;
    for (uint16_t mv = 3000U; mv <= 4250U; mv += 5U) {
        uint8_t cur = s40_battery_curve_lookup_1pct(mv);
        TEST_ASSERT(cur >= prev, "12-pt LUT interpolation must be strictly non-decreasing");
        if (cur != prev) {
            distinct_steps++;
            prev = cur;
        }
    }
    TEST_ASSERT(distinct_steps >= 85U, "Curve must provide fine 1% granularity across range");

    /* Simulate SARADC discharge sweep + sudden ANC+LDAC load step -> no upward bounce! */
    s40_battery_init();
    (void)s40_anc_set_mode(S40_ANC_ON, S40_ANC_DEPTH_DEEP, false);
    (void)s40_bt_set_audio_mode(S40_AUDIO_MODE_CLASSIC_LDAC);

    const uint16_t vbg_raw = 300U;
    /* Seed at 3890 mV under heavy LDAC+ANC load */
    for (int i = 0; i < 8; i++) {
        s40_battery_feed_adc_sample(mv_to_saradc_raw(3883U, vbg_raw), vbg_raw, false, true);
    }
    uint16_t out_mv = 0U;
    bool     charging = true;
    uint8_t  pct_start = s40_battery_get_percent_1pct(&out_mv, &charging);
    TEST_ASSERT(!charging, "Must report not charging when VBUS=0");
    TEST_ASSERT(pct_start >= 79U && pct_start <= 82U, "Initial loaded SoC ~80%");
    TEST_ASSERT(s40_battery_get_vocv_mv() > out_mv, "IR compensation must lift V_OCV > V_BAT");

    /* Discharge down to ~3710 mV, then abruptly turn OFF ANC and audio (voltage rebounds +6 mV) */
    uint8_t last_pct = pct_start;
    for (uint16_t mv = 3870U; mv >= 3705U; mv = (uint16_t)(mv - 15U)) {
        for (int k = 0; k < 6; k++) {
            s40_battery_feed_adc_sample(mv_to_saradc_raw(mv, vbg_raw), vbg_raw, false, true);
        }
        uint8_t p = s40_battery_get_percent_1pct(NULL, NULL);
        TEST_ASSERT(p <= last_pct, "Discharge filter must never tick upward");
        last_pct = p;
    }
    TEST_ASSERT(last_pct >= 48U && last_pct <= 53U, "Discharged to ~50%");

    /* Settle steady-state at 3705 mV under full ANC + LDAC load (~50% SoC) */
    for (int k = 0; k < 20; k++) {
        s40_battery_feed_adc_sample(mv_to_saradc_raw(3705U, vbg_raw), vbg_raw, false, true);
    }
    last_pct = s40_battery_get_percent_1pct(NULL, NULL);
    TEST_ASSERT(last_pct >= 49U && last_pct <= 52U, "Settled loaded SoC ~50%");

    /* Abruptly shed ANC + LDAC load so terminal voltage rebounds +15 mV (3705 -> 3720 mV):
     * naive LUT lookup would jump +2%, whereas IR sag comp + monotonic latch holds steady! */
    (void)s40_anc_set_mode(S40_ANC_OFF, S40_ANC_DEPTH_MILD, false);
    for (int k = 0; k < 16; k++) {
        s40_battery_feed_adc_sample(mv_to_saradc_raw(3720U, vbg_raw), vbg_raw, false, false);
    }
    uint8_t pct_after_unload = s40_battery_get_percent_1pct(NULL, NULL);
    TEST_ASSERT(pct_after_unload == last_pct,
                "Monotonic discharge filter + IR sag comp must prevent upward bounce");

    /* Plug in USB-C VBUS and charge smoothly to 4200 mV -> reaches 100% monotonically */
    uint8_t chg_last = pct_after_unload;
    for (uint16_t mv = 3760U; mv <= 4200U; mv = (uint16_t)(mv + 20U)) {
        for (int k = 0; k < 6; k++) {
            s40_battery_feed_adc_sample(mv_to_saradc_raw(mv, vbg_raw), vbg_raw, true, false);
        }
        uint8_t p = s40_battery_get_percent_1pct(NULL, NULL);
        TEST_ASSERT(p >= chg_last, "Charging filter must never tick downward");
        chg_last = p;
    }
    TEST_ASSERT(chg_last == 100U, "Full charge at 4200 mV must reach 100%");
}

/* ==========================================================================
 * Test 3: CRC-16/CCITT-FALSE Framing, Corruption Rejection, & GET_DEVICE_STATE
 * ========================================================================== */
static void test_gatt_crc_framing_and_device_state(void)
{
    /* Standard CCITT-FALSE check vector: "123456789" -> 0x29B1 */
    const uint8_t vec[] = "123456789";
    TEST_ASSERT(s40_crc16_ccitt(vec, 9U) == 0x29B1U,
                "CRC-16/CCITT-FALSE of '123456789' must equal 0x29B1");

    uint8_t req[64];
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    int req_len = s40_gatt_build_frame(0x42U, (uint8_t)S40_OP_GET_DEVICE_STATE,
                                       NULL, 0U, req, sizeof(req));
    TEST_ASSERT(req_len == 9, "Empty payload GATT frame must be 9 bytes");

    /* Flip 1 bit in CRC -> must be rejected with ERR_BAD_CRC */
    uint8_t corrupt[64];
    memcpy(corrupt, req, (size_t)req_len);
    corrupt[req_len - 1] ^= 0x01U;
    uint16_t rsp_len = sizeof(rsp);
    int rc = s40_gatt_handle_packet(corrupt, (uint16_t)req_len, rsp, &rsp_len);
    TEST_ASSERT(rc < 0, "Corrupt CRC packet must return negative error");
    TEST_ASSERT(rsp_len == 10U && rsp[7] == (uint8_t)S40_GATT_STATUS_ERR_BAD_CRC,
                "Corrupt CRC must emit S40_GATT_STATUS_ERR_BAD_CRC");

    /* Bad magic -> ERR_BAD_MAGIC */
    memcpy(corrupt, req, (size_t)req_len);
    corrupt[0] = 0x00U;
    rsp_len = sizeof(rsp);
    rc = s40_gatt_handle_packet(corrupt, (uint16_t)req_len, rsp, &rsp_len);
    TEST_ASSERT(rc < 0 && rsp[7] == (uint8_t)S40_GATT_STATUS_ERR_BAD_MAGIC,
                "Bad magic must emit S40_GATT_STATUS_ERR_BAD_MAGIC");

    /* Valid GET_DEVICE_STATE request */
    rsp_len = sizeof(rsp);
    rc = s40_gatt_handle_packet(req, (uint16_t)req_len, rsp, &rsp_len);
    TEST_ASSERT(rc == 0, "Valid GET_DEVICE_STATE must return 0");
    TEST_ASSERT(rsp[0] == 0x53U && rsp[1] == 0x34U && rsp[2] == 0x01U, "Valid rsp header");
    TEST_ASSERT(rsp[3] == 0x42U, "Sequence number must echo 0x42");
    TEST_ASSERT(rsp[4] == ((uint8_t)S40_OP_GET_DEVICE_STATE | S40_GATT_OP_RSP_FLAG),
                "Response opcode must set 0x80 bit");
    uint16_t plen = rd_le16(&rsp[5]);
    TEST_ASSERT(plen == (1U + S40_DEVICE_STATE_WIRE_BYTES), "GET_DEVICE_STATE wire size");
    TEST_ASSERT(s40_crc16_ccitt(rsp, (size_t)S40_GATT_HEADER_SIZE + plen) ==
                rd_le16(&rsp[S40_GATT_HEADER_SIZE + plen]),
                "Response CRC16 must validate");
    TEST_ASSERT(rsp[7] == (uint8_t)S40_GATT_STATUS_OK, "Status must be OK");
}

/* ==========================================================================
 * Test 4: Batch 64-Band IEEE-754 Float PEQ, ANC, & Smart Sleep GATT Commands
 * ========================================================================== */
static void test_batch_64band_peq_and_anc(void)
{
    uint8_t req[S40_GATT_MAX_FRAME_SIZE];
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rsp_len = 0U;

    /* 1. Set Preamp (-4.5 dB L, -4.5 dB R) */
    uint8_t preamp_pl[8];
    wr_f32_le(&preamp_pl[0], -4.5f);
    wr_f32_le(&preamp_pl[4], -4.5f);
    int flen = s40_gatt_build_frame(1U, (uint8_t)S40_OP_PEQ_SET_PREAMP,
                                    preamp_pl, sizeof(preamp_pl), req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "PEQ_SET_PREAMP must succeed");

    /* 2. Upload all 64 IEEE-754 float PEQ bands across 3 MTU-517 batch frames (24+24+16) */
    const uint8_t batch_sizes[3] = { 24U, 24U, 16U };
    uint8_t band_cursor = 0U;
    for (int pkt = 0; pkt < 3; pkt++) {
        uint8_t cnt = batch_sizes[pkt];
        uint8_t batch_pl[1U + 24U * S40_GATT_PEQ_WIRE_BAND_BYTES];
        batch_pl[0] = cnt;
        for (uint8_t i = 0U; i < cnt; i++) {
            uint8_t *bp = &batch_pl[1U + (uint16_t)i * S40_GATT_PEQ_WIRE_BAND_BYTES];
            float f0 = 20.0f * powf(1.10f, (float)band_cursor);
            if (f0 > 40000.0f) {
                f0 = 30000.0f; /* Ultrasonic Hi-Res band for 96 kHz LDAC */
            }
            bp[0] = band_cursor++;
            bp[1] = 0x03U; /* Left + Right */
            bp[2] = 1U;    /* Enabled */
            bp[3] = (uint8_t)(i % 8U); /* Exercises all 8 biquad types 0..7 */
            wr_f32_le(&bp[4], f0);
            wr_f32_le(&bp[8], 1.414f);
            wr_f32_le(&bp[12], (i % 2U == 0U) ? 2.5f : -2.0f);
        }
        uint16_t pl_bytes = (uint16_t)(1U + (uint16_t)cnt * S40_GATT_PEQ_WIRE_BAND_BYTES);
        flen = s40_gatt_build_frame((uint8_t)(10 + pkt), (uint8_t)S40_OP_PEQ_SET_BANDS_BATCH,
                                    batch_pl, pl_bytes, req, sizeof(req));
        TEST_ASSERT(flen > 0 && flen <= (int)S40_GATT_MAX_FRAME_SIZE,
                    "24-band float batch must fit inside single MTU-517 frame");
        rsp_len = sizeof(rsp);
        TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                    "PEQ_SET_BANDS_BATCH must succeed");
        TEST_ASSERT(rsp[7] == (uint8_t)S40_GATT_STATUS_OK && rsp[8] == cnt,
                    "Batch response must confirm band count");
    }
    TEST_ASSERT(band_cursor == 64U, "All 64 bands configured");

    /* Reject out-of-range band_idx == 64 */
    uint8_t bad_band[1U + S40_GATT_PEQ_WIRE_BAND_BYTES];
    memset(bad_band, 0, sizeof(bad_band));
    bad_band[0] = 1U;
    bad_band[1] = 64U; /* Invalid index >= 64 */
    bad_band[2] = 3U;
    bad_band[3] = 1U;
    wr_f32_le(&bad_band[5], 1000.0f);
    wr_f32_le(&bad_band[9], 1.0f);
    wr_f32_le(&bad_band[13], 3.0f);
    flen = s40_gatt_build_frame(20U, (uint8_t)S40_OP_PEQ_SET_BANDS_BATCH,
                                bad_band, sizeof(bad_band), req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) < 0,
                "band_idx=64 must be rejected");

    /* 3. Toggle Driver Resonance Compensation & Commit PEQ at active 96 kHz LDAC */
    uint8_t comp_pl[1] = { 1U };
    flen = s40_gatt_build_frame(21U, (uint8_t)S40_OP_PEQ_DRIVER_COMP_TOGGLE,
                                comp_pl, 1U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "PEQ_DRIVER_COMP_TOGGLE must succeed");

    flen = s40_gatt_build_frame(22U, (uint8_t)S40_OP_PEQ_COMMIT, NULL, 0U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "PEQ_COMMIT with active sample rate must succeed");
    TEST_ASSERT(rd_le32(&rsp[8]) == 96000U, "PEQ_COMMIT must commit at 96 kHz in LDAC mode");

    /* 4. SET_ANC_MODE (Transparency + Wind Noise Cancel) & SLEEP_AND_GESTURE_CFG */
    uint8_t anc_pl[3] = { (uint8_t)S40_ANC_TRANSPARENCY, (uint8_t)S40_ANC_DEPTH_MODERATE, 1U };
    flen = s40_gatt_build_frame(23U, (uint8_t)S40_OP_SET_ANC_MODE, anc_pl, 3U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "SET_ANC_MODE must succeed");
    TEST_ASSERT(s40_anc_get_mode() == S40_ANC_TRANSPARENCY, "ANC mode updated to Transparency");

    uint8_t slp_pl[6];
    wr_le16(&slp_pl[0], 60U);  /* 60s idle -> standby */
    wr_le16(&slp_pl[2], 300U); /* 300s lay-flat -> P11 deep sleep */
    slp_pl[4] = 50U;           /* 50 mg WOM threshold */
    slp_pl[5] = 0x07U;         /* Nod | Shake | Double-Tap */
    flen = s40_gatt_build_frame(24U, (uint8_t)S40_OP_SLEEP_AND_GESTURE_CFG,
                                slp_pl, sizeof(slp_pl), req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "SLEEP_AND_GESTURE_CFG must succeed");
}

/* ==========================================================================
 * Test 5: Zero-Reboot LDAC <-> LE Audio 2-CIS <-> Auracast (GATT + BASS 0x184F)
 * ========================================================================== */
static void test_audio_mode_transitions_and_auracast(void)
{
    uint8_t req[S40_GATT_MAX_FRAME_SIZE];
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rsp_len = 0U;

    /* Transition LDAC (96 kHz) -> Classic AAC/SBC (48 kHz) -> LE Audio 2-CIS (48 kHz) */
    uint8_t mode_pl[1] = { (uint8_t)S40_AUDIO_MODE_CLASSIC_AAC_SBC };
    int flen = s40_gatt_build_frame(30U, (uint8_t)S40_OP_SET_AUDIO_MODE,
                                    mode_pl, 1U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "Switch LDAC -> AAC/SBC must succeed with zero reboot");
    TEST_ASSERT(s40_bt_get_active_sample_rate_hz() == 48000U, "AAC/SBC rate is 48 kHz");

    mode_pl[0] = (uint8_t)S40_AUDIO_MODE_LE_UNICAST_CIS;
    flen = s40_gatt_build_frame(31U, (uint8_t)S40_OP_SET_AUDIO_MODE,
                                mode_pl, 1U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "Switch AAC/SBC -> LE Unicast 2-CIS must succeed");
    TEST_ASSERT(s40_lea_cis_is_streaming(), "2-CIS stereo stream active");

    /* Auracast Discovery + Encrypted Join via Custom GATT S40_OP_AURACAST_CONTROL */
    s40_auracast_inject_discovered_source(0x123456UL, -48, true, "Airport Gate B12");
    uint8_t scan_pl[1] = { (uint8_t)S40_AURACAST_ACT_GET_SOURCES };
    flen = s40_gatt_build_frame(32U, (uint8_t)S40_OP_AURACAST_CONTROL,
                                scan_pl, 1U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "AURACAST_ACT_GET_SOURCES must succeed");
    TEST_ASSERT(rsp[8] == 1U && rd_le32(&rsp[9]) == 0x123456UL,
                "Discovered Auracast Broadcast_ID 0x123456 returned over GATT");

    uint8_t join_pl[22];
    join_pl[0] = (uint8_t)S40_AURACAST_ACT_JOIN;
    wr_le32(&join_pl[1], 0x123456UL);
    join_pl[5] = 1U; /* Encrypted AES-CCM Broadcast_Code */
    for (uint8_t i = 0U; i < 16U; i++) {
        join_pl[6U + i] = (uint8_t)(0xA0U + i);
    }
    flen = s40_gatt_build_frame(33U, (uint8_t)S40_OP_AURACAST_CONTROL,
                                join_pl, sizeof(join_pl), req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "Encrypted Auracast join over GATT must succeed");
    uint32_t active_bid = 0U;
    TEST_ASSERT(s40_auracast_get_state(&active_bid) == S40_AURACAST_STATE_BIG_SYNCED &&
                active_bid == 0x123456UL,
                "Auracast 2-BIS synced to 0x123456");
    TEST_ASSERT(s40_bt_get_audio_mode() == S40_AUDIO_MODE_AURACAST_BIS,
                "Audio mode auto-switched to Auracast BIS");

    /* Verify call preemption & recovery + native BASS 0x184F Scan Delegator coexistence */
    TEST_ASSERT(s40_auracast_stop_and_leave(true) == 0, "Call preemption pauses BIG");
    TEST_ASSERT(s40_auracast_get_state(NULL) == S40_AURACAST_STATE_IDLE, "Paused during call");
    TEST_ASSERT(s40_auracast_recover_after_call() == 0, "Auto-recover BIG after call hangup");
    TEST_ASSERT(s40_auracast_get_state(&active_bid) == S40_AURACAST_STATE_BIG_SYNCED &&
                active_bid == 0x123456UL, "Recovered exact encrypted broadcast");

    /* Native Android BASS 0x184F Add Source (encrypted) -> Code Required -> Set Code -> Synced */
    (void)s40_auracast_stop_and_leave(false);
    const uint8_t bass_add[6] = { 0x78, 0x56, 0x34, 0x00, 0x01 /* pa_sync */, 0x01 /* enc */ };
    TEST_ASSERT(s40_auracast_on_bass_write(0x02U /* SOURCE_ADDED */, bass_add, sizeof(bass_add)) == 0,
                "BASS Add Source handled");
    TEST_ASSERT(s40_auracast_get_state(&active_bid) == S40_AURACAST_STATE_CODE_REQ &&
                active_bid == 0x345678UL, "BASS waits for Broadcast_Code");

    uint8_t bass_code[17];
    bass_code[0] = 1U; /* source_id */
    memset(&bass_code[1], 0x5AU, 16U);
    TEST_ASSERT(s40_auracast_on_bass_write(0x05U /* BROADCAST_CODE */, bass_code, sizeof(bass_code)) == 0,
                "BASS Broadcast_Code handled");
    TEST_ASSERT(s40_auracast_get_state(&active_bid) == S40_AURACAST_STATE_BIG_SYNCED,
                "BASS 2-BIS stream decrypted and synced");

    /* Switch cleanly back to 96 kHz Classic LDAC */
    TEST_ASSERT(s40_bt_set_audio_mode(S40_AUDIO_MODE_CLASSIC_LDAC) == 0,
                "Return from Auracast BIS to 96 kHz LDAC without reboot");
    TEST_ASSERT(s40_bt_get_active_sample_rate_hz() == 96000U, "Restored 96 kHz LDAC");
}

/* ==========================================================================
 * Test 6: Full Simulated High-Speed GATT OTA Transfer (...0002 + ...0004)
 * ========================================================================== */
static void test_full_gatt_ota_sliding_window_transfer(void)
{
#ifdef TEST_HAS_OTA_H
    /* Reset simulated NOR flash if linked against real s40_dualbank_ota.c */
    /* Weak-check not needed if header + implementation linked; safe no-op otherwise */
#endif
    enum { OTA_IMG_LEN = 10240 }; /* 10 KB multi-sector synthetic firmware image */
    uint8_t *fw_img = (uint8_t *)malloc(OTA_IMG_LEN);
    TEST_ASSERT(fw_img != NULL, "Allocate synthetic OTA image");
    for (uint32_t i = 0U; i < OTA_IMG_LEN; i++) {
        fw_img[i] = (uint8_t)((i * 73U + 0x53U) & 0xFFU);
    }

    uint16_t crc16 = test_crc16_xmodem(fw_img, OTA_IMG_LEN);
    uint8_t  sha256[32];
    test_sha256(fw_img, OTA_IMG_LEN, sha256);

    uint8_t req[S40_GATT_MAX_FRAME_SIZE];
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rsp_len = sizeof(rsp);

    /* 1. Send OTA_BEGIN (39-byte payload) */
    uint8_t begin_pl[39];
    wr_le32(&begin_pl[0], OTA_IMG_LEN);
    wr_le16(&begin_pl[4], crc16);
    begin_pl[6] = 0x00U; /* Unsigned / SHA-256 + CRC16 verified */
    memcpy(&begin_pl[7], sha256, 32U);

    int flen = s40_gatt_build_frame(50U, (uint8_t)S40_OP_OTA_BEGIN,
                                    begin_pl, sizeof(begin_pl), req, sizeof(req));
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "OTA_BEGIN must succeed");
    TEST_ASSERT(rd_le16(&rsp[8]) == S40_GATT_OTA_WINDOW_BYTES, "Window size = 4096 B");

    /* 2. Blast MTU-517 Write-Without-Response chunks (508 B each) on ...0004 */
    uint32_t pre_notif_cnt = 0U;
    (void)s40_gatt_get_last_notification(NULL, 0U, &pre_notif_cnt);

    uint32_t off = 0U;
    while (off < OTA_IMG_LEN) {
        uint16_t chunk = (uint16_t)(((OTA_IMG_LEN - off) > S40_GATT_OTA_MAX_CHUNK_BYTES)
                                    ? S40_GATT_OTA_MAX_CHUNK_BYTES
                                    : (OTA_IMG_LEN - off));
        TEST_ASSERT(s40_gatt_handle_ota_stream(&fw_img[off], chunk) == 0,
                    "s40_gatt_handle_ota_stream chunk write must succeed");
        off += chunk;
    }

    /* Verify sliding-window ACK notifications fired (at 4096, 8192, and 10240 B = 3 ACKs) */
    uint8_t  last_notif[64];
    uint32_t post_notif_cnt = 0U;
    uint16_t nlen = s40_gatt_get_last_notification(last_notif, sizeof(last_notif), &post_notif_cnt);
    TEST_ASSERT(post_notif_cnt >= pre_notif_cnt + 3U,
                "Sliding-window OTA must emit >= 3 flow-control ACK notifications");
    TEST_ASSERT(nlen > 0U && last_notif[4] == S40_GATT_OP_EVT_NOTIFY &&
                last_notif[7] == (uint8_t)S40_EVT_OTA_WINDOW_ACK &&
                rd_le32(&last_notif[8]) == OTA_IMG_LEN && last_notif[13] == 100U,
                "Final OTA window ACK must report 100% completion");

    /* Overflow write past total_size must be rejected */
    uint8_t extra = 0xAAU;
    TEST_ASSERT(s40_gatt_handle_ota_stream(&extra, 1U) < 0,
                "Overflow OTA chunk past image_size must fail");

    /* 3. Send OTA_FINALIZE -> verifies CRC16 + SHA-256 & arms tentative bank! */
    flen = s40_gatt_build_frame(51U, (uint8_t)S40_OP_OTA_FINALIZE,
                                NULL, 0U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "OTA_FINALIZE must verify image and arm tentative boot");
    TEST_ASSERT(rd_le32(&rsp[8]) == OTA_IMG_LEN, "OTA_FINALIZE echoes total bytes committed");

    /* 4. Verify READ_CRASH_DUMP and confirmation-token protection on DFU/Rollback */
    flen = s40_gatt_build_frame(52U, (uint8_t)S40_OP_READ_CRASH_DUMP,
                                NULL, 0U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) == 0,
                "READ_CRASH_DUMP must succeed");

    uint8_t bad_dfu[4] = { 0, 0, 0, 0 };
    flen = s40_gatt_build_frame(53U, (uint8_t)S40_OP_REBOOT_MASKROM_DFU,
                                bad_dfu, 4U, req, sizeof(req));
    rsp_len = sizeof(rsp);
    TEST_ASSERT(s40_gatt_handle_packet(req, (uint16_t)flen, rsp, &rsp_len) < 0,
                "REBOOT_MASKROM_DFU without 'DFU!' magic must be rejected");

    free(fw_img);
}

int main(void)
{
    test_stack_init_and_trap_fixes();
    test_battery_1pct_curve_and_ir_sag();
    test_gatt_crc_framing_and_device_state();
    test_batch_64band_peq_and_anc();
    test_audio_mode_transitions_and_auracast();
    test_full_gatt_ota_sliding_window_transfer();

    printf("[PASS] test_gatt_proto: all 6 Zero-RCSP BT/GATT/Battery/PEQ/LEA/OTA suites passed!\n");
    return 0;
}
