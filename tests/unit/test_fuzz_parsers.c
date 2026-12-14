/*
 * Stage 5 Deterministic Deep Fuzzing Suite (ASan + UBSan)
 *
 * Covers:
 *   1. proto/ GATT frame decoder, 0x01..0x36 router, & OTA stream handler (20,000 cases)
 *   2. ota_dualbank.c & tentative_boot.c headers, CRCs, seq rollover, flash faults & P-256 (10,000 cases)
 *   3. dsp/src/ir_loader.c WAV/IRS & raw PCM chunked/one-shot parsers (20,000 cases)
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/dsp/ir_loader.h"
#include "phon/hal/flash_layout.h"
#include "phon/proto/gatt_router.h"
#include "phon/proto/gatt_wire.h"
#include "phon/services/ota_dualbank.h"
#include "phon/sim/sim_harness.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
            if (g_failures >= 10) { return; }                                   \
        }                                                                       \
    } while (0)

typedef struct {
    uint64_t state;
} rng64_t;

static uint64_t rng_next(rng64_t *r)
{
    uint64_t x = r->state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    r->state = x;
    return x * 2685821657736338717ULL;
}

static uint32_t rng_u32(rng64_t *r)
{
    return (uint32_t)(rng_next(r) >> 32);
}

static void fill_rand(rng64_t *r, uint8_t *dst, size_t n)
{
    for (size_t i = 0u; i < n; i++) {
        dst[i] = (uint8_t)(rng_u32(r) & 0xFFu);
    }
}

/* Mock audio_fx ops to exercise convolver & psychoacoustics router branches */
static int fuzz_apply_psycho(const phon_psycho_wire_cfg_t *cfg)
{
    (void)cfg;
    return 0;
}
static int fuzz_conv_set_params(bool enabled, uint8_t wet_pct, int8_t gain_db_x10)
{
    (void)enabled; (void)wet_pct; (void)gain_db_x10;
    return (wet_pct > 100u) ? PHON_ERR_ARG : 0;
}
static float g_fuzz_up_l[1024], g_fuzz_up_r[1024];
static int fuzz_conv_load_ir(const float *ir_l, const float *ir_r,
                             uint16_t taps, uint8_t src_channels, uint32_t sr_hz)
{
    (void)ir_l; (void)ir_r; (void)src_channels; (void)sr_hz;
    return (taps <= 1024u) ? 0 : PHON_ERR_ARG;
}
static void fuzz_conv_clear(void) {}
static void fuzz_conv_get_status(phon_convolver_status_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->max_taps = 1024u;
        out->sample_rate_hz = 48000u;
    }
}
static int fuzz_conv_get_upload_buf(float **out_l, float **out_r, uint16_t *out_max_taps)
{
    if (out_l) { *out_l = g_fuzz_up_l; }
    if (out_r) { *out_r = g_fuzz_up_r; }
    if (out_max_taps) { *out_max_taps = 1024u; }
    return 0;
}

static void fuzz_gatt_router_20k(void)
{
    phon_sim_reset_all();
    phon_gatt_router_reset();
    static const phon_audio_fx_ops_t fx_ops = {
        .apply_psycho        = fuzz_apply_psycho,
        .conv_set_params     = fuzz_conv_set_params,
        .conv_load_ir        = fuzz_conv_load_ir,
        .conv_clear          = fuzz_conv_clear,
        .conv_get_status     = fuzz_conv_get_status,
        .conv_get_upload_buf = fuzz_conv_get_upload_buf,
    };
    phon_proto_register_audio_fx_ops(&fx_ops);

    rng64_t rng = { 0xCAFEBABE12345678ULL };
    static const uint8_t k_ops[] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05,
        0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16,
        0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
        0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36,
        0x40, 0x41, 0x42, 0x43, 0x7F, 0x81, 0xFF
    };
    static const uint32_t k_weird_f32[] = {
        0x7FC00000u, /* NaN */
        0x7F800000u, /* +Inf */
        0xFF800000u, /* -Inf */
        0x00000001u, /* denorm */
        0x80000000u, /* -0.0f */
        0x477FFF00u, /* 65535.0f */
    };

    uint8_t raw[PHON_GATT_MAX_FRAME_SIZE + 16u];
    uint8_t pl[PHON_GATT_MAX_PAYLOAD];
    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    phon_gatt_parsed_frame_t parsed;

    for (uint32_t it = 0u; it < 20000u; it++) {
        const uint32_t mode = it & 3u;
        uint16_t rx_len = 0u;
        if (mode == 0u) {
            /* Raw random garbage / bad magic / truncated / oversized */
            rx_len = (uint16_t)(rng_u32(&rng) % (sizeof(raw) + 1u));
            fill_rand(&rng, raw, rx_len);
            if ((it & 7u) == 0u && rx_len >= 2u) {
                raw[0] = PHON_FRAME_MAGIC_0;
                raw[1] = PHON_FRAME_MAGIC_1;
            }
            (void)phon_gatt_parse_frame(raw, rx_len, &parsed);
        } else {
            /* Valid S4 CRC envelope around fuzzed opcodes, float NaNs, >64 PEQ bands */
            const uint8_t op = k_ops[rng_u32(&rng) % (sizeof(k_ops) / sizeof(k_ops[0]))];
            uint16_t plen = (uint16_t)(rng_u32(&rng) % (PHON_GATT_MAX_PAYLOAD + 1u));
            if (op == PHON_OP_PEQ_SET_BANDS_BATCH && plen > 32u) {
                plen = (uint16_t)((rng_u32(&rng) % 30u) * 16u + 16u);
                if (plen > PHON_GATT_MAX_PAYLOAD) { plen = PHON_GATT_MAX_PAYLOAD; }
            }
            fill_rand(&rng, pl, plen);
            /* Inject NaN/Inf bit patterns & out-of-range PEQ indices */
            if (plen >= 16u && (op == PHON_OP_PEQ_SET_PREAMP || op == PHON_OP_PEQ_SET_BANDS_BATCH || op == PHON_OP_PEQ_STUDIO_CMD)) {
                const uint32_t wf = k_weird_f32[rng_u32(&rng) % 6u];
                memcpy(&pl[4], &wf, 4u);
                if (plen >= 12u) { memcpy(&pl[8], &wf, 4u); }
                if (op == PHON_OP_PEQ_SET_BANDS_BATCH) {
                    pl[0] = (uint8_t)(65u + (rng_u32(&rng) & 0x7Fu)); /* > 64 bands */
                }
            }
            int flen = phon_gatt_build_frame((uint8_t)it, op, pl, plen, raw, sizeof(raw));
            CHECK_TRUE(flen > 0 && (size_t)flen <= PHON_GATT_MAX_FRAME_SIZE, "build_frame bounds");
            rx_len = (uint16_t)flen;
            if ((it & 15u) == 15u && rx_len > 1u) {
                raw[rng_u32(&rng) % rx_len] ^= 0x5Au; /* corrupt frame byte */
            }
            (void)phon_gatt_parse_frame(raw, rx_len, &parsed);
        }

        uint16_t rsp_len = (uint16_t)sizeof(rsp);
        (void)phon_gatt_handle_packet(raw, rx_len, rsp, &rsp_len);
        CHECK_TRUE(rsp_len <= sizeof(rsp), "GATT response must fit TX buffer");

        /* Also exercise raw OTA stream characteristic parser when not cleanly closed */
        if ((it % 5u) == 0u) {
            (void)phon_gatt_handle_ota_stream(raw, (rx_len > 512u) ? 512u : rx_len);
        }
    }

    phon_proto_register_audio_fx_ops(NULL);
}

static void fuzz_ota_and_tentative_10k(void)
{
    static const uint8_t k_pub[64] = {
        0x60u,0xFEu,0xD4u,0xBAu,0x25u,0x5Au,0x9Du,0x31u,0xC9u,0x61u,0xEBu,0x74u,0xC6u,0x35u,0x6Du,0x68u,
        0xC0u,0x49u,0xB8u,0x92u,0x3Bu,0x61u,0xFAu,0x6Cu,0xE6u,0x69u,0x62u,0x2Eu,0x60u,0xF2u,0x9Fu,0xB6u,
        0x79u,0x03u,0xFEu,0x10u,0x08u,0xB8u,0xBCu,0x99u,0xA4u,0x1Au,0xE9u,0xE9u,0x56u,0x28u,0xBCu,0x64u,
        0xF2u,0xF1u,0xB2u,0x0Cu,0x2Du,0x7Eu,0x9Fu,0x51u,0x77u,0xA3u,0xC2u,0x94u,0xD4u,0x46u,0x22u,0x99u
    };
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(0xFFFEu);
    phon_ota_set_public_key(k_pub);
    phon_ota_set_require_signature(true);

    /* Explicit seq rollover verification: 0xFFFE -> 0xFFFF -> 0x0000 -> 0x0001 */
    uint8_t buf[512];
    rng64_t rng = { 0xDEADBEEFCAFE1234ULL };

    for (uint32_t it = 0u; it < 10000u; it++) {
        uint8_t *nor = phon_sim_flash_raw_ptr();
        if ((it % 500u) == 0u) {
            const uint16_t seqs[4] = { 0xFFFEu, 0xFFFFu, 0x0000u, 0x0001u };
            phon_sim_flash_reset_with_bank1(seqs[(it / 500u) & 3u]);
        }
        /* Fuzz h1000 header bytes directly in passive Bank 2 + tentative sector */
        uint8_t dec[32];
        fill_rand(&rng, dec, sizeof(dec));
        if ((it & 3u) == 0u) {
            /* Construct structurally valid h1000 CRC with fuzzed el/seq to test bounds checks */
            const uint32_t el = rng_u32(&rng);
            const uint16_t seq = (uint16_t)(rng_u32(&rng) & 0xFFFFu);
            memcpy(&dec[0x06], &seq, 2u);
            memcpy(&dec[0x08], &el, 4u);
            const uint16_t eh = phon_crc16_xmodem(&dec[2], 30u);
            memcpy(&dec[0], &eh, 2u);
        }
        phon_jl_crypt(&nor[PHON_FLASH_BANK2_BASE], dec, 32u, PHON_H1000_JL_CRYPT_KEY);

        phon_h1000_hdr_t hdr;
        (void)phon_ota_read_h1000_header(PHON_FLASH_BANK2_BASE, &hdr);
        (void)phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, &hdr);

        /* Mutate tentative boot record @ 0x1F3000 */
        fill_rand(&rng, &nor[PHON_FLASH_TENTATIVE_META_ADDR], 32u);
        if ((it & 7u) == 0u) {
            const uint32_t magic = PHON_TENTATIVE_MAGIC;
            memcpy(&nor[PHON_FLASH_TENTATIVE_META_ADDR], &magic, 4u);
        }
        (void)phon_tentative_is_pending();
        (void)phon_tentative_check_timeout(rng_u32(&rng));

        /* Fuzz ota_begin (full P-256 ECDSA verify sampled 500x across 10k loop to keep ASan fast),
         * plus 10,000x write_chunk / finalize / flash fault injections */
        if ((it % 20u) == 0u) {
            uint8_t sha[32], sig[64];
            fill_rand(&rng, sha, sizeof(sha));
            fill_rand(&rng, sig, sizeof(sig));
            const uint32_t img_sz = (((it / 20u) & 1u) != 0u) ? ((rng_u32(&rng) & 0x1FFFFFu) | 1u) : 0u;
            int brc = phon_ota_begin(img_sz, (uint16_t)rng_u32(&rng), sha, sig);
            CHECK_TRUE(brc != PHON_OK, "Forged random signature must ALWAYS fail ota_begin");
        }

        const uint32_t off = rng_u32(&rng);
        const uint32_t wlen = (rng_u32(&rng) % sizeof(buf)) + 1u;
        fill_rand(&rng, buf, wlen);
        if ((it & 31u) == 0u) {
            phon_sim_flash_ignore_next_write(PHON_FLASH_BANK2_PAYLOAD_ADDR + (off & 0x0FFFu));
        }
        (void)phon_ota_write_chunk(off, buf, wlen);
        (void)phon_ota_finalize_start();
        (void)phon_ota_finalize_status();

        /* Assert VM (0x1F5000) & ANCIF (0x1FE000) never modified by fuzzed OTA calls */
        CHECK_TRUE(phon_sim_flash_get_erase_count(PHON_FLASH_VM_ADDR) == 0u,
                   "VM sector never erased during OTA fuzz");
        CHECK_TRUE(phon_sim_flash_get_erase_count(PHON_FLASH_ANCIF_ADDR) == 0u,
                   "ANCIF sector never erased during OTA fuzz");
    }
}

static void fuzz_ir_loader_20k(void)
{
    rng64_t rng = { 0x13572468ACE02468ULL };
    static float out_l[PHON_IR_MAX_TAPS];
    static float out_r[PHON_IR_MAX_TAPS];
    uint8_t buf[512];

    for (uint32_t it = 0u; it < 20000u; it++) {
        const size_t n = (size_t)(rng_u32(&rng) % sizeof(buf));
        fill_rand(&rng, buf, n);
        /* Frequently start with RIFF/WAVE skeleton + mutated fmt/data chunk sizes */
        if (n >= 44u && (it & 3u) != 3u) {
            memcpy(buf, "RIFF", 4u);
            memcpy(buf + 8, "WAVEfmt ", 8u);
            if ((it & 1u) == 0u) {
                const uint16_t fmt = (uint16_t)((it & 4u) ? 3u : 1u);
                const uint16_t ch = (uint16_t)(rng_u32(&rng) % 5u);
                const uint32_t sr = (rng_u32(&rng) & 1u) ? 48000u : rng_u32(&rng);
                const uint16_t bits = (uint16_t)((rng_u32(&rng) % 5u) * 8u);
                memcpy(buf + 20, &fmt, 2u);
                memcpy(buf + 22, &ch, 2u);
                memcpy(buf + 24, &sr, 4u);
                memcpy(buf + 34, &bits, 2u);
            }
            if ((it & 8u) == 0u) {
                memcpy(buf + 36, "data", 4u);
            }
        }

        phon_ir_info_t info;
        memset(&info, 0, sizeof(info));
        memset(out_l, 0, sizeof(out_l));
        memset(out_r, 0, sizeof(out_r));

        int rc = phon_ir_load_wav_buffer(buf, n, out_l, out_r, PHON_IR_MAX_TAPS,
                                        (it & 1u) != 0u, 0.0f, &info);
        if (rc == 0) {
            CHECK_TRUE(info.loaded_taps <= PHON_IR_MAX_TAPS, "loaded_taps <= 1024");
            for (uint16_t i = 0u; i < info.loaded_taps; i++) {
                CHECK_TRUE(isfinite(out_l[i]) && isfinite(out_r[i]), "loaded IR taps must be finite");
            }
        }

        /* Also exercise byte-at-a-time chunked RIFF + raw PCM feeds */
        if ((it & 7u) == 0u && n > 0u) {
            phon_ir_loader_t ld;
            if ((it & 16u) == 0u) {
                if (phon_ir_loader_init_wav(&ld, out_l, out_r, PHON_IR_MAX_TAPS) == 0) {
                    size_t off = 0u;
                    int frc = 0;
                    while (off < n && frc == 0) {
                        size_t step = (size_t)((rng_u32(&rng) % 13u) + 1u);
                        if (step > n - off) { step = n - off; }
                        frc = phon_ir_loader_feed(&ld, &buf[off], step);
                        off += step;
                    }
                    if (frc == 0 && phon_ir_loader_finish(&ld, true, 0.0f, &info) == 0) {
                        for (uint16_t i = 0u; i < info.loaded_taps; i++) {
                            CHECK_TRUE(isfinite(out_l[i]) && isfinite(out_r[i]), "streamed IR finite");
                        }
                    }
                }
            } else {
                const phon_ir_sample_fmt_t fmt = (phon_ir_sample_fmt_t)(rng_u32(&rng) % 4u);
                const uint8_t ch = (uint8_t)(rng_u32(&rng) % 4u);
                if (phon_ir_loader_init_pcm(&ld, fmt, ch, 48000u, out_l, out_r, 256u) == 0) {
                    if (phon_ir_loader_feed(&ld, buf, n) == 0 &&
                        phon_ir_loader_finish(&ld, true, 0.0f, &info) == 0) {
                        for (uint16_t i = 0u; i < info.loaded_taps; i++) {
                            CHECK_TRUE(isfinite(out_l[i]) && isfinite(out_r[i]), "raw PCM IR finite");
                        }
                    }
                }
            }
        }
    }
}

int main(void)
{
    fuzz_gatt_router_20k();
    fuzz_ota_and_tentative_10k();
    fuzz_ir_loader_20k();
    if (g_failures == 0) {
        printf("[PASS] test_fuzz_parsers (50,000 mutations under ASan+UBSan)\n");
        return 0;
    }
    fprintf(stderr, "[FAIL] test_fuzz_parsers: %d failure(s)\n", g_failures);
    return 1;
}
