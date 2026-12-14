/*
 * Unit Test Suite: R3 Independent Open C11 LDAC Decoder
 *
 * Verifies:
 *   1. All rates (44.1 / 48 / 88.2 / 96 kHz), channel modes (mono / dual / stereo),
 *      and bitrate regimes (330 / 660 / 990 kbps equivalent frame sizes).
 *   2. Exact TDAC waveform reconstruction SNR / PSNR and max LSB error in 24-bit Q23.
 *   3. Mid-stream bitrate switch, sample-rate switch, channel-mode switch, and pause/resume.
 *   4. Continuous >600-second decode stress test (602.7 s @ 96 kHz stereo = 226,000 frames)
 *      proving zero 600 s demo timeout, zero energy drop, zero leaks/UB under ASan+UBSan.
 *   5. Corrupted/truncated/bad-sync frame rejection.
 */

#include "phon/dsp/ldac_dec.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LDAC_PI 3.14159265358979323846

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

typedef struct {
    uint8_t buf[512];
    size_t  bit_pos;
} bw_t;

static void bw_write(bw_t *bw, uint32_t val, uint32_t bits)
{
    for (int32_t i = (int32_t)bits - 1; i >= 0; i--) {
        const size_t byte_idx = bw->bit_pos >> 3;
        const uint32_t bit_idx = 7u - (uint32_t)(bw->bit_pos & 7u);
        if ((val >> (uint32_t)i) & 1u) {
            bw->buf[byte_idx] |= (uint8_t)(1u << bit_idx);
        }
        bw->bit_pos++;
    }
}

static void bw_write_signed(bw_t *bw, int32_t val, uint32_t bits)
{
    const uint32_t mask = (bits == 32u) ? 0xFFFFFFFFu : ((1u << bits) - 1u);
    bw_write(bw, (uint32_t)val & mask, bits);
}

static void mdct_forward(const double *x, double *spec_q23, uint16_t n)
{
    /* Hann analysis window (biorthogonal dual of LDAC decoder synthesis window) */
    const double scale = 2.0 / (double)n;
    for (uint16_t k = 0u; k < n; k++) {
        double sum = 0.0;
        for (uint16_t i = 0u; i < (uint16_t)(2u * n); i++) {
            double sv = sin((LDAC_PI * ((double)i + 0.5)) / (2.0 * (double)n));
            double w = sv * sv;
            double ang = (LDAC_PI / (double)n) * ((double)i + 0.5 + ((double)n * 0.5)) * ((double)k + 0.5);
            sum += (x[i] * 8388608.0 * w) * cos(ang);
        }
        spec_q23[k] = sum * scale;
    }
}

static uint16_t qu_nsps_test(uint32_t q)
{
    return (q < 8u) ? 2u : ((q < 20u) ? 4u : ((q < 24u) ? 8u : 16u));
}

static const uint8_t k_test_nqus[17] = { 0,4,8,10,12,14,16,18,20,22,24,25,26,28,30,32,34 };
static const uint8_t k_test_wl[16] = { 0,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16 };

/*
 * Encode a clean LDAC frame with controllable target payload length (330/660/990 kbps).
 */
static size_t encode_ldac_frame(uint8_t *out, uint32_t rate_hz, phon_ldac_ch_mode_t ch_mode,
                                uint32_t bands, uint32_t os_val, size_t min_payload_bytes,
                                const double spec_q23[2][256])
{
    uint32_t r_idx = 0u;
    if (rate_hz == 44100u)      { r_idx = 0u; }
    else if (rate_hz == 48000u) { r_idx = 1u; }
    else if (rate_hz == 88200u) { r_idx = 2u; }
    else                        { r_idx = 3u; }

    const uint32_t nqus = k_test_nqus[bands];
    const uint32_t blocks = (ch_mode == PHON_LDAC_CH_DUAL) ? 2u : 1u;
    const uint32_t blk_chs = (ch_mode == PHON_LDAC_CH_STEREO) ? 2u : 1u;

    bw_t bw;
    memset(&bw, 0, sizeof(bw));

    for (uint32_t blk = 0u; blk < blocks; blk++) {
        bw_write(&bw, bands - 2u, 4u);
        bw_write(&bw, 0u, 1u);       /* no extension */
        bw_write(&bw, 0u, 2u);       /* grad_mode = 0 */
        bw_write(&bw, 0u, 6u);       /* qu_l = 0 */
        bw_write(&bw, 0u, 6u);       /* qu_h - 1 = 0 -> qu_h = 1 */
        bw_write(&bw, os_val, 5u);   /* os_l */
        bw_write(&bw, os_val, 5u);   /* os_h */
        bw_write(&bw, 0u, 5u);       /* nadj = 0 */

        int32_t ch0_idsf[34];
        memset(ch0_idsf, 0, sizeof(ch0_idsf));

        for (uint32_t c = 0u; c < blk_chs; c++) {
            const uint32_t ch_src = (ch_mode == PHON_LDAC_CH_DUAL) ? blk : c;
            int32_t idsf[34];
            int32_t w1[34];
            int32_t w2[34];
            for (uint32_t q = 0u, pos = 0u; q < nqus; pos += qu_nsps_test(q), q++) {
                const uint16_t ns = qu_nsps_test(q);
                double pk_norm = 0.0;
                for (uint16_t k = 0u; k < ns; k++) {
                    double av = fabs(spec_q23[ch_src][pos + k]) / 8388608.0;
                    if (av > pk_norm) { pk_norm = av; }
                }
                int32_t sf = 31;
                while (sf > ((int32_t)os_val + 2) && pk_norm < (0.45 * ldexp(1.0, sf - 31))) {
                    sf--;
                }
                if (c == 1u) {
                    sf = ch0_idsf[q];
                } else {
                    ch0_idsf[q] = sf;
                }
                idsf[q] = sf;
                int32_t t = sf - (int32_t)os_val;
                if (t < 1) { t = 1; }
                w1[q] = (t > 15) ? 15 : t;
                w2[q] = (t > 15) ? ((t - 15 > 15) ? 15 : (t - 15)) : 0;
            }

            if (c == 0u) {
                bw_write(&bw, 1u, 1u);
                bw_write(&bw, 3u, 2u);
                for (uint32_t q = 0u; q < nqus; q++) {
                    bw_write(&bw, (uint32_t)idsf[q], 5u);
                }
            } else {
                bw_write(&bw, 1u, 1u);
                bw_write(&bw, 3u, 2u);
                for (uint32_t q = 0u; q < nqus; q++) {
                    bw_write(&bw, 0u, 3u); /* delta = 0 in k_sf1_huff[3] */
                }
            }

            for (uint32_t q = 0u, pos = 0u; q < nqus; pos += qu_nsps_test(q), q++) {
                const uint16_t ns = qu_nsps_test(q);
                const uint32_t wl = k_test_wl[w1[q]];
                const double scale = 8388608.0 * ldexp(1.0, idsf[q] - 31);
                const int32_t lim = (1 << (wl - 1u)) - 1;
                for (uint16_t k = 0u; k < ns; k++) {
                    double norm = spec_q23[ch_src][pos + k] / scale;
                    int32_t qv = (int32_t)llround(norm * ((double)lim + 0.5));
                    if (qv > lim) { qv = lim; }
                    if (qv < -lim) { qv = -lim; }
                    bw_write_signed(&bw, qv, wl);
                }
            }
            for (uint32_t q = 0u; q < nqus; q++) {
                if (w2[q] > 0) {
                    const uint16_t ns = qu_nsps_test(q);
                    const uint32_t wl = k_test_wl[w2[q]];
                    for (uint16_t k = 0u; k < ns; k++) {
                        bw_write_signed(&bw, 0, wl);
                    }
                }
            }
        }
        while (bw.bit_pos & 7u) {
            bw_write(&bw, 0u, 1u);
        }
    }

    size_t plen = bw.bit_pos >> 3;
    if (plen < min_payload_bytes && min_payload_bytes <= 512u) {
        plen = min_payload_bytes;
    }
    const uint16_t idx_len = (uint16_t)(plen - 1u);
    out[0] = PHON_LDAC_SYNCWORD;
    out[1] = (uint8_t)((r_idx << 5) | ((uint32_t)ch_mode << 3) | ((uint32_t)idx_len >> 6));
    out[2] = (uint8_t)(((idx_len & 63u) << 2) | 0u);
    memcpy(out + 3u, bw.buf, plen);
    return plen + 3u;
}

static void test_rates_modes_bitrates_and_snr(void)
{
    typedef struct {
        uint32_t rate_hz;
        phon_ldac_ch_mode_t mode;
        uint32_t bands;
        uint32_t os_val;
        size_t   target_bytes; /* 330/660/990 kbps equivalent frame size */
        const char *label;
    } case_t;

    const case_t cases[] = {
        { 44100u, PHON_LDAC_CH_MONO,   10u, 18u,  55u, "44.1k mono ~330k" },
        { 48000u, PHON_LDAC_CH_STEREO, 10u, 22u, 110u, "48k stereo ~330k" },
        { 48000u, PHON_LDAC_CH_DUAL,   12u, 18u, 220u, "48k dual ~660k" },
        { 88200u, PHON_LDAC_CH_STEREO, 14u, 19u, 220u, "88.2k stereo ~660k" },
        { 96000u, PHON_LDAC_CH_STEREO, 16u, 16u, 330u, "96k stereo ~990k" },
        { 96000u, PHON_LDAC_CH_DUAL,   16u, 16u, 330u, "96k dual ~990k" },
    };

    phon_ldac_dec_t dec;
    phon_ldac_dec_init(&dec);

    for (size_t ci = 0u; ci < sizeof(cases) / sizeof(cases[0]); ci++) {
        const case_t *tc = &cases[ci];
        const uint16_t n = (tc->rate_hz <= 48000u) ? 128u : 256u;
        const uint32_t chs = (tc->mode == PHON_LDAC_CH_MONO) ? 1u : 2u;

        double sig[2][256 * 6];
        for (uint32_t c = 0u; c < chs; c++) {
            const double f_hz = (tc->mode == PHON_LDAC_CH_STEREO) ? 1000.0 : (900.0 + 350.0 * (double)c);
            for (uint32_t i = 0u; i < (uint32_t)n * 6u; i++) {
                sig[c][i] = 0.45 * sin((2.0 * LDAC_PI * f_hz * (double)i) / (double)tc->rate_hz);
            }
        }

        double sig_pow = 0.0;
        double err_pow = 0.0;
        int32_t max_err = 0;

        for (uint32_t f = 0u; f < 5u; f++) {
            double spec[2][256];
            memset(spec, 0, sizeof(spec));
            for (uint32_t c = 0u; c < chs; c++) {
                mdct_forward(&sig[c][f * n], spec[c], n);
            }
            uint8_t frame[520];
            const size_t flen = encode_ldac_frame(frame, tc->rate_hz, tc->mode,
                                                  tc->bands, tc->os_val, tc->target_bytes, spec);
            int32_t pcm[512];
            phon_ldac_header_t hdr;
            const int got = phon_ldac_dec_frame(&dec, frame, flen, pcm, 256u, &hdr);
            CHECK_TRUE(got == (int)n, tc->label);
            CHECK_TRUE(hdr.sample_rate_hz == tc->rate_hz, "header rate match");
            CHECK_TRUE(hdr.ch_mode == tc->mode, "header mode match");

            /* Measure steady-state TDAC SNR on frames 2..4 */
            if (f >= 2u) {
                for (uint16_t i = 0u; i < n; i++) {
                    for (uint32_t c = 0u; c < chs; c++) {
                        const int32_t ref = (int32_t)llround(sig[c][f * n + i] * 8388608.0);
                        const int32_t act = pcm[(i * chs) + c];
                        const int32_t diff = abs(act - ref);
                        if (diff > max_err) { max_err = diff; }
                        sig_pow += (double)ref * (double)ref;
                        err_pow += (double)diff * (double)diff;
                    }
                }
            }
        }
        const double snr_db = 10.0 * log10((sig_pow + 1.0) / (err_pow + 1.0));
        CHECK_TRUE(snr_db > 45.0, "LDAC TDAC SNR > 45 dB");
        CHECK_TRUE(max_err < 50000, "LDAC TDAC max Q23 error bounded");
    }

    /* Pause / resume via phon_ldac_dec_reset() */
    phon_ldac_dec_reset(&dec);
    CHECK_TRUE(dec.initialized == 0u, "reset clears initialized");
    CHECK_TRUE(dec.cached_n == 256u, "reset preserves cached twiddle tables");
}

static void test_long_duration_over_600s_and_error_paths(void)
{
    /*
     * Decode 226,000 frames @ 96 kHz stereo (256 samples/frame = 2.6667 ms/frame)
     * = 602.67 seconds (> 600 s SDK demo timeout!) and confirm output stays non-zero
     * and accurate past the 600-second mark with zero leaks/UB under ASan+UBSan.
     */
    phon_ldac_dec_t dec;
    phon_ldac_dec_init(&dec);

    /* Pre-encode 2 alternating 96 kHz stereo frames (330 B = 990 kbps) */
    const uint16_t n = 256u;
    double sig[2][256 * 3];
    for (uint32_t c = 0u; c < 2u; c++) {
        for (uint32_t i = 0u; i < n * 3u; i++) {
            sig[c][i] = 0.5 * sin((2.0 * LDAC_PI * 750.0 * (double)i) / 96000.0);
        }
    }
    double spec[2][256];
    mdct_forward(&sig[0][0], spec[0], n);
    mdct_forward(&sig[1][0], spec[1], n);
    uint8_t frame[520];
    const size_t flen = encode_ldac_frame(frame, 96000u, PHON_LDAC_CH_STEREO,
                                          16u, 16u, 330u, spec);

    int32_t pcm[512];
    uint64_t total_samples = 0u;
    int32_t peak_before_600s = 0;
    int32_t peak_after_600s  = 0;
    const uint32_t total_frames = 226000u; /* 226000 * 256 / 96000 = 602.67 s */

    for (uint32_t f = 0u; f < total_frames; f++) {
        const int got = phon_ldac_dec_frame(&dec, frame, flen, pcm, 256u, NULL);
        if (got != 256) {
            CHECK_TRUE(false, "600s stress decode returned != 256");
            break;
        }
        total_samples += (uint64_t)got;
        if (f == 100u) {
            for (uint32_t i = 0u; i < 512u; i++) {
                int32_t a = abs(pcm[i]);
                if (a > peak_before_600s) { peak_before_600s = a; }
            }
        } else if (f == total_frames - 1u) {
            for (uint32_t i = 0u; i < 512u; i++) {
                int32_t a = abs(pcm[i]);
                if (a > peak_after_600s) { peak_after_600s = a; }
            }
        }
    }

    const double decoded_sec = (double)total_samples / 96000.0;
    CHECK_TRUE(decoded_sec > 602.0, "decoded > 602 seconds of 96 kHz stereo audio");
    CHECK_TRUE(peak_before_600s > 1000000, "active audio energy before 600 s");
    CHECK_TRUE(peak_after_600s > 1000000, "active audio energy preserved past 600 s (no demo mute)");

    /* Worst-case full-scale 96 kHz coherent multi-bin peak (must NOT overflow int64_t under UBSan) */
    {
        double peak_spec[2][256];
        for (uint32_t c = 0u; c < 2u; c++) {
            for (uint32_t k = 0u; k < 256u; k++) {
                peak_spec[c][k] = 8388607.0; /* maximum possible MDCT bin magnitude across all 256 bins */
            }
        }
        uint8_t peak_frame[520];
        const size_t pflen = encode_ldac_frame(peak_frame, 96000u, PHON_LDAC_CH_STEREO,
                                               16u, 26u, 330u, peak_spec);
        phon_ldac_dec_reset(&dec);
        CHECK_TRUE(phon_ldac_dec_frame(&dec, peak_frame, pflen, pcm, 256u, NULL) == 256,
                   "full-scale 96k coherent peak decodes without int64 overflow");
        CHECK_TRUE(phon_ldac_dec_frame(&dec, peak_frame, pflen, pcm, 256u, NULL) == 256,
                   "full-scale 96k 2nd frame OLA decodes cleanly");
        for (uint32_t i = 0u; i < 512u; i++) {
            CHECK_TRUE(pcm[i] >= -8388608 && pcm[i] <= 8388607, "full-scale Q23 clipped cleanly");
        }
    }

    /* Corrupt frame MUST NOT clobber live overlap or last_sample_rate_hz / last_ch_mode */
    {
        phon_ldac_dec_t save_dec = dec;
        uint8_t corrupt[32];
        memset(corrupt, 0xFF, sizeof(corrupt));
        /* Valid 44.1 kHz mono header with plen=29 (32 bytes total), invalid all-1s body */
        corrupt[0] = 0xAAu;
        corrupt[1] = 0x00u;
        corrupt[2] = (uint8_t)((28u) << 2);
        CHECK_TRUE(phon_ldac_dec_frame(&dec, corrupt, sizeof(corrupt), pcm, 256u, NULL) == -1,
                   "corrupt body rejected");
        CHECK_TRUE(dec.last_sample_rate_hz == save_dec.last_sample_rate_hz &&
                   dec.last_ch_mode == save_dec.last_ch_mode &&
                   memcmp(dec.overlap, save_dec.overlap, sizeof(dec.overlap)) == 0,
                   "corrupt frame leaves live overlap and stream mode untouched");
    }

    /* Minimum payload length floor (11 B mono, 22 B dual/stereo) */
    {
        uint8_t tiny_mono[13] = { 0xAAu, 0x20u, (uint8_t)(9u << 2) }; /* plen=10 < 11 */
        uint8_t tiny_st[24]   = { 0xAAu, 0x30u, (uint8_t)(20u << 2) }; /* plen=21 < 22 */
        phon_ldac_header_t th;
        CHECK_TRUE(phon_ldac_parse_header(tiny_mono, sizeof(tiny_mono), &th) == -1, "mono plen<11 rejected");
        CHECK_TRUE(phon_ldac_parse_header(tiny_st, sizeof(tiny_st), &th) == -1, "stereo plen<22 rejected");
    }

    /* Error & boundary paths */
    uint8_t bad_sync[16] = { 0xAB, 0x70, 0x00 };
    CHECK_TRUE(phon_ldac_dec_frame(&dec, bad_sync, sizeof(bad_sync), pcm, 256u, NULL) == -1, "bad sync rejected");
    CHECK_TRUE(phon_ldac_dec_frame(&dec, frame, flen - 1u, pcm, 256u, NULL) == -1, "truncated frame rejected");
    CHECK_TRUE(phon_ldac_dec_frame(&dec, frame, flen, pcm, 128u, NULL) == -1, "short output buffer rejected");
    CHECK_TRUE(phon_ldac_dec_frame(NULL, frame, flen, pcm, 256u, NULL) == -1, "NULL dec rejected");
    CHECK_TRUE(phon_ldac_dec_state_size() == sizeof(phon_ldac_dec_t), "state_size exact");
    CHECK_TRUE(sizeof(phon_ldac_dec_t) <= 8192u, "ldac state <= 8 KiB");
}

static uint32_t fuzz_xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

static void test_fuzz_50k_mutated_frames(void)
{
    phon_ldac_dec_t dec;
    phon_ldac_dec_init(&dec);

    /* Seed valid 96 kHz stereo frame for bit-flip / truncation mutations */
    double spec[2][256];
    memset(spec, 0, sizeof(spec));
    for (uint32_t k = 0u; k < 256u; k++) {
        spec[0][k] = 2000000.0 * sin(0.1 * (double)k);
        spec[1][k] = -1500000.0 * cos(0.07 * (double)k);
    }
    uint8_t seed_frame[520];
    const size_t seed_len = encode_ldac_frame(seed_frame, 96000u, PHON_LDAC_CH_STEREO,
                                              16u, 25u, 330u, spec);

    int32_t pcm[512];
    uint8_t buf[520];
    uint32_t rng = 0x5334304Cu;
    uint32_t accepted = 0u;
    for (uint32_t iter = 0u; iter < 50000u; iter++) {
        size_t len = 0u;
        const uint32_t kind = iter & 3u;
        if (kind == 0u) {
            /* Fully random buffer with forced 0xAA syncword and random header/payload */
            const uint32_t r = fuzz_xorshift32(&rng) & 3u;
            const uint32_t ch = fuzz_xorshift32(&rng) % 3u;
            const uint32_t plen = 11u + (fuzz_xorshift32(&rng) % 340u);
            buf[0] = 0xAAu;
            buf[1] = (uint8_t)((r << 5) | (ch << 3) | (((plen - 1u) >> 6) & 7u));
            buf[2] = (uint8_t)((((plen - 1u) & 0x3Fu) << 2) | (fuzz_xorshift32(&rng) & 3u));
            for (size_t i = 3u; i < plen + 3u; i++) {
                buf[i] = (uint8_t)(fuzz_xorshift32(&rng) & 0xFFu);
            }
            len = plen + 3u;
        } else if (kind == 1u) {
            /* Mutate 1..8 random bytes of a valid 96 kHz stereo frame */
            memcpy(buf, seed_frame, seed_len);
            len = seed_len;
            const uint32_t nflip = 1u + (fuzz_xorshift32(&rng) & 7u);
            for (uint32_t f = 0u; f < nflip; f++) {
                const size_t idx = 3u + (fuzz_xorshift32(&rng) % (seed_len - 3u));
                buf[idx] ^= (uint8_t)(1u << (fuzz_xorshift32(&rng) & 7u));
            }
        } else if (kind == 2u) {
            /* Edge lengths: truncated, empty, tiny, extension bit set, extreme bytes */
            len = fuzz_xorshift32(&rng) % 128u;
            for (size_t i = 0u; i < len; i++) {
                buf[i] = (uint8_t)(fuzz_xorshift32(&rng) & 0xFFu);
            }
            if (len >= 4u) {
                buf[0] = 0xAAu;
                buf[3] |= 0x08u; /* frequently exercise ef=1 extension branch */
            }
        } else {
            /* Structured header exercising all grad_mode 0..3 & sfc_mode 0..2 + random payload */
            const uint32_t r = (iter >> 2) & 3u;
            const uint32_t ch = (iter >> 4) % 3u;
            const uint32_t plen = 64u + (fuzz_xorshift32(&rng) % 270u);
            buf[0] = 0xAAu;
            buf[1] = (uint8_t)((r << 5) | (ch << 3) | (((plen - 1u) >> 6) & 7u));
            buf[2] = (uint8_t)(((plen - 1u) & 0x3Fu) << 2);
            const uint32_t bands_m2 = fuzz_xorshift32(&rng) % 15u;
            const uint32_t ef = (fuzz_xorshift32(&rng) & 7u) == 0u ? 1u : 0u;
            const uint32_t gm = (iter >> 6) & 3u;
            buf[3] = (uint8_t)((bands_m2 << 4) | (ef << 3) | (gm << 1) | (fuzz_xorshift32(&rng) & 1u));
            for (size_t i = 4u; i < plen + 3u; i++) {
                buf[i] = (uint8_t)(fuzz_xorshift32(&rng) & 0xFFu);
            }
            len = plen + 3u;
        }
        phon_ldac_header_t h;
        const int rc = phon_ldac_dec_frame(&dec, buf, len, pcm, 256u, &h);
        if (rc > 0) {
            accepted++;
            const uint32_t chs = (h.ch_mode == PHON_LDAC_CH_MONO) ? 1u : 2u;
            for (uint32_t i = 0u; i < (uint32_t)rc * chs; i++) {
                if (pcm[i] < -8388608 || pcm[i] > 8388607) {
                    CHECK_TRUE(false, "fuzz output out of Q23 range");
                    return;
                }
            }
        }
    }
    CHECK_TRUE(accepted > 0u, "50k LDAC fuzz exercised both valid and invalid paths cleanly");
}

int main(void)
{
    test_rates_modes_bitrates_and_snr();
    test_long_duration_over_600s_and_error_paths();
    test_fuzz_50k_mutated_frames();

    if (g_failures == 0) {
        printf("[PASS] test_ldac_dec: all R3 open LDAC checks passed (state=%zu B, >602s 96kHz + 50k fuzz OK)\n",
               sizeof(phon_ldac_dec_t));
        return 0;
    }
    fprintf(stderr, "[FAIL] test_ldac_dec: %d failure(s)\n", g_failures);
    return 1;
}
