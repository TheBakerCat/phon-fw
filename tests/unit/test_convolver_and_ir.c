/*
 * Unit Test Suite: Short Partitioned Stereo UPOLS Convolver & .WAV/.IRS Loader (C4)
 */

#include "phon/dsp/convolver.h"
#include "phon/dsp/ir_loader.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI_D 3.14159265358979323846
#define TEST_FS   48000u

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

#define CHECK_NEAR(actual, expected, tol, label)                                \
    do {                                                                        \
        double _a = (double)(actual);                                           \
        double _e = (double)(expected);                                         \
        double _d = fabs(_a - _e);                                              \
        if (!isfinite(_a) || _d > (double)(tol)) {                              \
            fprintf(stderr, "[FAIL] %s:%d: %s (got %.6f, exp %.6f)\n",          \
                    __FILE__, __LINE__, (label), _a, _e);                       \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8u) & 0xFFu);
    p[2] = (uint8_t)((v >> 16u) & 0xFFu);
    p[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

/* =========================================================================
 * 1. Built-in 512-pt Real FFT / IFFT Accuracy
 * ========================================================================= */
static void test_rfft512_accuracy(void)
{
    float buf[PHON_CONV_FFT_BUF_LEN];
    float orig[PHON_CONV_FFT_SIZE];

    /* Pure cosine at bin k=17 -> Re(X[17]) = 256, Im = 0 */
    for (uint32_t n = 0u; n < PHON_CONV_FFT_SIZE; n++) {
        buf[n] = (float)cos((2.0 * TEST_PI_D * 17.0 * (double)n) / 512.0);
    }
    phon_conv_rfft512_c11(buf);
    CHECK_NEAR(buf[2u * 17u],      256.0, 1.0e-3, "rfft512 cos bin 17 Re");
    CHECK_NEAR(buf[2u * 17u + 1u],   0.0, 1.0e-3, "rfft512 cos bin 17 Im");
    CHECK_NEAR(buf[0],               0.0, 1.0e-3, "rfft512 DC zero");
    CHECK_NEAR(buf[512],             0.0, 1.0e-3, "rfft512 Nyq zero");

    /* Pure DC (k=0 -> 512) + Nyquist ((-1)^n -> 512) + half-Nyquist (k=128) round-trip < 1e-5 */
    for (uint32_t n = 0u; n < PHON_CONV_FFT_SIZE; n++) {
        const float nyq  = ((n & 1u) == 0u) ? 0.35f : -0.35f;
        const float hnyq = ((n & 3u) == 0u) ? 0.25f : (((n & 3u) == 2u) ? -0.25f : 0.0f);
        orig[n] = -0.45f + nyq + hnyq;
        buf[n]  = orig[n];
    }
    buf[512] = 0.0f;
    buf[513] = 0.0f;
    phon_conv_rfft512_c11(buf);
    CHECK_NEAR(buf[0],   -0.45 * 512.0, 1.0e-3, "rfft512 pure DC bin");
    CHECK_NEAR(buf[512],  0.35 * 512.0, 1.0e-3, "rfft512 pure Nyquist bin");
    phon_conv_irfft512_c11(buf);
    double dc_nyq_err = 0.0;
    for (uint32_t n = 0u; n < PHON_CONV_FFT_SIZE; n++) {
        double d = fabs((double)buf[n] - (double)orig[n]);
        if (d > dc_nyq_err) dc_nyq_err = d;
    }
    CHECK_TRUE(dc_nyq_err < 1.0e-5, "rfft512/irfft512 DC+Nyquist round-trip < 1e-5");

    /* Complex broadband + PRNG + impulse signal round-trip (< 1e-5 across all 512 samples) */
    uint32_t rng = 0x12345678u;
    for (uint32_t n = 0u; n < PHON_CONV_FFT_SIZE; n++) {
        rng = rng * 1664525u + 1013904223u;
        const float noise = ((float)(int32_t)rng * (1.0f / 2147483648.0f)) * 0.2f;
        orig[n] = 0.15f +
                  0.10f * ((n & 1u) == 0u ? 1.0f : -1.0f) +
                  0.35f * (float)sin(0.11 * (double)n) +
                  0.25f * (float)cos(0.73 * (double)n) +
                  noise +
                  ((n == 123u) ? 0.5f : 0.0f);
        buf[n] = orig[n];
    }
    buf[512] = 0.0f;
    buf[513] = 0.0f;
    phon_conv_rfft512_c11(buf);
    phon_conv_irfft512_c11(buf);
    double max_err = 0.0;
    for (uint32_t n = 0u; n < PHON_CONV_FFT_SIZE; n++) {
        double d = fabs((double)buf[n] - (double)orig[n]);
        if (d > max_err) max_err = d;
    }
    CHECK_TRUE(max_err < 1.0e-5, "rfft512/irfft512 broadband round-trip < 1e-5");
}

/* =========================================================================
 * 2. 1024-Tap Stereo UPOLS Exactness vs Direct Convolution + Unaligned Calls
 * ========================================================================= */
static void test_upols_1024_stereo_exactness(void)
{
    static phon_convolver_t conv;
    phon_convolver_cfg_t cfg;
    phon_convolver_default_cfg(&cfg);
    cfg.enabled = true;
    cfg.wet_mix = 1.0f;
    cfg.gain_db = 0.0f;
    CHECK_TRUE(phon_convolver_init(&conv, TEST_FS, &cfg) == 0, "conv init");

    /* 1024-tap asymmetric stereo IR with energy across all 4 partitions (0..1023) */
    float ir_l[PHON_CONV_MAX_TAPS];
    float ir_r[PHON_CONV_MAX_TAPS];
    memset(ir_l, 0, sizeof(ir_l));
    memset(ir_r, 0, sizeof(ir_r));
    ir_l[0]    =  0.50f;
    ir_l[137]  = -0.20f;
    ir_l[310]  =  0.25f; /* partition 1 */
    ir_l[612]  = -0.18f; /* partition 2 */
    ir_l[999]  =  0.15f; /* partition 3 */

    ir_r[0]    =  0.30f;
    ir_r[255]  =  0.22f; /* partition 0 boundary */
    ir_r[256]  = -0.22f; /* partition 1 boundary */
    ir_r[777]  =  0.25f; /* partition 3 */
    ir_r[1023] = -0.12f; /* last tap of partition 3 */

    CHECK_TRUE(phon_convolver_load_ir_f32(&conv, ir_l, ir_r, PHON_CONV_MAX_TAPS) == 0, "load 1024 IR");
    CHECK_TRUE(phon_convolver_is_loaded(&conv), "IR loaded");
    CHECK_TRUE(phon_convolver_get_ir_taps(&conv) == 1024u, "taps == 1024");
    CHECK_TRUE(phon_convolver_get_ir_channels(&conv) == 2u, "channels == 2");
    phon_convolver_reset(&conv); /* Snap ramp to steady 1.0 for exact numeric comparison */

    enum { TOTAL = 3072 };
    static float in_l[TOTAL], in_r[TOTAL];
    static float out_l[TOTAL], out_r[TOTAL];
    for (uint32_t n = 0u; n < TOTAL; n++) {
        in_l[n]  = 0.35f * (float)sin(0.07 * (double)n) + 0.2f * (float)cos(0.41 * (double)n);
        in_r[n]  = 0.30f * (float)cos(0.13 * (double)n) - 0.2f * (float)sin(0.53 * (double)n);
        out_l[n] = in_l[n];
        out_r[n] = in_r[n];
    }

    /* Stream in irregular non-power-of-two chunk sizes to test block buffering */
    const uint32_t chunks[5] = { 13u, 77u, 256u, 500u, 91u };
    uint32_t off = 0u;
    uint32_t ci  = 0u;
    while (off < TOTAL) {
        uint32_t n = chunks[ci % 5u];
        if (off + n > TOTAL) n = TOTAL - off;
        CHECK_TRUE(phon_convolver_process_f32(&conv, &out_l[off], &out_r[off], n) == 0, "process chunk");
        off += n;
        ci++;
    }

    /* Verify steady-state output [1280..TOTAL) against direct time-domain convolution */
    double max_err_l = 0.0, max_err_r = 0.0;
    for (uint32_t n = 1280u; n < TOTAL; n++) {
        const uint32_t src_n = n - PHON_CONV_BLOCK_SIZE; /* B=256 UPOLS block latency */
        double ref_l = 0.0, ref_r = 0.0;
        for (uint32_t k = 0u; k < PHON_CONV_MAX_TAPS; k++) {
            ref_l += (double)ir_l[k] * (double)in_l[src_n - k];
            ref_r += (double)ir_r[k] * (double)in_r[src_n - k];
        }
        double el = fabs((double)out_l[n] - ref_l);
        double er = fabs((double)out_r[n] - ref_r);
        if (el > max_err_l) max_err_l = el;
        if (er > max_err_r) max_err_r = er;
    }
    CHECK_TRUE(max_err_l < 1.5e-3, "1024-tap UPOLS Left matches direct convolution");
    CHECK_TRUE(max_err_r < 1.5e-3, "1024-tap UPOLS Right matches direct convolution");
}

/* =========================================================================
 * 3. Hardware FFT Callback + Busy-Mutex Fallback + Wet/Dry & Click-Free Bypass
 * ========================================================================= */
typedef struct {
    uint32_t rfft_calls;
    uint32_t irfft_calls;
    uint32_t busy_count;
    bool     simulate_busy;
} mock_hw_fft_ctx_t;

static int mock_rfft(void *ctx, float buf[PHON_CONV_FFT_BUF_LEN])
{
    mock_hw_fft_ctx_t *m = (mock_hw_fft_ctx_t *)ctx;
    m->rfft_calls++;
    if (m->simulate_busy && (m->rfft_calls & 1u) != 0u) {
        m->busy_count++;
        return -16; /* Simulate AAC/FFT mutex busy -> fallback */
    }
    phon_conv_rfft512_c11(buf);
    return 0;
}

static int mock_irfft(void *ctx, float buf[PHON_CONV_FFT_BUF_LEN])
{
    mock_hw_fft_ctx_t *m = (mock_hw_fft_ctx_t *)ctx;
    m->irfft_calls++;
    if (m->simulate_busy && (m->irfft_calls & 1u) != 0u) {
        m->busy_count++;
        return -16;
    }
    phon_conv_irfft512_c11(buf);
    return 0;
}

static void test_hw_fft_callback_wet_dry_and_bypass(void)
{
    static phon_convolver_t conv;
    phon_convolver_cfg_t cfg;
    phon_convolver_default_cfg(&cfg);
    cfg.enabled = true;
    cfg.wet_mix = 0.5f;
    cfg.gain_db = 0.0f;
    CHECK_TRUE(phon_convolver_init(&conv, TEST_FS, &cfg) == 0, "conv init cb");

    mock_hw_fft_ctx_t mctx;
    memset(&mctx, 0, sizeof(mctx));
    mctx.simulate_busy = true;
    phon_conv_fft_ops_t ops = { mock_rfft, mock_irfft, &mctx };
    CHECK_TRUE(phon_convolver_set_fft_ops(&conv, &ops) == 0, "set fft ops");

    /* Unit Dirac mono IR -> promoted to stereo */
    float dirac[64];
    memset(dirac, 0, sizeof(dirac));
    dirac[0] = 1.0f;
    CHECK_TRUE(phon_convolver_load_ir_f32(&conv, dirac, NULL, 64u) == 0, "load mono dirac");
    CHECK_TRUE(phon_convolver_get_ir_channels(&conv) == 1u, "mono channel reported");
    phon_convolver_reset(&conv);

    /* Phase-aligned 50/50 wet/dry on 2 kHz sine -> exact 0 dB (no comb filtering!) */
    enum { N = 2048 };
    float l[N], r[N];
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.5f * (float)sin((2.0 * TEST_PI_D * 2000.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_convolver_process_f32(&conv, l, r, N) == 0, "process with busy fallback");
    CHECK_TRUE(mctx.rfft_calls > 4u && mctx.irfft_calls > 4u && mctx.busy_count > 2u,
               "HW callback & fallback both exercised");

    double sq_in = 0.0, sq_out = 0.0;
    for (uint32_t n = 512u; n < N; n++) {
        double xi = 0.5 * sin((2.0 * TEST_PI_D * 2000.0 * (double)(n - PHON_CONV_BLOCK_SIZE)) / (double)TEST_FS);
        sq_in  += xi * xi;
        sq_out += (double)l[n] * (double)l[n];
    }
    double gain_db = 10.0 * log10(sq_out / sq_in);
    CHECK_NEAR(gain_db, 0.0, 0.05, "phase-aligned 50/50 wet/dry has 0 dB gain");

    /* Gain compensation -6 dB at 100% wet */
    cfg.wet_mix = 1.0f;
    cfg.gain_db = -6.0f;
    CHECK_TRUE(phon_convolver_set_cfg(&conv, &cfg) == 0, "set -6 dB gain");
    phon_convolver_reset(&conv);
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.5f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_convolver_process_f32(&conv, l, r, N) == 0, "process -6 dB");
    sq_in = 0.0; sq_out = 0.0;
    for (uint32_t n = 512u; n < N; n++) {
        double xi = 0.5 * sin((2.0 * TEST_PI_D * 1000.0 * (double)(n - PHON_CONV_BLOCK_SIZE)) / (double)TEST_FS);
        sq_in  += xi * xi;
        sq_out += (double)l[n] * (double)l[n];
    }
    CHECK_NEAR(10.0 * log10(sq_out / sq_in), -6.0, 0.05, "-6 dB wet gain compensation");

    /* Click-free disable -> ramps down -> enters exact zero-CPU bypass */
    cfg.enabled = false;
    CHECK_TRUE(phon_convolver_set_cfg(&conv, &cfg) == 0, "disable conv");
    for (uint32_t n = 0u; n < N; n++) {
        l[n] = 0.4f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS);
        r[n] = l[n];
    }
    CHECK_TRUE(phon_convolver_process_f32(&conv, l, r, N) == 0, "ramp down");
    const uint32_t calls_before = mctx.rfft_calls;
    float bx[4] = { 0.125f, -0.25f, 0.5f, -0.75f };
    float by[4] = { 0.125f, -0.25f, 0.5f, -0.75f };
    CHECK_TRUE(phon_convolver_process_f32(&conv, bx, by, 4u) == 0, "zero-CPU bypass");
    CHECK_TRUE(mctx.rfft_calls == calls_before, "bypass skips FFT completely");
    CHECK_TRUE(bx[0] == 0.125f && bx[3] == -0.75f, "bypass bit-exact passthrough");

    /* Zero-hole IR load priming: first 256 samples stay 100% unity dry, then ramp smoothly */
    cfg.enabled = true;
    cfg.wet_mix = 1.0f;
    cfg.gain_db = 0.0f;
    CHECK_TRUE(phon_convolver_set_cfg(&conv, &cfg) == 0, "re-enable conv for prime test");
    CHECK_TRUE(phon_convolver_load_ir_f32(&conv, dirac, NULL, 64u) == 0, "reload dirac without reset");
    float prime_ref[N];
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.5f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS);
        prime_ref[n] = x;
        l[n] = x;
        r[n] = x;
    }
    CHECK_TRUE(phon_convolver_process_f32(&conv, l, r, N) == 0, "process from fresh load_ir");
    double max_prime_err = 0.0;
    for (uint32_t n = 0u; n < PHON_CONV_BLOCK_SIZE; n++) {
        double e = fabs((double)l[n] - (double)prime_ref[n]);
        if (e > max_prime_err) max_prime_err = e;
    }
    CHECK_TRUE(max_prime_err < 1.0e-6, "convolver holds 100% unity dry during 256-sample prime (no audio hole)");
    phon_convolver_set_active(&conv, false);
    CHECK_TRUE(conv.active_target == 0.0f && !conv.cfg.enabled, "phon_convolver_set_active(false) sets ramp-down target");
}

/* =========================================================================
 * 4. Streaming .WAV / .IRS & Raw PCM Loader + Normalization
 * ========================================================================= */
static void test_ir_loader_formats_and_normalization(void)
{
    /* A. PCM16 stereo WAV with odd-sized JUNK metadata chunk, fed in 7-byte chunks */
    uint8_t wav16[128];
    memset(wav16, 0, sizeof(wav16));
    uint32_t p = 0u;
    memcpy(&wav16[p], "RIFF", 4u); p += 4u;
    wr_le32(&wav16[p], 88u);       p += 4u;
    memcpy(&wav16[p], "WAVE", 4u); p += 4u;
    /* Odd-length JUNK chunk (5 bytes + 1 pad byte) */
    memcpy(&wav16[p], "JUNK", 4u); p += 4u;
    wr_le32(&wav16[p], 5u);        p += 4u;
    p += 6u;
    /* fmt chunk (16 bytes, PCM16 stereo 48 kHz) */
    memcpy(&wav16[p], "fmt ", 4u); p += 4u;
    wr_le32(&wav16[p], 16u);       p += 4u;
    wr_le16(&wav16[p], 1u);        p += 2u; /* PCM */
    wr_le16(&wav16[p], 2u);        p += 2u; /* stereo */
    wr_le32(&wav16[p], 48000u);    p += 4u;
    wr_le32(&wav16[p], 48000u * 4u); p += 4u;
    wr_le16(&wav16[p], 4u);        p += 2u;
    wr_le16(&wav16[p], 16u);       p += 2u;
    /* data chunk: 4 stereo frames (16 bytes) */
    memcpy(&wav16[p], "data", 4u); p += 4u;
    wr_le32(&wav16[p], 16u);       p += 4u;
    wr_le16(&wav16[p], (uint16_t)(int16_t)16384);  p += 2u; /* L[0] = +0.5 */
    wr_le16(&wav16[p], (uint16_t)(int16_t)-8192);  p += 2u; /* R[0] = -0.25 */
    wr_le16(&wav16[p], (uint16_t)(int16_t)-16384); p += 2u; /* L[1] = -0.5 */
    wr_le16(&wav16[p], (uint16_t)(int16_t)8192);   p += 2u; /* R[1] = +0.25 */
    wr_le16(&wav16[p], 0u); p += 2u;
    wr_le16(&wav16[p], 0u); p += 2u;
    wr_le16(&wav16[p], 0u); p += 2u;
    wr_le16(&wav16[p], 0u); p += 2u;

    float out_l[PHON_IR_MAX_TAPS], out_r[PHON_IR_MAX_TAPS];
    phon_ir_loader_t ld;
    CHECK_TRUE(phon_ir_loader_init_wav(&ld, out_l, out_r, PHON_IR_MAX_TAPS) == 0, "init wav16");
    for (uint32_t off = 0u; off < p; off += 7u) {
        size_t chunk = ((p - off) < 7u) ? (p - off) : 7u;
        CHECK_TRUE(phon_ir_loader_feed(&ld, &wav16[off], chunk) == 0, "feed wav16 7B");
    }
    phon_ir_info_t info;
    CHECK_TRUE(phon_ir_loader_finish(&ld, false, 0.0f, &info) == 0, "finish wav16 raw");
    CHECK_TRUE(info.loaded_taps == 4u && info.source_channels == 2u &&
               info.sample_rate_hz == 48000u && info.sample_fmt == PHON_IR_SAMPLE_PCM16,
               "wav16 metadata exact");
    CHECK_NEAR(out_l[0],  0.50, 1e-4, "wav16 L[0]");
    CHECK_NEAR(out_r[0], -0.25, 1e-4, "wav16 R[0]");
    CHECK_NEAR(out_l[1], -0.50, 1e-4, "wav16 L[1]");
    CHECK_NEAR(out_r[1],  0.25, 1e-4, "wav16 R[1]");

    /* Stereo-linked normalization preserves 2:1 L/R balance & normalizes L2(L) to 1.0 */
    float scale = phon_ir_normalize_stereo(out_l, out_r, 4u, 0.0f, NULL);
    CHECK_NEAR(scale, sqrt(2.0), 1e-4, "stereo-linked L2 scale");
    CHECK_NEAR(fabs(out_l[0] / out_r[0]), 2.0, 1e-4, "L/R balance preserved");

    /* B. PCM24 mono .irs fed in 5-byte chunks -> mono-to-stereo promotion */
    uint8_t irs24[96];
    memset(irs24, 0, sizeof(irs24));
    p = 0u;
    memcpy(&irs24[p], "RIFF", 4u); p += 4u;
    wr_le32(&irs24[p], 42u);       p += 4u;
    memcpy(&irs24[p], "WAVE", 4u); p += 4u;
    memcpy(&irs24[p], "fmt ", 4u); p += 4u;
    wr_le32(&irs24[p], 16u);       p += 4u;
    wr_le16(&irs24[p], 1u);        p += 2u; /* PCM */
    wr_le16(&irs24[p], 1u);        p += 2u; /* mono */
    wr_le32(&irs24[p], 48000u);    p += 4u;
    wr_le32(&irs24[p], 48000u * 3u); p += 4u;
    wr_le16(&irs24[p], 3u);        p += 2u;
    wr_le16(&irs24[p], 24u);       p += 2u;
    memcpy(&irs24[p], "data", 4u); p += 4u;
    wr_le32(&irs24[p], 6u);        p += 4u;
    /* Sample 0: +0.25 = +0x200000; Sample 1: -0.5 = -0x400000 = 0xC00000 */
    irs24[p++] = 0x00u; irs24[p++] = 0x00u; irs24[p++] = 0x20u;
    irs24[p++] = 0x00u; irs24[p++] = 0x00u; irs24[p++] = 0xC0u;

    CHECK_TRUE(phon_ir_loader_init_wav(&ld, out_l, out_r, PHON_IR_MAX_TAPS) == 0, "init irs24");
    for (uint32_t off = 0u; off < p; off += 5u) {
        size_t chunk = ((p - off) < 5u) ? (p - off) : 5u;
        CHECK_TRUE(phon_ir_loader_feed(&ld, &irs24[off], chunk) == 0, "feed irs24 5B");
    }
    CHECK_TRUE(phon_ir_loader_finish(&ld, false, 0.0f, &info) == 0, "finish irs24");
    CHECK_TRUE(info.loaded_taps == 2u && info.source_channels == 1u &&
               info.sample_fmt == PHON_IR_SAMPLE_PCM24, "irs24 metadata");
    CHECK_NEAR(out_l[0],  0.25, 1e-5, "irs24 mono L[0]");
    CHECK_NEAR(out_l[1], -0.50, 1e-5, "irs24 mono L[1]");
    CHECK_NEAR(out_r[0],  0.25, 1e-5, "irs24 mono->stereo R[0]");
    CHECK_NEAR(out_r[1], -0.50, 1e-5, "irs24 mono->stereo R[1]");

    /* C. Float32 WAVE_FORMAT_EXTENSIBLE (.wav) via one-shot buffer + RMS normalization */
    uint8_t wavf32[128];
    memset(wavf32, 0, sizeof(wavf32));
    p = 0u;
    memcpy(&wavf32[p], "RIFF", 4u); p += 4u;
    wr_le32(&wavf32[p], 68u);       p += 4u;
    memcpy(&wavf32[p], "WAVE", 4u); p += 4u;
    memcpy(&wavf32[p], "fmt ", 4u); p += 4u;
    wr_le32(&wavf32[p], 40u);       p += 4u;
    wr_le16(&wavf32[p], 0xFFFEu);   p += 2u; /* EXTENSIBLE */
    wr_le16(&wavf32[p], 1u);        p += 2u; /* mono */
    wr_le32(&wavf32[p], 48000u);    p += 4u;
    wr_le32(&wavf32[p], 48000u * 4u); p += 4u;
    wr_le16(&wavf32[p], 4u);        p += 2u;
    wr_le16(&wavf32[p], 32u);       p += 2u;
    /* cbSize(2) + validBits(2) + chMask(4) + SubFormat(0x0003) at offset 24 of fmt */
    wr_le16(&wavf32[p + 8u], 3u);   p += 24u;
    memcpy(&wavf32[p], "data", 4u); p += 4u;
    wr_le32(&wavf32[p], 8u);        p += 4u;
    float f0 = 0.1f, f1 = 0.0f;
    memcpy(&wavf32[p], &f0, 4u);    p += 4u;
    memcpy(&wavf32[p], &f1, 4u);    p += 4u;

    CHECK_TRUE(phon_ir_load_wav_buffer(wavf32, p, out_l, out_r, PHON_IR_MAX_TAPS,
                                      true, 0.0f, &info) == 0, "load extensible f32");
    CHECK_TRUE(info.sample_fmt == PHON_IR_SAMPLE_F32 && info.loaded_taps == 2u, "f32 metadata");
    CHECK_NEAR(out_l[0], 1.0, 1e-4, "attenuated dirac normalized to 1.0");
    CHECK_NEAR(out_r[0], 1.0, 1e-4, "mono f32 promoted to R");

    /* D. Headerless raw PCM16 stream (GATT 0x16 fmt=0) + truncation at max_taps */
    uint8_t raw16[12];
    wr_le16(&raw16[0],  (uint16_t)(int16_t)32767);
    wr_le16(&raw16[2],  (uint16_t)(int16_t)-16384);
    wr_le16(&raw16[4],  (uint16_t)(int16_t)8192);
    wr_le16(&raw16[6],  (uint16_t)(int16_t)0);
    wr_le16(&raw16[8],  (uint16_t)(int16_t)4096);
    wr_le16(&raw16[10], (uint16_t)(int16_t)4096);
    CHECK_TRUE(phon_ir_loader_init_pcm(&ld, PHON_IR_SAMPLE_PCM16, 2u, 48000u,
                                      out_l, out_r, 2u) == 0, "init raw pcm16 max_taps=2");
    CHECK_TRUE(phon_ir_loader_feed(&ld, raw16, sizeof(raw16)) == 0, "feed raw pcm16");
    CHECK_TRUE(phon_ir_loader_finish(&ld, false, 0.0f, &info) == 0, "finish raw pcm16");
    CHECK_TRUE(info.loaded_taps == 2u, "cleanly truncated to max_taps=2");
    CHECK_NEAR(out_l[0], 32767.0 / 32768.0, 1e-4, "raw pcm16 L[0]");
    CHECK_NEAR(out_r[0], -0.5,              1e-4, "raw pcm16 R[0]");

    /* E. L1 DAC-overload safety guard on pathological 256-tap constant DC IR */
    for (uint16_t i = 0u; i < 256u; i++) {
        out_l[i] = 1.0f;
        out_r[i] = 1.0f;
    }
    (void)phon_ir_normalize_stereo(out_l, out_r, 256u, 0.0f, NULL);
    double sum_abs = 0.0;
    for (uint16_t i = 0u; i < 256u; i++) {
        sum_abs += fabs((double)out_l[i]);
    }
    CHECK_TRUE(sum_abs <= 4.001, "L1 DAC-overload guard caps sum(|h|) <= 4.0");

    /* F. Bad RIFF header cleanly rejected */
    const uint8_t bad[16] = "NOT_A_WAV_FILE!";
    CHECK_TRUE(phon_ir_load_wav_buffer(bad, sizeof(bad), out_l, out_r, 64u,
                                      true, 0.0f, &info) == PHON_IR_ERR_FORMAT,
               "reject invalid RIFF header");

    /* G. Unknown RIFF chunk with csize=UINT32_MAX must not wrap chunk_rem + pad_byte */
    const uint8_t u32max_chunk[20] = {
        'R', 'I', 'F', 'F', 12, 0, 0, 0, 'W', 'A', 'V', 'E',
        'J', 'U', 'N', 'K', 0xFFu, 0xFFu, 0xFFu, 0xFFu
    };
    CHECK_TRUE(phon_ir_load_wav_buffer(u32max_chunk, sizeof(u32max_chunk), out_l, out_r, 64u,
                                      true, 0.0f, &info) == PHON_IR_ERR_FORMAT,
               "reject UINT32_MAX RIFF chunk without pad wrap");
}

static void test_footprints(void)
{
    CHECK_TRUE(sizeof(phon_convolver_t) <= 24576u, "convolver struct <= 24 KiB");
    CHECK_TRUE(sizeof(phon_ir_loader_t) <= 256u,   "ir_loader struct <= 256 B");

    phon_convolver_cfg_t cfg = { .enabled = true, .wet_mix = 0.75f, .gain_db = -6.0f };
    float act_t = 0.0f, wet_t = 0.0f, gain_t = 0.0f;
    CHECK_TRUE(phon_convolver_stage_targets(&cfg, true, &act_t, &wet_t, &gain_t) == 0,
               "stage_targets enabled+loaded");
    CHECK_NEAR(act_t,  1.0,              1e-6, "stage_targets active=1");
    CHECK_NEAR(wet_t,  0.75,             1e-6, "stage_targets wet=0.75");
    CHECK_NEAR(gain_t, pow(10.0, -0.30), 1e-4, "stage_targets -6 dB gain");
    CHECK_TRUE(phon_convolver_stage_targets(&cfg, false, &act_t, &wet_t, &gain_t) == 0,
               "stage_targets unloaded");
    CHECK_NEAR(act_t, 0.0, 1e-6, "stage_targets active=0 when unloaded");
}

static void test_fdl_in_place_ir_aliasing(void)
{
    static const uint16_t k_taps[3] = { 256u, 384u, 1024u };
    static phon_convolver_t ref_conv;
    static phon_convolver_t alias_conv;
    static float ir_l[PHON_CONV_MAX_TAPS];
    static float ir_r[PHON_CONV_MAX_TAPS];
    enum { N = 1536 };
    static float ref_l[N], ref_r[N], ali_l[N], ali_r[N];

    for (size_t t = 0u; t < 3u; t++) {
        const uint16_t taps = k_taps[t];
        for (uint16_t k = 0u; k < taps; k++) {
            const float env = (float)exp(-(double)k / (0.25 * (double)taps));
            ir_l[k] = (k == 0u) ? 0.8f : (0.12f * env * (float)sin(0.37 * (double)k));
            ir_r[k] = (k == 0u) ? 0.75f : (0.12f * env * (float)cos(0.41 * (double)k));
        }

        phon_convolver_cfg_t cfg;
        phon_convolver_default_cfg(&cfg);
        cfg.enabled = true;
        cfg.wet_mix = 0.85f;
        cfg.gain_db = -1.5f;

        CHECK_TRUE(phon_convolver_init(&ref_conv, TEST_FS, &cfg) == 0, "ref init");
        CHECK_TRUE(phon_convolver_load_ir_f32(&ref_conv, ir_l, ir_r, taps) == 0, "ref load");

        CHECK_TRUE(phon_convolver_init(&alias_conv, TEST_FS, &cfg) == 0, "alias init");
        float *fdl_l = (float *)(void *)alias_conv.fdl[0];
        float *fdl_r = (float *)(void *)alias_conv.fdl[1];
        memcpy(fdl_l, ir_l, (size_t)taps * sizeof(float));
        memcpy(fdl_r, ir_r, (size_t)taps * sizeof(float));
        CHECK_TRUE(phon_convolver_load_ir_f32(&alias_conv, fdl_l, fdl_r, taps) == 0,
                   "in-place fdl[0..1] aliased load_ir_f32 succeeds");

        /* Verify FDL was zeroed after partition load and ir_spec matches bit-for-bit */
        CHECK_TRUE(memcmp(ref_conv.ir_spec, alias_conv.ir_spec, sizeof(ref_conv.ir_spec)) == 0,
                   "in-place fdl[0..1] aliased load produces bit-identical ir_spec");
        CHECK_TRUE(memcmp(ref_conv.fdl, alias_conv.fdl, sizeof(ref_conv.fdl)) == 0,
                   "in-place fdl[0..1] aliased load zeroes fdl identically");

        for (uint32_t n = 0u; n < N; n++) {
            const float xl = 0.35f * (float)sin((2.0 * TEST_PI_D * 440.0 * (double)n) / (double)TEST_FS)
                           + 0.15f * (float)sin((2.0 * TEST_PI_D * 2130.0 * (double)n) / (double)TEST_FS);
            const float xr = 0.30f * (float)cos((2.0 * TEST_PI_D * 660.0 * (double)n) / (double)TEST_FS)
                           - 0.10f * (float)sin((2.0 * TEST_PI_D * 3100.0 * (double)n) / (double)TEST_FS);
            ref_l[n] = ali_l[n] = xl;
            ref_r[n] = ali_r[n] = xr;
        }
        CHECK_TRUE(phon_convolver_process_f32(&ref_conv, ref_l, ref_r, N) == 0, "ref process");
        CHECK_TRUE(phon_convolver_process_f32(&alias_conv, ali_l, ali_r, N) == 0, "alias process");
        CHECK_TRUE(memcmp(ref_l, ali_l, sizeof(ref_l)) == 0 &&
                   memcmp(ref_r, ali_r, sizeof(ref_r)) == 0,
                   "in-place fdl[0..1] aliased convolver produces bit-identical L/R output");
    }
}

int main(void)
{
    test_rfft512_accuracy();
    test_upols_1024_stereo_exactness();
    test_hw_fft_callback_wet_dry_and_bypass();
    test_ir_loader_formats_and_normalization();
    test_footprints();
    test_fdl_in_place_ir_aliasing();

    if (g_failures == 0) {
        printf("[PASS] test_convolver_and_ir: all checks passed "
               "(convolver=%zu B, ir_loader=%zu B)\n",
               sizeof(phon_convolver_t), sizeof(phon_ir_loader_t));
        return 0;
    }
    fprintf(stderr, "[FAIL] test_convolver_and_ir: %d failure(s)\n", g_failures);
    return 1;
}
