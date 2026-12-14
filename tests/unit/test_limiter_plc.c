/*
 * Unit Test Suite: R2 Brickwall Lookahead Limiter & Audio PLC
 */

#include "phon/dsp/limiter_plc.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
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

static double rms_buf(const float *buf, uint32_t len)
{
    double sq = 0.0;
    for (uint32_t i = 0u; i < len; i++) {
        sq += (double)buf[i] * (double)buf[i];
    }
    return sqrt(sq / (double)len);
}

/* =========================================================================
 * 1. Brickwall Lookahead Limiter Tests
 * ========================================================================= */
static void test_limiter_brickwall_and_stereo_link(void)
{
    phon_limiter_t lim;
    phon_limiter_cfg_t cfg;
    phon_limiter_default_cfg(&cfg);
    CHECK_TRUE(phon_limiter_init(&lim, TEST_FS, &cfg) == 0, "limiter init default (-0.3 dBFS, la=16)");

    const double ceil_lin = pow(10.0, -0.3 / 20.0);

    /* A. Transparent pass below ceiling (0.5 peak) */
    enum { N = 1024 };
    float l[N], r[N], orig[N];
    for (uint32_t n = 0u; n < N; n++) {
        orig[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS);
        l[n] = orig[n];
        r[n] = orig[n];
    }
    CHECK_TRUE(phon_limiter_process_f32(&lim, l, r, N) == 0, "process sub-threshold");
    CHECK_NEAR(phon_limiter_get_gain_reduction_db(&lim), 0.0, 1e-4, "0 dB GR below threshold");
    for (uint32_t n = cfg.lookahead_samples; n < N; n++) {
        CHECK_NEAR(l[n], orig[n - cfg.lookahead_samples], 1e-6, "transparent delayed passthrough");
    }

    /* B. Hot +6 dB sine burst (2.0 peak on L, 0.5 on R) + sudden 4.0 impulse */
    phon_limiter_reset(&lim);
    for (uint32_t n = 0u; n < N; n++) {
        double s = sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS);
        l[n] = (float)(2.0 * s);
        r[n] = (float)(0.5 * s);
    }
    l[500] = 4.0f;
    r[500] = 1.0f;
    CHECK_TRUE(phon_limiter_process_f32(&lim, l, r, N) == 0, "process hot burst");

    double max_abs = 0.0;
    for (uint32_t n = 0u; n < N; n++) {
        double a = fmax(fabs((double)l[n]), fabs((double)r[n]));
        if (a > max_abs) max_abs = a;
    }
    CHECK_TRUE(max_abs <= ceil_lin + 1.0e-5, "brickwall ceiling never exceeded (0 overshoot)");
    CHECK_TRUE(phon_limiter_get_gain_reduction_db(&lim) < -5.0f, "active gain reduction reported");

    /* Stereo linking: L/R ratio 4.0 preserved even under heavy limiting */
    CHECK_NEAR(l[516] / r[516], 4.0, 1e-3, "stereo-linked GR preserves L/R balance");

    /* C. Smooth release back to 0 dB GR during silence */
    memset(l, 0, sizeof(l));
    memset(r, 0, sizeof(r));
    for (int blk = 0; blk < 16; blk++) {
        CHECK_TRUE(phon_limiter_process_f32(&lim, l, r, N) == 0, "release silence");
    }
    CHECK_TRUE(phon_limiter_get_gain_reduction_db(&lim) > -0.1f, "gain released cleanly");

    /* D. Zero-latency mode (lookahead = 0) + int16 stereo path + bypass */
    cfg.lookahead_samples = 0u;
    cfg.ceiling_db        = -1.0f;
    CHECK_TRUE(phon_limiter_set_cfg(&lim, &cfg) == 0, "set zero-latency -1 dBFS");
    const double ceil_m1 = pow(10.0, -1.0 / 20.0);
    float zl[4] = { 0.2f, 2.5f, -3.0f, 0.1f };
    float zr[4] = { 0.2f, 0.5f, -0.5f, 0.1f };
    CHECK_TRUE(phon_limiter_process_f32(&lim, zl, zr, 4u) == 0, "zero-latency process");
    CHECK_TRUE(fabs((double)zl[1]) <= ceil_m1 + 1e-5 && fabs((double)zl[2]) <= ceil_m1 + 1e-5,
               "zero-latency brickwall holds ceiling");

    int16_t i16[64];
    for (uint32_t i = 0u; i < 64u; i++) {
        i16[i] = (i & 1u) ? 32767 : -32767;
    }
    CHECK_TRUE(phon_limiter_process_i16(&lim, i16, 32u, 2u) == 0, "i16 stereo limiter");
    const int16_t max_i16 = (int16_t)(ceil_m1 * 32767.0 + 2.0);
    for (uint32_t i = 0u; i < 64u; i++) {
        CHECK_TRUE(i16[i] <= max_i16 && i16[i] >= -max_i16, "i16 output obeys ceiling");
    }

    cfg.enabled = false;
    CHECK_TRUE(phon_limiter_set_cfg(&lim, &cfg) == 0, "disable limiter");
    float bp[4] = { 1.5f, -2.0f, 0.25f, -0.75f };
    CHECK_TRUE(phon_limiter_process_f32(&lim, bp, NULL, 4u) == 0, "limiter bypass");
    CHECK_TRUE(bp[0] == 1.5f && bp[1] == -2.0f, "limiter bypass bit-exact");
}

/* =========================================================================
 * 2. Audio PLC Tests (A2DP Stereo 48 kHz & eSCO Mono 16 kHz)
 * ========================================================================= */
static void test_plc_a2dp_stereo_48k(void)
{
    phon_plc_t plc;
    phon_plc_cfg_t cfg;
    phon_plc_default_cfg(&cfg, 2u);
    CHECK_TRUE(phon_plc_init(&plc, TEST_FS, &cfg) == 0, "plc init 48k stereo");

    /* 300 Hz tone @ 48 kHz -> exact pitch period = 160 samples */
    enum { FR = 256 };
    float l[FR], r[FR];
    uint32_t sample_idx = 0u;
    for (int f = 0; f < 3; f++) {
        for (uint32_t n = 0u; n < FR; n++, sample_idx++) {
            l[n] = 0.6f * (float)sin((2.0 * TEST_PI_D * 300.0 * (double)sample_idx) / (double)TEST_FS);
            r[n] = 0.4f * (float)cos((2.0 * TEST_PI_D * 300.0 * (double)sample_idx) / (double)TEST_FS);
        }
        CHECK_TRUE(phon_plc_good_frame_f32(&plc, l, r, FR) == 0, "good frame");
    }
    const float last_good_l = l[FR - 1u];

    /* Single dropped packet */
    float cl[FR], cr[FR];
    CHECK_TRUE(phon_plc_conceal_frame_f32(&plc, cl, cr, FR) == 0, "conceal 1st lost frame");
    CHECK_TRUE(phon_plc_is_in_loss(&plc), "plc in_loss == true");
    const uint16_t pitch = phon_plc_get_pitch_period(&plc);
    CHECK_TRUE(pitch >= 158u && pitch <= 162u, "detected ~160-sample pitch for 300 Hz @ 48k");

    /* Continuity at loss onset + preserved energy (no silent dropout hole!) */
    CHECK_TRUE(fabsf(cl[0] - last_good_l) < 0.08f, "smooth phase-continuous onset into concealed frame");
    const double rms1 = rms_buf(cl, FR);
    CHECK_TRUE(rms1 > 0.30 && rms1 < 0.48, "1st concealed frame maintains strong waveform energy");

    /* Recovery on next good packet (click-free raised-cosine OLA crossfade) */
    const float last_plc_l = cl[FR - 1u];
    sample_idx += FR; /* Advance to actual next frame time */
    for (uint32_t n = 0u; n < FR; n++, sample_idx++) {
        /* Deliberately invert phase on arriving packet to stress click-free recovery OLA */
        l[n] = -0.6f * (float)sin((2.0 * TEST_PI_D * 300.0 * (double)sample_idx) / (double)TEST_FS);
        r[n] = -0.4f * (float)cos((2.0 * TEST_PI_D * 300.0 * (double)sample_idx) / (double)TEST_FS);
    }
    CHECK_TRUE(phon_plc_good_frame_f32(&plc, l, r, FR) == 0, "recover good frame");
    CHECK_TRUE(!phon_plc_is_in_loss(&plc), "plc in_loss cleared on recovery");
    CHECK_TRUE(fabsf(l[0] - last_plc_l) < 0.15f, "OLA crossfade prevents hard jump on recovery");

    /* Sustained dropout (>120 ms = 5760 samples = 23 frames) must decay smoothly to exact 0.0 */
    double prev_rms = 1.0;
    for (int f = 0; f < 26; f++) {
        CHECK_TRUE(phon_plc_conceal_frame_f32(&plc, cl, cr, FR) == 0, "sustained conceal");
        double cur_rms = rms_buf(cl, FR);
        if (f > 0) {
            CHECK_TRUE(cur_rms <= prev_rms + 1e-4, "energy decays monotonically during sustained loss");
        }
        prev_rms = cur_rms;
    }
    CHECK_NEAR(prev_rms, 0.0, 1e-6, "sustained dropout mutes cleanly to 0");
}

static void test_plc_esco_mono_16k_i16(void)
{
    phon_plc_t plc;
    phon_plc_cfg_t cfg;
    phon_plc_default_cfg(&cfg, 1u);
    CHECK_TRUE(phon_plc_init(&plc, 16000u, &cfg) == 0, "plc init 16k mono eSCO");

    /* 200 Hz voice pitch @ 16 kHz -> exact period = 80 samples, 120-sample mSBC frames */
    enum { FR = 120 };
    int16_t pcm[FR];
    uint32_t sidx = 0u;
    for (int f = 0; f < 4; f++) {
        for (uint32_t n = 0u; n < FR; n++, sidx++) {
            double v = 0.5 * sin((2.0 * TEST_PI_D * 200.0 * (double)sidx) / 16000.0);
            pcm[n] = (int16_t)(v * 32767.0);
        }
        CHECK_TRUE(phon_plc_good_frame_i16(&plc, pcm, FR) == 0, "eSCO good i16");
    }

    int16_t lost[FR];
    CHECK_TRUE(phon_plc_conceal_frame_i16(&plc, lost, FR) == 0, "eSCO conceal i16");
    const uint16_t pitch = phon_plc_get_pitch_period(&plc);
    CHECK_TRUE(pitch >= 79u && pitch <= 81u, "eSCO detected ~80-sample pitch for 200 Hz @ 16k");

    int32_t max_amp = 0;
    for (uint32_t n = 0u; n < FR; n++) {
        int32_t a = (lost[n] < 0) ? -lost[n] : lost[n];
        if (a > max_amp) max_amp = a;
    }
    CHECK_TRUE(max_amp > 10000 && max_amp <= 18000, "eSCO concealed amplitude sensible");

    /* Recover cleanly */
    CHECK_TRUE(phon_plc_good_frame_i16(&plc, pcm, FR) == 0, "eSCO recover i16");
    CHECK_TRUE(!phon_plc_is_in_loss(&plc), "eSCO exited loss");
}

static void test_limiter_q23_impulse_thdn_and_12dbfs(void)
{
    phon_limiter_t lim;
    phon_limiter_cfg_t cfg;
    phon_limiter_default_cfg(&cfg);
    cfg.ceiling_db        = -0.5f;
    cfg.release_ms        = 100.0f;
    cfg.lookahead_samples = 16u;
    cfg.soft_clip         = true;
    CHECK_TRUE(phon_limiter_init(&lim, TEST_FS, &cfg) == 0, "Q23 limiter init (-0.5 dBFS)");

    const int32_t q23_fs   = 1 << 23; /* 8388608 */
    const double  ceil_lin = pow(10.0, -0.5 / 20.0);
    const int32_t ceil_q23 = (int32_t)ceil(ceil_lin * (double)q23_fs) + 1;

    /* 1. Impulse response: exact lookahead group delay (16 samples), zero ringing/DC */
    enum { IMP_N = 128 };
    int32_t imp_in[IMP_N * 2];
    int32_t imp_out[IMP_N * 2];
    memset(imp_in, 0, sizeof(imp_in));
    imp_in[20 * 2]     = (int32_t)(0.5 * (double)q23_fs);
    imp_in[20 * 2 + 1] = -(int32_t)(0.25 * (double)q23_fs);
    CHECK_TRUE(phon_limiter_process_q23(&lim, imp_in, imp_out, IMP_N, 2u, 23u) == 0,
               "Q23 impulse response process");
    for (uint32_t n = 0u; n < IMP_N; n++) {
        if (n == 36u) {
            CHECK_TRUE(abs(imp_out[n * 2] - imp_in[20 * 2]) <= 2, "Q23 impulse L exact amplitude @ +16");
            CHECK_TRUE(abs(imp_out[n * 2 + 1] - imp_in[20 * 2 + 1]) <= 2, "Q23 impulse R exact amplitude @ +16");
        } else {
            CHECK_TRUE(imp_out[n * 2] == 0 && imp_out[n * 2 + 1] == 0, "Q23 impulse zero ringing/leakage");
        }
    }

    /* 2. THD+N on -6 dBFS 1 kHz sine (exact integer cycles: 48 samples/cycle @ 48 kHz) */
    phon_limiter_reset(&lim);
    enum { SINE_N = 4800 };
    int32_t sine_buf[SINE_N * 2];
    for (uint32_t n = 0u; n < SINE_N; n++) {
        double s = 0.5 * sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS);
        int32_t q = (int32_t)llround(s * (double)q23_fs);
        sine_buf[n * 2]     = q;
        sine_buf[n * 2 + 1] = q;
    }
    CHECK_TRUE(phon_limiter_process_q23(&lim, sine_buf, sine_buf, SINE_N, 2u, 23u) == 0,
               "Q23 sub-threshold sine");
    double sig_pow = 0.0;
    double err_pow = 0.0;
    for (uint32_t n = 96u; n < SINE_N; n++) {
        double ref = 0.5 * sin((2.0 * TEST_PI_D * 1000.0 * (double)(n - cfg.lookahead_samples)) / (double)TEST_FS);
        double act = (double)sine_buf[n * 2] / (double)q23_fs;
        double err = act - ref;
        sig_pow += ref * ref;
        err_pow += err * err;
    }
    double thdn_db = 10.0 * log10((err_pow + 1.0e-30) / sig_pow);
    CHECK_TRUE(thdn_db < -110.0, "Q23 sub-threshold THD+N < -110 dB");

    /* 3. +12 dBFS (4.0x full-scale) brickwall overload in 32-bit Q23: zero clipping/wrap */
    phon_limiter_reset(&lim);
    enum { HOT_N = 2048 };
    int32_t hot[HOT_N * 2];
    for (uint32_t n = 0u; n < HOT_N; n++) {
        double s = 3.9810717 * sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / (double)TEST_FS); /* +12 dBFS */
        hot[n * 2]     = (int32_t)llround(s * (double)q23_fs);
        hot[n * 2 + 1] = (int32_t)llround(0.5 * s * (double)q23_fs);
    }
    CHECK_TRUE(phon_limiter_process_q23(&lim, hot, hot, HOT_N, 2u, 23u) == 0,
               "Q23 +12 dBFS overload");
    int32_t max_q23 = 0;
    for (uint32_t n = 0u; n < HOT_N * 2u; n++) {
        int32_t a = (hot[n] < 0) ? -hot[n] : hot[n];
        if (a > max_q23) { max_q23 = a; }
    }
    CHECK_TRUE(max_q23 <= ceil_q23, "Q23 +12 dBFS strictly obeys -0.5 dBFS ceiling (0 wrap/clip)");
    CHECK_TRUE(max_q23 > (int32_t)(0.85 * (double)ceil_q23), "Q23 +12 dBFS output uses available headroom");

    /* Verify clean release back to unity after +12 dBFS burst */
    memset(hot, 0, sizeof(hot));
    for (int b = 0; b < 12; b++) {
        CHECK_TRUE(phon_limiter_process_q23(&lim, hot, hot, HOT_N, 2u, 23u) == 0, "Q23 release");
    }
    CHECK_TRUE(phon_limiter_get_gain_reduction_db(&lim) > -0.2f, "Q23 released back to ~0 dB GR");

    /* 4. Input/output gain + error paths (NULL / 0 frames / bad channels) */
    CHECK_TRUE(phon_limiter_process_q23(NULL, hot, hot, 16u, 2u, 23u) == PHON_R2_ERR_ARG, "NULL st rejected");
    CHECK_TRUE(phon_limiter_process_q23(&lim, hot, hot, 0u, 2u, 23u) == 0, "0 frames no-op");
    CHECK_TRUE(phon_limiter_process_q23(&lim, hot, hot, 16u, 3u, 23u) == PHON_R2_ERR_ARG, "ch=3 rejected");
}

static void test_plc_q23_burst_loss_48k_and_96k(void)
{
    const uint32_t rates[2] = { 48000u, 96000u };
    const int32_t q23_fs = 1 << 23;

    for (int ri = 0; ri < 2; ri++) {
        const uint32_t fs = rates[ri];
        phon_plc_t plc;
        phon_plc_cfg_t cfg;
        phon_plc_default_cfg(&cfg, 2u);
        CHECK_TRUE(phon_plc_init(&plc, fs, &cfg) == 0, "Q23 plc init 48k/96k");

        enum { FR = 256 };
        int32_t buf[FR * 2];
        uint32_t sidx = 0u;
        /* Prime 4 good frames of 400 Hz stereo tone */
        for (int f = 0; f < 4; f++) {
            for (uint32_t n = 0u; n < FR; n++, sidx++) {
                double vl = 0.5 * sin((2.0 * TEST_PI_D * 400.0 * (double)sidx) / (double)fs);
                double vr = 0.35 * cos((2.0 * TEST_PI_D * 400.0 * (double)sidx) / (double)fs);
                buf[n * 2]     = (int32_t)llround(vl * (double)q23_fs);
                buf[n * 2 + 1] = (int32_t)llround(vr * (double)q23_fs);
            }
            CHECK_TRUE(phon_plc_good_frame_q23(&plc, buf, buf, FR, 23u) == 0, "Q23 good frame");
        }
        const int32_t last_good_l = buf[(FR - 1u) * 2u];

        /* 5 consecutive dropped frames (serial burst packet loss) */
        int32_t concealed[FR * 2];
        int32_t prev_peak = q23_fs;
        for (int drop = 0; drop < 5; drop++) {
            CHECK_TRUE(phon_plc_conceal_frame_q23(&plc, concealed, FR, 23u) == 0, "Q23 burst conceal");
            CHECK_TRUE(phon_plc_is_in_loss(&plc), "Q23 in_loss during burst");
            if (drop == 0) {
                CHECK_TRUE(abs(concealed[0] - last_good_l) < (q23_fs / 6),
                           "Q23 smooth onset on burst loss");
            }
            int32_t pk = 0;
            for (uint32_t n = 0u; n < FR * 2u; n++) {
                int32_t a = (concealed[n] < 0) ? -concealed[n] : concealed[n];
                if (a > pk) { pk = a; }
            }
            CHECK_TRUE(pk <= prev_peak + (q23_fs / 32), "Q23 burst loss decays without blowup");
            prev_peak = pk;
            sidx += FR;
        }
        const int32_t last_plc_l = concealed[(FR - 1u) * 2u];

        /* Good frame resumes after 5-frame burst loss -> smooth OLA recovery */
        for (uint32_t n = 0u; n < FR; n++, sidx++) {
            double vl = 0.5 * sin((2.0 * TEST_PI_D * 400.0 * (double)sidx) / (double)fs);
            double vr = 0.35 * cos((2.0 * TEST_PI_D * 400.0 * (double)sidx) / (double)fs);
            buf[n * 2]     = (int32_t)llround(vl * (double)q23_fs);
            buf[n * 2 + 1] = (int32_t)llround(vr * (double)q23_fs);
        }
        CHECK_TRUE(phon_plc_good_frame_q23(&plc, buf, buf, FR, 23u) == 0, "Q23 recover after burst");
        CHECK_TRUE(!phon_plc_is_in_loss(&plc), "Q23 exited loss after burst");
        CHECK_TRUE(abs(buf[0] - last_plc_l) < (q23_fs / 4), "Q23 OLA click-free join after burst");
    }
}

static void test_limiter_mixed_bitwidth_and_plc_edge_cases(void)
{
    /* 1. Mixed bit-width limiter paths: 32->16 and 16->32 (no buffer overflow under ASan) */
    phon_limiter_t lim;
    phon_limiter_cfg_t cfg;
    phon_limiter_default_cfg(&cfg);
    cfg.lookahead_samples = 0u;
    cfg.ceiling_db = -0.5f;
    CHECK_TRUE(phon_limiter_init(&lim, 48000u, &cfg) == 0, "mixed limiter init");

    enum { FR = 32 };
    int32_t in32[FR * 2];
    int16_t out16[FR * 2];
    for (uint32_t i = 0u; i < FR * 2u; i++) {
        in32[i] = (i & 1u) ? (1 << 25) : -(1 << 25); /* +12 dBFS Q23 */
    }
    CHECK_TRUE(phon_limiter_process_mixed(&lim, in32, out16, FR, 2u, true, false, 23u) == 0,
               "mixed 32->16 limiter ok");
    const double ceil_m05 = pow(10.0, -0.5 / 20.0);
    const int16_t max_i16 = (int16_t)(ceil_m05 * 32768.0 + 2.0);
    for (uint32_t i = 0u; i < FR * 2u; i++) {
        CHECK_TRUE(out16[i] <= max_i16 && out16[i] >= -max_i16, "mixed 32->16 clamped to ceiling");
    }

    int16_t in16[FR * 2];
    int32_t out32[FR * 2];
    for (uint32_t i = 0u; i < FR * 2u; i++) {
        in16[i] = (i & 1u) ? 16384 : -16384; /* -6 dBFS i16 */
    }
    phon_limiter_reset(&lim);
    CHECK_TRUE(phon_limiter_process_mixed(&lim, in16, out32, FR, 2u, false, true, 23u) == 0,
               "mixed 16->32 limiter ok");
    CHECK_TRUE(abs(out32[1] - (1 << 22)) <= 4 && abs(out32[0] + (1 << 22)) <= 4,
               "mixed 16->32 accurate Q23 conversion");

    /* 2. Bit-exact PLC good-frame passthrough for full-scale i16 & Q23 */
    phon_plc_t plc;
    phon_plc_cfg_t pcfg;
    phon_plc_default_cfg(&pcfg, 2u);
    CHECK_TRUE(phon_plc_init(&plc, 48000u, &pcfg) == 0, "plc bit-exact init");
    int16_t exact16[8] = { -32768, 32767, -1, 0, 1, 12345, -12345, 32767 };
    int16_t copy16[8];
    memcpy(copy16, exact16, sizeof(exact16));
    CHECK_TRUE(phon_plc_good_frame_i16(&plc, copy16, 4u) == 0, "plc good i16");
    CHECK_TRUE(memcmp(copy16, exact16, sizeof(exact16)) == 0, "plc good i16 bit-exact passthrough");

    /* 3. Right-only stereo PLC pitch detection (L==0, R=300 Hz @ 48 kHz -> period ~160) */
    phon_plc_reset(&plc);
    float zl[256], rr[256], cl[256], cr[256];
    memset(zl, 0, sizeof(zl));
    uint32_t sidx = 0u;
    for (int f = 0; f < 3; f++) {
        for (uint32_t n = 0u; n < 256u; n++, sidx++) {
            rr[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 300.0 * (double)sidx) / 48000.0);
        }
        CHECK_TRUE(phon_plc_good_frame_f32(&plc, zl, rr, 256u) == 0, "right-only good frame");
    }
    CHECK_TRUE(phon_plc_conceal_frame_f32(&plc, cl, cr, 256u) == 0, "right-only conceal");
    const uint16_t r_pitch = phon_plc_get_pitch_period(&plc);
    CHECK_TRUE(r_pitch >= 158u && r_pitch <= 162u, "right-only stereo detects ~160 pitch on R");
    CHECK_TRUE(rms_buf(cr, 256u) > 0.25, "right-only stereo preserves R energy during loss");

    /* 4. Early packet loss after only 64 good samples still conceals non-zero audio */
    phon_plc_reset(&plc);
    for (uint32_t n = 0u; n < 64u; n++) {
        zl[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / 48000.0);
        rr[n] = zl[n];
    }
    CHECK_TRUE(phon_plc_good_frame_f32(&plc, zl, rr, 64u) == 0, "early 64-sample good frame");
    CHECK_TRUE(phon_plc_conceal_frame_f32(&plc, cl, cr, 64u) == 0, "early 64-sample conceal");
    CHECK_TRUE(phon_plc_get_pitch_period(&plc) > 0u && phon_plc_get_pitch_period(&plc) <= 64u,
               "early loss pitch bounded by hist_filled");
    CHECK_TRUE(rms_buf(cl, 64u) > 0.15, "early loss conceals active energy");
}

static void test_footprints(void)
{
    CHECK_TRUE(sizeof(phon_limiter_t) <= 512u,  "limiter struct <= 512 B");
    CHECK_TRUE(sizeof(phon_plc_t)     <= 4096u, "plc struct <= 4 KiB");
}

int main(void)
{
    test_limiter_brickwall_and_stereo_link();
    test_limiter_q23_impulse_thdn_and_12dbfs();
    test_plc_a2dp_stereo_48k();
    test_plc_q23_burst_loss_48k_and_96k();
    test_plc_esco_mono_16k_i16();
    test_limiter_mixed_bitwidth_and_plc_edge_cases();
    test_footprints();

    if (g_failures == 0) {
        printf("[PASS] test_limiter_plc: all R2 checks passed "
               "(limiter=%zu B, plc=%zu B)\n",
               sizeof(phon_limiter_t), sizeof(phon_plc_t));
        return 0;
    }
    fprintf(stderr, "[FAIL] test_limiter_plc: %d failure(s)\n", g_failures);
    return 1;
}
