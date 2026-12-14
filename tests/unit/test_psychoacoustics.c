/*
 * Unit Test Suite: Modular Psychoacoustics @ 48 kHz (C1 + C2 + C3)
 *   - C1: Fletcher-Munson / ISO 226 Auto-Loudness
 *   - C2: BS2B Crossfeed (Default / CMoy / JMeier) + M/S Stereo Widener
 *   - C3: Warm Tube Saturation + Psycho-Bass Sub-Bass Harmonic Synthesizer
 */

#include "phon/dsp/loudness.h"
#include "phon/dsp/spatial_bs2b.h"
#include "phon/dsp/psycho_fx.h"
#include "phon/dsp/limiter_plc.h"
#include "phon/dsp/convolver.h"

#include <fenv.h>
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

/* Single-frequency DFT magnitude (peak amplitude) over [start, end) */
static double dft_amp(const float *buf, uint32_t start, uint32_t end,
                      double freq_hz, double fs_hz)
{
    double re = 0.0, im = 0.0;
    const uint32_t n_len = end - start;
    for (uint32_t n = start; n < end; n++) {
        const double ph = (2.0 * TEST_PI_D * freq_hz * (double)n) / fs_hz;
        re += (double)buf[n] * cos(ph);
        im -= (double)buf[n] * sin(ph);
    }
    return (2.0 * hypot(re, im)) / (double)n_len;
}

static double rms_range(const float *buf, uint32_t start, uint32_t end)
{
    double sq = 0.0;
    for (uint32_t n = start; n < end; n++) {
        sq += (double)buf[n] * (double)buf[n];
    }
    return sqrt(sq / (double)(end - start));
}

/* =========================================================================
 * C1: Auto-Loudness (Fletcher-Munson / ISO 226)
 * ========================================================================= */
static void test_c1_loudness(void)
{
    phon_loudness_t ld;
    CHECK_TRUE(phon_loudness_init(&ld, TEST_FS, NULL) == 0, "loudness init");

    /* At max volume (85 dB SPL >= 80 dB ref) -> 0 dB boost */
    CHECK_TRUE(phon_loudness_set_volume_step(&ld, 127u, 127u) == 0, "vol max");
    phon_loudness_result_t r_hi, r_mid, r_lo;
    CHECK_TRUE(phon_loudness_get_state(&ld, &r_hi) == 0, "state hi");
    CHECK_NEAR(r_hi.bass_boost_db,   0.0, 1e-5, "max vol bass = 0 dB");
    CHECK_NEAR(r_hi.treble_boost_db, 0.0, 1e-5, "max vol treble = 0 dB");

    /* Mid volume (50% -> 65 dB SPL) and low volume (10% -> 49 dB SPL) */
    CHECK_TRUE(phon_loudness_set_volume_step(&ld, 64u, 127u) == 0, "vol mid");
    CHECK_TRUE(phon_loudness_get_state(&ld, &r_mid) == 0, "state mid");
    CHECK_TRUE(phon_loudness_set_volume_step(&ld, 12u, 127u) == 0, "vol low");
    CHECK_TRUE(phon_loudness_get_state(&ld, &r_lo) == 0, "state low");

    CHECK_TRUE(r_lo.bass_boost_db > r_mid.bass_boost_db && r_mid.bass_boost_db > 2.0f,
               "bass boost monotonic with falling volume");
    CHECK_TRUE(r_lo.treble_boost_db > r_mid.treble_boost_db && r_mid.treble_boost_db > 0.8f,
               "treble boost monotonic with falling volume");
    CHECK_TRUE(r_lo.bass_boost_db > r_lo.treble_boost_db, "ISO 226 boosts bass > treble");

    /* Stream 40 Hz vs 1 kHz vs 16 kHz at low volume and verify shelf gains + headroom */
    enum { N = 8192, W = 3072 };
    float l[N], r[N];
    double freqs[3] = { 35.0, 1000.0, 16000.0 };
    double gains_db[3] = { 0.0, 0.0, 0.0 };
    for (int f = 0; f < 3; f++) {
        phon_loudness_reset(&ld);
        for (uint32_t n = 0u; n < N; n++) {
            float x = 0.8f * (float)sin((2.0 * TEST_PI_D * freqs[f] * (double)n) / (double)TEST_FS);
            l[n] = x; r[n] = x;
        }
        CHECK_TRUE(phon_loudness_process_f32(&ld, l, r, N) == 0, "loudness process");
        double pk = 0.0;
        for (uint32_t n = 0u; n < N; n++) {
            double a = fabs((double)l[n]);
            if (a > pk) pk = a;
        }
        CHECK_TRUE(pk <= 1.0, "auto-headroom prevents digital clipping");
        gains_db[f] = 20.0 * log10(rms_range(l, W, N) / (0.8 / sqrt(2.0)));
    }
    CHECK_NEAR(gains_db[0] - gains_db[1], r_lo.bass_boost_db,   0.7, "35 Hz bass shelf gain");
    CHECK_NEAR(gains_db[2] - gains_db[1], r_lo.treble_boost_db, 0.7, "16 kHz treble shelf gain");

    /* Export SOS + preamp consistency */
    float exp_sos[2][5];
    float exp_pre = 0.0f;
    CHECK_TRUE(phon_loudness_export_sos(&ld, exp_sos, &exp_pre) == 0, "export loudness SOS");
    CHECK_TRUE(phon_biquad_sos_is_stable(exp_sos[0]) && phon_biquad_sos_is_stable(exp_sos[1]),
               "exported loudness SOS stable");
    CHECK_NEAR(exp_pre, r_lo.headroom_preamp_db, 1e-5, "exported headroom matches state");
    CHECK_NEAR(r_lo.headroom_preamp_db, -(r_lo.bass_boost_db + 1.5f), 1e-4,
               "loudness includes -1.5 dB inter-band headroom margin");

    /* Bypass is bit-exact */
    phon_loudness_cfg_t cfg;
    phon_loudness_default_cfg(&cfg);
    cfg.enabled = false;
    CHECK_TRUE(phon_loudness_set_cfg(&ld, &cfg) == 0, "disable loudness");
    float a[4] = { 0.25f, -0.5f, 0.75f, -0.125f };
    float b[4] = { 0.25f, -0.5f, 0.75f, -0.125f };
    CHECK_TRUE(phon_loudness_process_f32(&ld, a, b, 4u) == 0, "bypass process");
    CHECK_TRUE(a[0] == 0.25f && a[1] == -0.5f && a[2] == 0.75f && a[3] == -0.125f, "loudness bypass bit-exact");
}

/* =========================================================================
 * C2: BS2B Crossfeed + Mid/Side Widener
 * ========================================================================= */
static void test_c2_spatial_bs2b(void)
{
    enum { N = 8192, W = 2048 };
    float l[N], r[N];

    /* 1. Mono signal must stay bit-exact flat across all frequencies in BS2B */
    phon_spatial_bs2b_t sp;
    CHECK_TRUE(phon_spatial_init(&sp, TEST_FS, NULL) == 0, "spatial init default");
    const double mono_freqs[3] = { 60.0, 700.0, 8000.0 };
    for (int f = 0; f < 3; f++) {
        phon_spatial_reset(&sp);
        for (uint32_t n = 0u; n < N; n++) {
            float x = 0.5f * (float)sin((2.0 * TEST_PI_D * mono_freqs[f] * (double)n) / (double)TEST_FS);
            l[n] = x; r[n] = x;
        }
        CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, N) == 0, "bs2b mono");
        double err = 0.0;
        for (uint32_t n = 0u; n < N; n++) {
            double ref = 0.5 * sin((2.0 * TEST_PI_D * mono_freqs[f] * (double)n) / (double)TEST_FS);
            double d = fabs((double)l[n] - ref) + fabs((double)r[n] - ref);
            if (d > err) err = d;
        }
        CHECK_TRUE(err < 1.0e-5, "BS2B preserves mono exactly flat");
    }

    /* 2. Hard-panned Left: verify exact DC/low-freq crossfeed separation for all 3 presets */
    const phon_bs2b_preset_t presets[3] = {
        PHON_BS2B_DEFAULT_700,
        PHON_BS2B_CMOY,
        PHON_BS2B_JMEIER
    };
    const double exp_sep_db[3] = { 4.5, 6.0, 9.5 };
    for (int p = 0; p < 3; p++) {
        CHECK_TRUE(phon_spatial_set_preset(&sp, presets[p]) == 0, "set preset");
        phon_spatial_reset(&sp);
        for (uint32_t n = 0u; n < N; n++) {
            l[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 40.0 * (double)n) / (double)TEST_FS);
            r[n] = 0.0f;
        }
        CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, N) == 0, "bs2b low freq");
        double rms_l = rms_range(l, W, N);
        double rms_r = rms_range(r, W, N);
        double sep_db = 20.0 * log10(rms_l / rms_r);
        CHECK_NEAR(sep_db, exp_sep_db[p], 0.15, "BS2B preset L/R low-freq separation");

        /* High freq (10 kHz) must have strong separation (minimal crossfeed) */
        phon_spatial_reset(&sp);
        for (uint32_t n = 0u; n < N; n++) {
            l[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 10000.0 * (double)n) / (double)TEST_FS);
            r[n] = 0.0f;
        }
        CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, N) == 0, "bs2b high freq");
        double hf_sep = 20.0 * log10(rms_range(l, W, N) / rms_range(r, W, N));
        CHECK_TRUE(hf_sep > 25.0, "BS2B rolls off crossfeed at 10 kHz");
    }

    /* Custom BS2B preset check */
    phon_spatial_cfg_t ccfg;
    phon_spatial_default_cfg(&ccfg);
    ccfg.preset         = PHON_BS2B_CUSTOM;
    ccfg.custom_fcut_hz = 1000.0f;
    ccfg.custom_feed_db = 8.0f;
    CHECK_TRUE(phon_spatial_set_cfg(&sp, &ccfg) == 0, "custom BS2B cfg");
    phon_spatial_reset(&sp);
    for (uint32_t n = 0u; n < N; n++) {
        l[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 40.0 * (double)n) / (double)TEST_FS);
        r[n] = 0.0f;
    }
    CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, N) == 0, "custom BS2B process");
    CHECK_NEAR(20.0 * log10(rms_range(l, W, N) / rms_range(r, W, N)), 8.0, 0.15, "custom BS2B 8 dB sep");

    /* 3. M/S Widener: width=0 mono collapse, width=2 wide + clipping protection */
    CHECK_TRUE(phon_spatial_set_preset(&sp, PHON_BS2B_OFF) == 0, "BS2B off");
    CHECK_TRUE(phon_spatial_set_width(&sp, 0.0f) == 0, "width=0 mono");
    phon_spatial_reset(&sp);
    for (uint32_t n = 0u; n < 256u; n++) {
        l[n] = 0.6f; r[n] = -0.2f;
    }
    CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, 256u) == 0, "ms mono");
    CHECK_NEAR(l[128], 0.2f, 1e-5, "width=0 L=mid");
    CHECK_NEAR(r[128], 0.2f, 1e-5, "width=0 R=mid");

    /* Full-scale hard-panned at width=2.0: energy normalization keeps initial transient <= 1.0
     * and smooth 1 ms limiter settles steady-state cleanly at <= 0.965 without 0-sample click. */
    CHECK_TRUE(phon_spatial_set_width(&sp, 2.0f) == 0, "width=2.0 wide");
    phon_spatial_reset(&sp);
    for (uint32_t n = 0u; n < 2048u; n++) {
        l[n] = 1.0f * (float)sin((2.0 * TEST_PI_D * 500.0 * (double)n) / (double)TEST_FS);
        r[n] = 0.0f;
    }
    CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, 2048u) == 0, "ms wide clip protect");
    double max_abs_all = 0.0;
    double max_abs_steady = 0.0;
    for (uint32_t n = 0u; n < 2048u; n++) {
        double a = fmax(fabs((double)l[n]), fabs((double)r[n]));
        if (a > max_abs_all) max_abs_all = a;
        if (n >= 256u && a > max_abs_steady) max_abs_steady = a;
    }
    CHECK_TRUE(max_abs_all <= 1.005, "M/S width=2.0 normalization avoids +3.5 dB overshoot");
    CHECK_TRUE(max_abs_steady <= 0.965 && max_abs_steady > 0.85,
               "M/S smooth 1 ms clip protection holds steady ceiling cleanly");

    /* Worst-case anti-phase stereo at width=2.0 also settles cleanly to <= 0.965 */
    phon_spatial_reset(&sp);
    for (uint32_t n = 0u; n < 2048u; n++) {
        float x = (float)sin((2.0 * TEST_PI_D * 500.0 * (double)n) / (double)TEST_FS);
        l[n] = x;
        r[n] = -x;
    }
    CHECK_TRUE(phon_spatial_process_f32(&sp, l, r, 2048u) == 0, "ms wide antiphase");
    double max_anti_steady = 0.0;
    for (uint32_t n = 384u; n < 2048u; n++) {
        double a = fmax(fabs((double)l[n]), fabs((double)r[n]));
        if (a > max_anti_steady) max_anti_steady = a;
    }
    CHECK_TRUE(max_anti_steady <= 0.965 && max_anti_steady > 0.85,
               "M/S smooth limiter tames full-scale anti-phase stereo");
}

/* =========================================================================
 * C3: Warm Tube & Psycho-Bass
 * ========================================================================= */
static void test_c3_tube_and_psycho_bass(void)
{
    enum { N = 12000, W = 4000 }; /* 8000 samples @ 48 kHz = exact 6 Hz bin spacing */
    float l[N], r[N];

    /* --- Warm Tube --- */
    phon_tube_warmth_t tube;
    phon_tube_cfg_t tcfg;
    phon_tube_default_cfg(&tcfg);
    tcfg.enabled = true;
    tcfg.drive   = 0.75f;
    tcfg.warmth  = 0.85f;
    tcfg.blend   = 1.0f;
    CHECK_TRUE(phon_tube_init(&tube, TEST_FS, &tcfg) == 0, "tube init");

    /* 1200 Hz sine (exact bin in 8000 samples @ 48 kHz: 1200/6 = 200) */
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.45f * (float)sin((2.0 * TEST_PI_D * 1200.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_tube_process_f32(&tube, l, r, N) == 0, "tube process");

    double h1 = dft_amp(l, W, N, 1200.0, (double)TEST_FS);
    double h2 = dft_amp(l, W, N, 2400.0, (double)TEST_FS);
    double h3 = dft_amp(l, W, N, 3600.0, (double)TEST_FS);
    double dc = 0.0;
    double pk = 0.0;
    for (uint32_t n = W; n < N; n++) {
        dc += (double)l[n];
        double a = fabs((double)l[n]);
        if (a > pk) pk = a;
    }
    dc /= (double)(N - W);

    CHECK_TRUE(h1 > 0.35, "tube fundamental intact");
    CHECK_TRUE(h2 > 0.02 * h1, "tube generates audible 2nd (even) harmonic");
    CHECK_TRUE(h2 > h3, "tube warmth dominated by even 2nd harmonic over 3rd");
    CHECK_TRUE(fabs(dc) < 1.0e-3, "tube DC blocker eliminates asymmetry DC offset");
    CHECK_TRUE(pk <= 1.0, "tube output bounded <= 1.0");

    /* Tube bypass bit-exact */
    tcfg.enabled = false;
    CHECK_TRUE(phon_tube_set_cfg(&tube, &tcfg) == 0, "tube disable");
    float tb[4] = { 0.3f, -0.7f, 0.9f, -0.1f };
    CHECK_TRUE(phon_tube_process_f32(&tube, tb, NULL, 4u) == 0, "tube bypass");
    CHECK_TRUE(tb[0] == 0.3f && tb[1] == -0.7f && tb[2] == 0.9f && tb[3] == -0.1f, "tube bypass bit-exact");

    /* --- Psycho-Bass --- */
    phon_psycho_bass_t pb;
    phon_psycho_bass_cfg_t pcfg;
    phon_psycho_bass_default_cfg(&pcfg);
    pcfg.enabled   = true;
    pcfg.cutoff_hz = 85.0f;
    pcfg.blend     = 0.60f;
    pcfg.drive     = 1.2f;
    CHECK_TRUE(phon_psycho_bass_init(&pb, TEST_FS, &pcfg) == 0, "psycho-bass init");

    /* 60 Hz sub-bass (exact bin: 60/6 = 10) -> must synthesize strong 120 Hz 2nd harmonic */
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.5f * (float)sin((2.0 * TEST_PI_D * 60.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_psycho_bass_process_f32(&pb, l, r, N) == 0, "psycho-bass 60 Hz");
    double b_f1   = dft_amp(l, W, N,  60.0, (double)TEST_FS);
    double b_f2   = dft_amp(l, W, N, 120.0, (double)TEST_FS);
    double b_hi   = dft_amp(l, W, N, 1200.0, (double)TEST_FS);
    CHECK_TRUE(b_f1 > 0.40 && b_f1 < 0.46, "psycho-bass preserves 60 Hz fundamental with headroom trim");
    CHECK_TRUE(b_f2 > 0.10 * b_f1, "psycho-bass synthesizes strong 120 Hz 2nd harmonic");
    CHECK_TRUE(b_hi < 0.002 * b_f1, "psycho-bass band-limits harmonics (minimal aliasing >1 kHz)");

    /* Dual-tone IMD check: simultaneous 54 Hz bass (0.55) + 1200 Hz vocal (0.55) has zero waveshaper IMD */
    phon_psycho_bass_reset(&pb);
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.55f * (float)sin((2.0 * TEST_PI_D * 54.0 * (double)n) / (double)TEST_FS)
                + 0.55f * (float)sin((2.0 * TEST_PI_D * 1200.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_psycho_bass_process_f32(&pb, l, r, N) == 0, "psycho-bass dual-tone IMD");
    double imd_v1 = dft_amp(l, W, N, 1200.0, (double)TEST_FS);
    double imd_sb = dft_amp(l, W, N, 1254.0, (double)TEST_FS);
    CHECK_TRUE(imd_sb < 0.001 * imd_v1, "psycho-bass zero midrange IMD sidebands alongside loud sub-bass");

    /* 1200 Hz mid-band vocal input must remain clean (sub-bass extractor rejects it) */
    phon_psycho_bass_reset(&pb);
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.5f * (float)sin((2.0 * TEST_PI_D * 1200.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_psycho_bass_process_f32(&pb, l, r, N) == 0, "psycho-bass 1200 Hz");
    double m_f1 = dft_amp(l, W, N, 1200.0, (double)TEST_FS);
    double m_f2 = dft_amp(l, W, N, 2400.0, (double)TEST_FS);
    CHECK_TRUE(m_f2 < 0.001 * m_f1, "psycho-bass does not distort 1.2 kHz vocals");

    /* Full-scale headroom trim check (bounded within Q23 headroom without memoryless waveshaper) */
    phon_psycho_bass_reset(&pb);
    for (uint32_t n = 0u; n < 4096u; n++) {
        l[n] = 0.95f * (float)sin((2.0 * TEST_PI_D * 54.0 * (double)n) / (double)TEST_FS);
    }
    CHECK_TRUE(phon_psycho_bass_process_f32(&pb, l, NULL, 4096u) == 0, "psycho-bass full-scale");
    double pb_pk = 0.0;
    for (uint32_t n = 0u; n < 4096u; n++) {
        double a = fabs((double)l[n]);
        if (a > pb_pk) pb_pk = a;
    }
    CHECK_TRUE(pb_pk <= 1.0, "psycho-bass excursion relief + headroom trim keeps full-scale <= 1.0");

    /* -3 dBFS (0.707 peak) 54 Hz + 180 Hz two-tone rattle-free check:
     * strong 108 Hz 2nd harmonic, suppressed >=4th buzz (216 Hz), clean peak <= 1.0 */
    phon_psycho_bass_reset(&pb);
    for (uint32_t n = 0u; n < N; n++) {
        float x = 0.3535f * (float)sin((2.0 * TEST_PI_D * 54.0  * (double)n) / (double)TEST_FS)
                + 0.3535f * (float)sin((2.0 * TEST_PI_D * 180.0 * (double)n) / (double)TEST_FS);
        l[n] = x; r[n] = x;
    }
    CHECK_TRUE(phon_psycho_bass_process_f32(&pb, l, r, N) == 0, "psycho-bass 54+180 Hz two-tone");
    double tt_h2 = dft_amp(l, W, N, 108.0, (double)TEST_FS);
    double tt_h4 = dft_amp(l, W, N, 216.0, (double)TEST_FS);
    double tt_f1 = dft_amp(l, W, N,  54.0, (double)TEST_FS);
    double tt_pk = 0.0;
    for (uint32_t n = 0u; n < N; n++) {
        double a = fabs((double)l[n]);
        if (a > tt_pk) tt_pk = a;
    }
    CHECK_TRUE(tt_h2 > 0.08 * tt_f1, "two-tone synthesizes clean 108 Hz 2nd harmonic");
    CHECK_TRUE(tt_h4 < 0.05 * tt_h2, "C-infinity polynomial suppresses >=4th buzz harmonics");
    CHECK_TRUE(tt_pk <= 1.0, "two-tone -3 dBFS peak stays <= 1.0 (zero driver overload)");

    /* Psycho-bass bypass bit-exact */
    pcfg.enabled = false;
    CHECK_TRUE(phon_psycho_bass_set_cfg(&pb, &pcfg) == 0, "psycho-bass disable");
    float pbb[4] = { 0.4f, -0.8f, 0.2f, -0.6f };
    CHECK_TRUE(phon_psycho_bass_process_f32(&pb, pbb, NULL, 4u) == 0, "psycho-bass bypass");
    CHECK_TRUE(pbb[0] == 0.4f && pbb[1] == -0.8f && pbb[2] == 0.2f && pbb[3] == -0.6f, "psycho-bass bypass bit-exact");
}

static void test_silence_div0_impulses_and_denormals(void)
{
    enum { N = 1024 };
    static float l[N];
    static float r[N];
    static phon_convolver_t conv;
    static float ir[PHON_CONV_MAX_TAPS];

    /* Configure all DSP modules in aggressive active modes */
    phon_spatial_bs2b_t sp;
    phon_spatial_cfg_t sp_cfg;
    phon_spatial_default_cfg(&sp_cfg);
    sp_cfg.preset       = PHON_BS2B_DEFAULT_700;
    sp_cfg.clip_protect = true;
    CHECK_TRUE(phon_spatial_init(&sp, TEST_FS, &sp_cfg) == 0, "div0: spatial init");
    CHECK_TRUE(phon_spatial_set_width(&sp, 2.0f) == 0, "div0: spatial width=2.0");

    phon_loudness_t ld;
    phon_loudness_cfg_t ld_cfg;
    phon_loudness_default_cfg(&ld_cfg);
    ld_cfg.enabled  = true;
    ld_cfg.strength = 1.0f;
    CHECK_TRUE(phon_loudness_init(&ld, TEST_FS, &ld_cfg) == 0, "div0: loudness init");
    CHECK_TRUE(phon_loudness_set_volume_step(&ld, 12u, 127u) == 0, "div0: loudness low vol");

    phon_tube_warmth_t tube;
    phon_tube_cfg_t tcfg;
    phon_tube_default_cfg(&tcfg);
    tcfg.enabled = true;
    tcfg.drive   = 1.0f;
    tcfg.warmth  = 1.0f;
    tcfg.blend   = 1.0f;
    CHECK_TRUE(phon_tube_init(&tube, TEST_FS, &tcfg) == 0, "div0: tube init");

    phon_psycho_bass_t pb;
    phon_psycho_bass_cfg_t pcfg;
    phon_psycho_bass_default_cfg(&pcfg);
    pcfg.enabled   = true;
    pcfg.cutoff_hz = 85.0f;
    pcfg.blend     = 1.0f;
    pcfg.drive     = 2.0f;
    CHECK_TRUE(phon_psycho_bass_init(&pb, TEST_FS, &pcfg) == 0, "div0: psycho-bass init");

    phon_limiter_t lim_la;
    phon_limiter_cfg_t lim_cfg;
    phon_limiter_default_cfg(&lim_cfg);
    lim_cfg.enabled           = true;
    lim_cfg.ceiling_db        = -0.3f;
    lim_cfg.lookahead_samples = 16u;
    CHECK_TRUE(phon_limiter_init(&lim_la, TEST_FS, &lim_cfg) == 0, "div0: limiter la=16 init");

    phon_limiter_t lim_z;
    lim_cfg.lookahead_samples = 0u;
    CHECK_TRUE(phon_limiter_init(&lim_z, TEST_FS, &lim_cfg) == 0, "div0: limiter la=0 init");

    phon_plc_t plc;
    phon_plc_cfg_t plc_cfg;
    phon_plc_default_cfg(&plc_cfg, 2u);
    CHECK_TRUE(phon_plc_init(&plc, TEST_FS, &plc_cfg) == 0, "div0: plc init");

    phon_convolver_cfg_t ccfg;
    phon_convolver_default_cfg(&ccfg);
    ccfg.enabled = true;
    ccfg.wet_mix = 1.0f;
    ccfg.gain_db = 0.0f;
    CHECK_TRUE(phon_convolver_init(&conv, TEST_FS, &ccfg) == 0, "div0: convolver init");
    memset(ir, 0, sizeof(ir));
    ir[0] = 1.0f;
    ir[17] = -0.25f;
    ir[512] = 0.1f;
    CHECK_TRUE(phon_convolver_load_ir_f32(&conv, ir, ir, PHON_CONV_MAX_TAPS) == 0, "div0: convolver load IR");

#define CHECK_NO_FPE(call_expr, label)                                          \
    do {                                                                        \
        (void)feclearexcept(FE_DIVBYZERO | FE_INVALID);                         \
        int _rc = (call_expr);                                                  \
        int _fpe = fetestexcept(FE_DIVBYZERO | FE_INVALID);                     \
        if (_rc != 0 || _fpe != 0) {                                            \
            fprintf(stderr, "[FAIL] %s:%d: %s (rc=%d, fpe=0x%x)\n",             \
                    __FILE__, __LINE__, (label), _rc, _fpe);                    \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

    /* 1. Exact 0.0f silence through the entire chain — must raise ZERO FE_DIVBYZERO / FE_INVALID */
    memset(l, 0, sizeof(l));
    memset(r, 0, sizeof(r));

    CHECK_NO_FPE(phon_loudness_process_f32(&ld, l, r, N), "div0: silence loudness");
    CHECK_NO_FPE(phon_spatial_process_f32(&sp, l, r, N), "div0: silence spatial");
    CHECK_NO_FPE(phon_tube_process_f32(&tube, l, r, N), "div0: silence tube");
    CHECK_NO_FPE(phon_psycho_bass_process_f32(&pb, l, r, N), "div0: silence psycho-bass");
    CHECK_NO_FPE(phon_convolver_process_f32(&conv, l, r, N), "div0: silence convolver");
    CHECK_NO_FPE(phon_limiter_process_f32(&lim_la, l, r, N), "div0: silence limiter la=16");
    CHECK_NO_FPE(phon_limiter_process_f32(&lim_z, l, r, N), "div0: silence limiter la=0");
    CHECK_NO_FPE(phon_plc_good_frame_f32(&plc, l, r, 256u), "div0: silence plc good");
    CHECK_NO_FPE(phon_plc_conceal_frame_f32(&plc, l, r, 256u), "div0: silence plc conceal");
    CHECK_NO_FPE(phon_plc_good_frame_f32(&plc, l, r, 256u), "div0: silence plc recover");

    bool all_zero_finite = true;
    for (uint32_t i = 0u; i < N; i++) {
        if (!isfinite(l[i]) || !isfinite(r[i]) || l[i] != 0.0f || r[i] != 0.0f) {
            all_zero_finite = false;
            break;
        }
    }
    CHECK_TRUE(all_zero_finite, "div0: exact silence stays finite 0.0f across all DSP stages");

    /* 2. Hot +/-4.0f impulses surrounded by 0.0f silence — stress clip_protect, soft ceiling, limiter */
    memset(l, 0, sizeof(l));
    memset(r, 0, sizeof(r));
    l[64]  =  4.0f; r[64]  = -4.0f;
    l[320] = -4.0f; r[320] =  4.0f;
    l[700] =  3.5f; r[700] =  3.5f;

    CHECK_NO_FPE(phon_spatial_process_f32(&sp, l, r, N), "div0: impulse spatial");
    CHECK_NO_FPE(phon_loudness_process_f32(&ld, l, r, N), "div0: impulse loudness");
    CHECK_NO_FPE(phon_tube_process_f32(&tube, l, r, N), "div0: impulse tube");
    CHECK_NO_FPE(phon_psycho_bass_process_f32(&pb, l, r, N), "div0: impulse psycho-bass");
    CHECK_NO_FPE(phon_convolver_process_f32(&conv, l, r, N), "div0: impulse convolver");
    CHECK_NO_FPE(phon_limiter_process_f32(&lim_la, l, r, N), "div0: impulse limiter la=16");
    CHECK_NO_FPE(phon_limiter_process_f32(&lim_z, l, r, N), "div0: impulse limiter la=0");

    double max_imp = 0.0;
    bool imp_finite = true;
    for (uint32_t i = 0u; i < N; i++) {
        if (!isfinite(l[i]) || !isfinite(r[i])) {
            imp_finite = false;
            break;
        }
        double al = fabs((double)l[i]);
        double ar = fabs((double)r[i]);
        if (al > max_imp) max_imp = al;
        if (ar > max_imp) max_imp = ar;
    }
    CHECK_TRUE(imp_finite, "div0: impulse outputs all finite");
    CHECK_TRUE(max_imp <= 1.0001, "div0: impulse chain output bounded <= 1.0");

    /* 3. Subnormal / denormal inputs — must remain finite with zero div0/invalid */
    for (uint32_t i = 0u; i < N; i++) {
        l[i] = ((i & 1u) == 0u) ? 1.0e-42f : -1.0e-40f;
        r[i] = ((i & 1u) == 0u) ? -1.0e-41f : 1.0e-43f;
    }

    CHECK_NO_FPE(phon_loudness_process_f32(&ld, l, r, N), "div0: subnormal loudness");
    CHECK_NO_FPE(phon_spatial_process_f32(&sp, l, r, N), "div0: subnormal spatial");
    CHECK_NO_FPE(phon_tube_process_f32(&tube, l, r, N), "div0: subnormal tube");
    CHECK_NO_FPE(phon_psycho_bass_process_f32(&pb, l, r, N), "div0: subnormal psycho-bass");
    CHECK_NO_FPE(phon_convolver_process_f32(&conv, l, r, N), "div0: subnormal convolver");
    CHECK_NO_FPE(phon_limiter_process_f32(&lim_la, l, r, N), "div0: subnormal limiter");

#undef CHECK_NO_FPE

    bool den_finite = true;
    for (uint32_t i = 0u; i < N; i++) {
        if (!isfinite(l[i]) || !isfinite(r[i])) {
            den_finite = false;
            break;
        }
    }
    CHECK_TRUE(den_finite, "div0: subnormal outputs all finite");
}

static void test_footprints(void)
{
    const size_t total = sizeof(phon_loudness_t) +
                         sizeof(phon_spatial_bs2b_t) +
                         sizeof(phon_tube_warmth_t) +
                         sizeof(phon_psycho_bass_t);
    CHECK_TRUE(total < 1024u, "all psychoacoustic states combined < 1 KiB");
}

int main(void)
{
    test_c1_loudness();
    test_c2_spatial_bs2b();
    test_c3_tube_and_psycho_bass();
    test_silence_div0_impulses_and_denormals();
    test_footprints();

    if (g_failures == 0) {
        printf("[PASS] test_psychoacoustics: all checks passed "
               "(loudness=%zu B, spatial=%zu B, tube=%zu B, bass=%zu B)\n",
               sizeof(phon_loudness_t), sizeof(phon_spatial_bs2b_t),
               sizeof(phon_tube_warmth_t), sizeof(phon_psycho_bass_t));
        return 0;
    }
    fprintf(stderr, "[FAIL] test_psychoacoustics: %d failure(s)\n", g_failures);
    return 1;
}
