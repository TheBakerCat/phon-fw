/*
 * Haylou S40 Custom Firmware — Host Unit & Sanitizer Test Suite for Audio/EQ/ANC
 *
 * Build & Run (macOS / Linux Host Mode):
 *   clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *         -DS40_HOST_TEST=1 -Iinclude \
 *         src/audio_and_eq/s40_hw_eq_direct.c \
 *         src/audio_and_eq/s40_anc_controller.c \
 *         src/audio_and_eq/s40_audio_pipeline.c \
 *         tests/test_hw_eq_sos.c -lm -o test_hw_eq_sos && ./test_hw_eq_sos
 */

#include "s40/s40_audio_eq.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_PI_D 3.14159265358979323846

/* SDK drop-in ABI symbols exported by s40_hw_eq_direct.c */
extern int eq_stable_check(float *coeff);
extern float eq_db2mag(float x);
extern void butterworth_lp_design(int fc, int fs, int order, float *coeff);
extern void butterworth_hp_design(int fc, int fs, int order, float *coeff);

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                   \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label));   \
            g_failures++;                                                         \
        }                                                                         \
    } while (0)

#define CHECK_NEAR(actual, expected, tol, label)                                  \
    do {                                                                          \
        double _a = (double)(actual);                                             \
        double _e = (double)(expected);                                           \
        double _d = fabs(_a - _e);                                                \
        if (!isfinite(_a) || _d > (double)(tol)) {                                \
            fprintf(stderr,                                                       \
                    "[FAIL] %s:%d: %s (got %.6f, expected %.6f, diff %.6f > %.6f)\n", \
                    __FILE__, __LINE__, (label), _a, _e, _d, (double)(tol));      \
            g_failures++;                                                         \
        }                                                                         \
    } while (0)

/* Evaluate |H(e^{j*w})| in dB directly from JL_EQ factored SOS [c0..c4] */
static double eval_jl_sos_mag_db(const float sos[5], double freq_hz, double fs_hz)
{
    const double w = (2.0 * TEST_PI_D * freq_hz) / fs_hz;
    const double c1 = cos(w);
    const double s1 = sin(w);
    const double c2 = cos(2.0 * w);
    const double s2 = sin(2.0 * w);

    /* Numerator: c0 * (1 + c4*e^{-jw} + c2*e^{-j2w}) */
    const double num_re = (double)sos[0] * (1.0 + (double)sos[4] * c1 + (double)sos[2] * c2);
    const double num_im = (double)sos[0] * (-(double)sos[4] * s1 - (double)sos[2] * s2);

    /* Denominator: 1 - c3*e^{-jw} - c1*e^{-j2w} */
    const double den_re = 1.0 - (double)sos[3] * c1 - (double)sos[1] * c2;
    const double den_im = (double)sos[3] * s1 + (double)sos[1] * s2;

    const double num_mag = hypot(num_re, num_im);
    const double den_mag = hypot(den_re, den_im);
    if (num_mag <= 1.0e-30) {
        return -300.0;
    }
    return 20.0 * log10(num_mag / den_mag);
}

/* Measure steady-state time-domain gain (dB) through s40_peq_process_reference_f32() */
static double measure_streaming_gain_db(double freq_hz, uint32_t fs_hz, bool right_ch)
{
    enum { WARMUP_FRAMES = 2048, MEAS_FRAMES = 4096, TOTAL_FRAMES = 6144 };
    float buf_l[TOTAL_FRAMES];
    float buf_r[TOTAL_FRAMES];

    for (uint32_t n = 0U; n < TOTAL_FRAMES; ++n) {
        float x = 0.0f;
        if (freq_hz <= 0.0) {
            x = 0.5f; /* DC step */
        } else if (fabs(freq_hz - (0.5 * (double)fs_hz)) < 1.0e-6) {
            x = ((n & 1U) == 0U) ? 0.5f : -0.5f; /* Exact Nyquist (+1, -1) */
        } else {
            x = 0.5f * (float)sin((2.0 * TEST_PI_D * freq_hz * (double)n) / (double)fs_hz);
        }
        buf_l[n] = x;
        buf_r[n] = x;
    }

    int rc = s40_peq_process_reference_f32(buf_l, buf_r, TOTAL_FRAMES);
    CHECK_TRUE(rc == 0, "s40_peq_process_reference_f32 succeeded");

    const float *out = right_ch ? buf_r : buf_l;
    double sum_sq_out = 0.0;
    double sum_sq_in = 0.0;
    for (uint32_t n = WARMUP_FRAMES; n < TOTAL_FRAMES; ++n) {
        double x_in = 0.0;
        if (freq_hz <= 0.0) {
            x_in = 0.5;
        } else if (fabs(freq_hz - (0.5 * (double)fs_hz)) < 1.0e-6) {
            x_in = ((n & 1U) == 0U) ? 0.5 : -0.5;
        } else {
            x_in = 0.5 * sin((2.0 * TEST_PI_D * freq_hz * (double)n) / (double)fs_hz);
        }
        sum_sq_in += x_in * x_in;
        sum_sq_out += (double)out[n] * (double)out[n];
    }

    if (sum_sq_out <= 1.0e-30) {
        return -300.0;
    }
    return 10.0 * log10(sum_sq_out / sum_sq_in);
}

/* --------------------------------------------------------------------------
 * 1. Exact JL_EQ Factored SOS Convention & Pole Stability Tests
 * -------------------------------------------------------------------------- */

static void test_factored_sos_convention_and_stability(void)
{
    float sos[5] = { 0 };

    /* Exact algebraic check: b0=2, b1=3, b2=5, a0=4, a1=-1, a2=0.5 */
    int rc = s40_biquad_raw_to_jl_sos(2.0f, 3.0f, 5.0f, 4.0f, -1.0f, 0.5f, sos);
    CHECK_TRUE(rc == 0, "raw_to_jl_sos valid case failed");
    CHECK_NEAR(sos[0],  2.0f / 4.0f, 1.0e-6f, "coeff[0] == b0/a0");
    CHECK_NEAR(sos[1], -0.5f / 4.0f, 1.0e-6f, "coeff[1] == -a2/a0");
    CHECK_NEAR(sos[2],  5.0f / 2.0f, 1.0e-6f, "coeff[2] == b2/b0");
    CHECK_NEAR(sos[3],  1.0f / 4.0f, 1.0e-6f, "coeff[3] == -a1/a0");
    CHECK_NEAR(sos[4],  3.0f / 2.0f, 1.0e-6f, "coeff[4] == b1/b0");
    CHECK_TRUE(s40_biquad_sos_is_stable(sos), "expected stable poles");
    CHECK_TRUE(eq_stable_check(sos) == 0, "SDK eq_stable_check must return 0 on stable");

    /* b0 == 0.0f edge case: coeff[2] and coeff[4] must be 0.0f (zero divide-by-zero) */
    rc = s40_biquad_raw_to_jl_sos(0.0f, 1.0f, 2.0f, 2.0f, -0.5f, 0.25f, sos);
    CHECK_TRUE(rc == 0, "raw_to_jl_sos b0==0 failed");
    CHECK_NEAR(sos[0],  0.0f,   1.0e-7f, "b0==0 -> coeff[0]==0");
    CHECK_NEAR(sos[1], -0.125f, 1.0e-7f, "b0==0 -> coeff[1]==-a2/a0");
    CHECK_NEAR(sos[2],  0.0f,   1.0e-7f, "b0==0 -> coeff[2]==0.0f");
    CHECK_NEAR(sos[3],  0.25f,  1.0e-7f, "b0==0 -> coeff[3]==-a1/a0");
    CHECK_NEAR(sos[4],  0.0f,   1.0e-7f, "b0==0 -> coeff[4]==0.0f");

    /* Unstable complex poles: |p|^2 = -c1 = 1.2 > 1 -> unstable */
    float unstable_complex[5] = { 1.0f, -1.2f, 1.0f, 0.0f, 0.0f };
    CHECK_TRUE(!s40_biquad_sos_is_stable(unstable_complex), "complex pole outside unit circle");
    CHECK_TRUE(eq_stable_check(unstable_complex) == -1, "SDK eq_stable_check must return -1");

    /* Unstable real pole: z^2 - 2.2z + 1.05 = 0 -> p1 = 1.5 > 1 -> unstable */
    float unstable_real[5] = { 1.0f, -1.05f, 1.0f, 2.2f, 0.0f };
    CHECK_TRUE(!s40_biquad_sos_is_stable(unstable_real), "real pole outside unit circle");
    CHECK_TRUE(eq_stable_check(unstable_real) == -1, "SDK eq_stable_check real unstable");

    /* Butterworth multi-order SDK helper sanity (4th-order = 2 cascaded SOS sections) */
    float bw4[10] = { 0 };
    butterworth_lp_design(2000, 48000, 4, bw4);
    double bw4_fc_db = eval_jl_sos_mag_db(&bw4[0], 2000.0, 48000.0) +
                       eval_jl_sos_mag_db(&bw4[5], 2000.0, 48000.0);
    CHECK_NEAR(bw4_fc_db, -3.0103, 0.02, "4th-order Butterworth LPF -3.01 dB at fc");

    butterworth_hp_design(200, 48000, 3, bw4);
    double bw3_fc_db = eval_jl_sos_mag_db(&bw4[0], 200.0, 48000.0) +
                       eval_jl_sos_mag_db(&bw4[5], 200.0, 48000.0);
    CHECK_NEAR(bw3_fc_db, -3.0103, 0.02, "3rd-order Butterworth HPF -3.01 dB at fc");
}

/* --------------------------------------------------------------------------
 * 2. Frequency-Response Gain Accuracy (+-0.02 dB) Across All 8 Filter Types
 * -------------------------------------------------------------------------- */

static void test_all_eight_filter_frequency_responses(void)
{
    const uint32_t fs = 48000U;
    float sos[5];

    CHECK_TRUE(s40_audio_init() == 0, "s40_audio_init failed");
    CHECK_TRUE(s40_peq_set_driver_comp_enabled(false) == 0, "disable Stage 1 for pure Stage 2 test");

    /* Type 0: Peaking (+6.0 dB & -9.5 dB at 1000 Hz, Q=1.414) */
    s40_peq_band_t b_peak = { 1U, S40_BIQUAD_PEAKING, 1000.0f, 1.41421356f, 6.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_peak, fs, sos) == 0, "design Peaking +6 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs),       0.0, 0.02, "Peaking DC == 0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 1000.0, fs),    6.0, 0.02, "Peaking f0 == +6.0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs),   0.0, 0.02, "Peaking Nyquist == 0 dB");

    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_peak) == 0, "set band 0");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit 48k");
    CHECK_NEAR(measure_streaming_gain_db(0.0, fs, false),     0.0, 0.02, "Streaming Peaking DC");
    CHECK_NEAR(measure_streaming_gain_db(1000.0, fs, false),  6.0, 0.02, "Streaming Peaking f0");
    CHECK_NEAR(measure_streaming_gain_db(24000.0, fs, false), 0.0, 0.02, "Streaming Peaking Nyq");

    /* Type 1: Low-Shelf (+8.0 dB, f0=250 Hz, Q=0.70710678) */
    s40_peq_band_t b_ls = { 1U, S40_BIQUAD_LOW_SHELF, 250.0f, 0.70710678f, 8.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_ls, fs, sos) == 0, "design Low-Shelf");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs),     8.0, 0.02, "Low-Shelf DC == +8.0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 250.0, fs),   4.0, 0.02, "Low-Shelf f0 == +4.0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs), 0.0, 0.02, "Low-Shelf Nyquist == 0 dB");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_ls) == 0, "set LS");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit LS");
    CHECK_NEAR(measure_streaming_gain_db(0.0, fs, false),     8.0, 0.02, "Streaming LS DC");
    CHECK_NEAR(measure_streaming_gain_db(250.0, fs, false),   4.0, 0.02, "Streaming LS f0");
    CHECK_NEAR(measure_streaming_gain_db(24000.0, fs, false), 0.0, 0.02, "Streaming LS Nyq");

    /* Type 2: High-Shelf (-6.0 dB, f0=4000 Hz, Q=0.70710678) */
    s40_peq_band_t b_hs = { 1U, S40_BIQUAD_HIGH_SHELF, 4000.0f, 0.70710678f, -6.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_hs, fs, sos) == 0, "design High-Shelf");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs),      0.0, 0.02, "High-Shelf DC == 0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 4000.0, fs),  -3.0, 0.02, "High-Shelf f0 == -3.0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs), -6.0, 0.02, "High-Shelf Nyq == -6.0 dB");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_hs) == 0, "set HS");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit HS");
    CHECK_NEAR(measure_streaming_gain_db(0.0, fs, false),      0.0, 0.02, "Streaming HS DC");
    CHECK_NEAR(measure_streaming_gain_db(4000.0, fs, false),  -3.0, 0.02, "Streaming HS f0");
    CHECK_NEAR(measure_streaming_gain_db(24000.0, fs, false), -6.0, 0.02, "Streaming HS Nyq");

    /* Type 3: LPF (Butterworth Q=0.70710678, f0=2000 Hz -> -3.0103 dB at f0) */
    s40_peq_band_t b_lpf = { 1U, S40_BIQUAD_LPF, 2000.0f, 0.70710678f, 0.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_lpf, fs, sos) == 0, "design LPF");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs),     0.0,     0.02, "LPF DC == 0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 2000.0, fs), -3.0103,  0.02, "LPF f0 == -3.0103 dB");
    CHECK_TRUE(eval_jl_sos_mag_db(sos, 24000.0, fs) < -100.0,       "LPF Nyquist null");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_lpf) == 0, "set LPF");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit LPF");
    CHECK_NEAR(measure_streaming_gain_db(0.0, fs, false),    0.0,    0.02, "Streaming LPF DC");
    CHECK_NEAR(measure_streaming_gain_db(2000.0, fs, false), -3.0103, 0.02, "Streaming LPF f0");

    /* Type 4: HPF (Butterworth Q=0.70710678, f0=1000 Hz -> -3.0103 dB at f0) */
    s40_peq_band_t b_hpf = { 1U, S40_BIQUAD_HPF, 1000.0f, 0.70710678f, 0.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_hpf, fs, sos) == 0, "design HPF");
    CHECK_TRUE(eval_jl_sos_mag_db(sos, 0.0, fs) < -100.0,            "HPF DC null");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 1000.0, fs), -3.0103,  0.02, "HPF f0 == -3.0103 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs), 0.0,     0.02, "HPF Nyquist == 0 dB");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_hpf) == 0, "set HPF");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit HPF");
    CHECK_NEAR(measure_streaming_gain_db(1000.0, fs, false),  -3.0103, 0.02, "Streaming HPF f0");
    CHECK_NEAR(measure_streaming_gain_db(24000.0, fs, false),  0.0,    0.02, "Streaming HPF Nyq");

    /* Type 5: Notch (Band-Reject at 3000 Hz, Q=2.0) */
    s40_peq_band_t b_notch = { 1U, S40_BIQUAD_NOTCH, 3000.0f, 2.0f, 0.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_notch, fs, sos) == 0, "design Notch");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs),     0.0, 0.02, "Notch DC == 0 dB");
    CHECK_TRUE(eval_jl_sos_mag_db(sos, 3000.0, fs) < -90.0,     "Notch deep null at f0");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs), 0.0, 0.02, "Notch Nyquist == 0 dB");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_notch) == 0, "set Notch");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit Notch");
    CHECK_NEAR(measure_streaming_gain_db(0.0, fs, false),     0.0, 0.02, "Streaming Notch DC");
    CHECK_TRUE(measure_streaming_gain_db(3000.0, fs, false) < -60.0,     "Streaming Notch null");
    CHECK_NEAR(measure_streaming_gain_db(24000.0, fs, false), 0.0, 0.02, "Streaming Notch Nyq");

    /* Type 6: Band-Pass (Constant 0 dB peak at 1500 Hz, Q=2.0) */
    s40_peq_band_t b_bpf = { 1U, S40_BIQUAD_BANDPASS, 1500.0f, 2.0f, 0.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_bpf, fs, sos) == 0, "design BandPass");
    CHECK_TRUE(eval_jl_sos_mag_db(sos, 0.0, fs) < -100.0,       "BPF DC null");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 1500.0, fs), 0.0, 0.02,  "BPF f0 == 0.0 dB");
    CHECK_TRUE(eval_jl_sos_mag_db(sos, 24000.0, fs) < -100.0,   "BPF Nyquist null");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_bpf) == 0, "set BPF");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit BPF");
    CHECK_NEAR(measure_streaming_gain_db(1500.0, fs, false), 0.0, 0.02, "Streaming BPF f0");

    /* Type 7: All-Pass (0.00 dB everywhere across DC, f0, Nyquist!) */
    s40_peq_band_t b_apf = { 1U, S40_BIQUAD_ALLPASS, 2500.0f, 1.2f, 0.0f };
    CHECK_TRUE(s40_biquad_design_sos(&b_apf, fs, sos) == 0, "design AllPass");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs),     0.0, 0.02, "AllPass DC == 0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 2500.0, fs),  0.0, 0.02, "AllPass f0 == 0 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs), 0.0, 0.02, "AllPass Nyquist == 0 dB");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &b_apf) == 0, "set APF");
    CHECK_TRUE(s40_peq_commit(fs) == 0, "commit APF");
    CHECK_NEAR(measure_streaming_gain_db(0.0, fs, false),     0.0, 0.02, "Streaming APF DC");
    CHECK_NEAR(measure_streaming_gain_db(2500.0, fs, false),  0.0, 0.02, "Streaming APF f0");
    CHECK_NEAR(measure_streaming_gain_db(24000.0, fs, false), 0.0, 0.02, "Streaming APF Nyq");
}

/* --------------------------------------------------------------------------
 * 3. Ultrasonic 30 kHz Band @ 96 kHz LDAC vs Auto-Bypass @ 48 kHz LE Audio/UAC
 * -------------------------------------------------------------------------- */

static void test_ultrasonic_nyquist_guard_roundtrip(void)
{
    CHECK_TRUE(s40_audio_init() == 0, "re-init audio");
    CHECK_TRUE(s40_peq_set_driver_comp_enabled(false) == 0, "disable Stage 1");

    const s40_peq_band_t ultra_30k = {
        .enabled = 1U,
        .type    = (uint8_t)S40_BIQUAD_PEAKING,
        .freq_hz = 30000.0f,
        .q       = 1.0f,
        .gain_db = 6.0f
    };
    const s40_peq_band_t audible_1k = {
        .enabled = 1U,
        .type    = (uint8_t)S40_BIQUAD_PEAKING,
        .freq_hz = 1000.0f,
        .q       = 1.0f,
        .gain_db = -4.0f
    };

    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 0U, &audible_1k) == 0, "set 1 kHz band");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_BOTH, 5U, &ultra_30k) == 0, "set 30 kHz band");

    /* 1. Open 96 kHz LDAC stream (Nyquist guard = 43,200 Hz) -> 30 kHz is ACTIVE */
    CHECK_TRUE(s40_audio_pipeline_open(S40_STREAM_A2DP, 96000U, 24U) == 0, "open 96k LDAC");
    s40_hw_eq_slot_t slot5_96k;
    CHECK_TRUE(s40_hw_eq_read_slot(5U, &slot5_96k) == 0, "read slot 5 @ 96k");
    CHECK_TRUE(fabsf(slot5_96k.coeff[0] - 1.0f) > 0.05f, "30 kHz band must be active @ 96 kHz");
    CHECK_NEAR(measure_streaming_gain_db(30000.0, 96000U, false), 6.0, 0.02,
               "30 kHz band gain == +6.0 dB @ 96 kHz LDAC");

    /* 2. Switch to 48 kHz LE Audio CIS (Nyquist guard = 21,600 Hz) -> 30 kHz AUTO-BYPASSED */
    CHECK_TRUE(s40_audio_pipeline_open(S40_STREAM_LE_CIS, 48000U, 24U) == 0, "open 48k LC3");
    s40_hw_eq_slot_t slot5_48k;
    CHECK_TRUE(s40_hw_eq_read_slot(5U, &slot5_48k) == 0, "read slot 5 @ 48k");
    CHECK_NEAR(slot5_48k.coeff[0], 1.0f, 1.0e-7f, "30 kHz auto-bypassed coeff[0]==1 @ 48k");
    CHECK_NEAR(slot5_48k.coeff[1], 0.0f, 1.0e-7f, "30 kHz auto-bypassed coeff[1]==0 @ 48k");
    CHECK_NEAR(slot5_48k.coeff[2], 0.0f, 1.0e-7f, "30 kHz auto-bypassed coeff[2]==0 @ 48k");
    CHECK_NEAR(slot5_48k.coeff[3], 0.0f, 1.0e-7f, "30 kHz auto-bypassed coeff[3]==0 @ 48k");
    CHECK_NEAR(slot5_48k.coeff[4], 0.0f, 1.0e-7f, "30 kHz auto-bypassed coeff[4]==0 @ 48k");

    /* User's 30 kHz band specification MUST remain intact in state! */
    s40_peq_band_t readback = { 0 };
    CHECK_TRUE(s40_peq_get_band(S40_PEQ_CH_LEFT, 5U, &readback) == 0, "get band 5");
    CHECK_TRUE(readback.enabled == 1U, "30 kHz band spec still enabled");
    CHECK_NEAR(readback.freq_hz, 30000.0f, 1.0e-3f, "30 kHz freq_hz preserved");
    CHECK_NEAR(readback.gain_db, 6.0f,     1.0e-3f, "30 kHz gain_db preserved");
    /* Audible 1 kHz band remains active at 48 kHz */
    CHECK_NEAR(measure_streaming_gain_db(1000.0, 48000U, false), -4.0, 0.02,
               "1 kHz band still active @ 48 kHz");

    /* 3. Switch back to 96 kHz UAC -> 30 kHz band automatically re-activates! */
    CHECK_TRUE(s40_audio_pipeline_open(S40_STREAM_USB_UAC, 96000U, 24U) == 0, "re-open 96k UAC");
    CHECK_NEAR(measure_streaming_gain_db(30000.0, 96000U, false), 6.0, 0.02,
               "30 kHz band re-activated @ 96 kHz UAC");
}

/* --------------------------------------------------------------------------
 * 4. 64-Band Independent L/R Two-Tier Spill Layout (20 Tier-1 + 108 Tier-2)
 * -------------------------------------------------------------------------- */

static void test_64band_lr_spill_layout_and_independence(void)
{
    CHECK_TRUE(s40_audio_init() == 0, "re-init audio");
    CHECK_TRUE(s40_peq_set_driver_comp_enabled(false) == 0, "disable Stage 1");

    /* Configure asymmetric L/R preamps: Left = -3.0 dB, Right = +1.5 dB */
    CHECK_TRUE(s40_peq_set_preamp(-3.0f, 1.5f) == 0, "set asymmetric preamp");

    /* Populate bands across Tier-1 (slot 0, slot 19) and Tier-2 spill (slot 20..127) */
    const s40_peq_band_t l_band0  = { 1U, S40_BIQUAD_PEAKING,  500.0f, 2.0f,  5.0f };
    const s40_peq_band_t l_band19 = { 1U, S40_BIQUAD_PEAKING, 1500.0f, 2.0f, -3.0f };
    const s40_peq_band_t l_band20 = { 1U, S40_BIQUAD_PEAKING, 3000.0f, 2.0f,  4.0f };
    const s40_peq_band_t l_band63 = { 1U, S40_BIQUAD_PEAKING, 8000.0f, 3.0f,  6.0f };

    const s40_peq_band_t r_band0  = { 1U, S40_BIQUAD_PEAKING,  500.0f, 2.0f, -4.0f };
    const s40_peq_band_t r_band63 = { 1U, S40_BIQUAD_PEAKING, 8000.0f, 3.0f, -6.0f };

    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_LEFT,  0U,  &l_band0)  == 0, "L[0]");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_LEFT,  19U, &l_band19) == 0, "L[19]");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_LEFT,  20U, &l_band20) == 0, "L[20]");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_LEFT,  63U, &l_band63) == 0, "L[63]");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_RIGHT, 0U,  &r_band0)  == 0, "R[0]");
    CHECK_TRUE(s40_peq_set_band(S40_PEQ_CH_RIGHT, 63U, &r_band63) == 0, "R[63]");

    CHECK_TRUE(s40_peq_commit(48000U) == 0, "commit 64-band L/R");

    /* Verify JL_EQ CON0 & FLT_ADR hardware register setup */
    const uint32_t con0 = s40_hw_eq_get_con0();
    const uint32_t nsec_minus1 = (con0 >> 16) & 0x3FU;
    const uint32_t nch_minus1  = (con0 >> 8) & 0x07U;
    CHECK_TRUE(nsec_minus1 == 63U, "CON0[21:16] must encode 64 sections (63)");
    CHECK_TRUE(nch_minus1 == 1U,   "CON0[10:8] must encode 2 stereo channels (1)");

    const s40_hw_eq_slot_t *tier1 = s40_hw_eq_get_tier1_slots();
    const s40_hw_eq_slot_t *tier2 = s40_hw_eq_get_tier2_slots();
    CHECK_TRUE(tier1 != NULL && tier2 != NULL && tier1 != tier2, "distinct Tier-1 and Tier-2");
    CHECK_TRUE(s40_hw_eq_get_flt_adr() == (uint32_t)(uintptr_t)tier2,
               "JL_EQ->FLT_ADR points to Tier-2 spill base");

    /* Verify exact slot mapping:
     *   L[0..19]  -> Tier-1[0..19]
     *   L[20..63] -> Tier-2[0..43]
     *   R[0..63]  -> Tier-2[44..107] (total Tier-2 = 108 slots!)
     */
    float raw_l0[5], raw_l20[5], raw_r0[5], raw_r63[5];
    (void)s40_biquad_design_sos(&l_band0,  48000U, raw_l0);
    (void)s40_biquad_design_sos(&l_band20, 48000U, raw_l20);
    (void)s40_biquad_design_sos(&r_band0,  48000U, raw_r0);
    (void)s40_biquad_design_sos(&r_band63, 48000U, raw_r63);

    CHECK_NEAR(tier1[0].coeff[0],  raw_l0[0] * eq_db2mag(-3.0f), 1.0e-6f,
               "Tier-1[0] holds L[0] * preamp_l");
    CHECK_NEAR(tier2[0].coeff[0],  raw_l20[0], 1.0e-6f,
               "Tier-2[0] holds L[20] (first spill slot)");
    CHECK_NEAR(tier2[44].coeff[0], raw_r0[0] * eq_db2mag(1.5f), 1.0e-6f,
               "Tier-2[44] holds R[0] * preamp_r (slot 64)");
    CHECK_NEAR(tier2[107].coeff[0], raw_r63[0], 1.0e-6f,
               "Tier-2[107] holds R[63] (last of 108 spill slots = slot 127)");

    /* Verify DC gain equals exact L vs R preamp (-3.0 dB Left vs +1.5 dB Right) */
    CHECK_NEAR(measure_streaming_gain_db(0.0, 48000U, false), -3.0, 0.02, "Left DC preamp -3.0 dB");
    CHECK_NEAR(measure_streaming_gain_db(0.0, 48000U, true),   1.5, 0.02, "Right DC preamp +1.5 dB");

    /* Verify band 63 at 8 kHz works independently on Left (Tier-2[43]) vs Right (Tier-2[107]) */
    /* Expected 8 kHz gain: Left ~ -3.0 + 6.0 = +3.0 dB (plus tiny tail from lower bands),
     * check against exact sum of all 64 cascaded analytical sections! */
    double expected_l_8k = 0.0;
    double expected_r_8k = 0.0;
    for (uint32_t s = 0U; s < 64U; ++s) {
        s40_hw_eq_slot_t sl, sr;
        (void)s40_hw_eq_read_slot(s, &sl);
        (void)s40_hw_eq_read_slot(64U + s, &sr);
        expected_l_8k += eval_jl_sos_mag_db(sl.coeff, 8000.0, 48000.0);
        expected_r_8k += eval_jl_sos_mag_db(sr.coeff, 8000.0, 48000.0);
    }
    CHECK_NEAR(measure_streaming_gain_db(8000.0, 48000U, false), expected_l_8k, 0.02,
               "64-band Left 8 kHz (through slot 63)");
    CHECK_NEAR(measure_streaming_gain_db(8000.0, 48000U, true),  expected_r_8k, 0.02,
               "64-band Right 8 kHz (through slot 127)");
}

/* --------------------------------------------------------------------------
 * 5. Stage 1 Factory Driver Compensation & Glitch-Free Live Crossfade
 * -------------------------------------------------------------------------- */

static void test_stage1_driver_comp_and_crossfade(void)
{
    CHECK_TRUE(s40_audio_init() == 0, "init audio with Stage 1 enabled by default");
    CHECK_TRUE(s40_peq_get_driver_comp_enabled(), "Stage 1 enabled on boot");

    /* Stock S40 Mode 0 has -6.0 dB global_gain + -7.0 dB @ 6200 Hz resonance notch */
    double g_6200_comp_on = measure_streaming_gain_db(6200.0, 48000U, false);
    CHECK_TRUE(g_6200_comp_on < -12.5 && g_6200_comp_on > -14.2,
               "Stage 1 S40 driver curve notches 6.2 kHz (~-13.2 dB)");

    /* Toggle Stage 1 off mid-stream and verify crossfade smoothness + flat 0.00 dB */
    float xfade_buf[256];
    for (uint32_t n = 0U; n < 256U; ++n) {
        xfade_buf[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / 48000.0);
    }
    CHECK_TRUE(s40_peq_process_reference_f32(xfade_buf, NULL, 128U) == 0, "prime stream");
    float prev_sample = xfade_buf[127];

    CHECK_TRUE(s40_peq_set_driver_comp_enabled(false) == 0, "toggle Stage 1 off live");
    CHECK_TRUE(s40_peq_process_reference_f32(&xfade_buf[128], NULL, 128U) == 0, "run crossfade");

    /* Max step for a 0.5-amp 1 kHz sine @ 48 kHz is ~0.065; verify zero click spike */
    float max_delta = fabsf(xfade_buf[128] - prev_sample);
    for (uint32_t n = 129U; n < 256U; ++n) {
        float d = fabsf(xfade_buf[n] - xfade_buf[n - 1U]);
        if (d > max_delta) {
            max_delta = d;
        }
    }
    CHECK_TRUE(max_delta < 0.12f, "live crossfade free of step discontinuity");
    CHECK_NEAR(measure_streaming_gain_db(6200.0, 48000U, false), 0.0, 0.01,
               "Stage 1 disabled + flat UserPEQ == 0.00 dB");
}

/* --------------------------------------------------------------------------
 * 6. Verbatim Factory ANC Controller & 0x7081 -> 0x7082 Migration Tests
 * -------------------------------------------------------------------------- */

static uint16_t test_crc16_xmodem(const uint8_t *data, size_t len)
{
    uint16_t crc = 0x0000U;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void test_anc_controller_and_partition_migration(void)
{
    CHECK_TRUE(s40_audio_init() == 0, "init audio");
    CHECK_TRUE(s40_anc_get_mode() == S40_ANC_OFF, "default ANC OFF");

    CHECK_TRUE(s40_anc_set_mode(S40_ANC_ON, S40_ANC_DEPTH_MILD, false) == 0, "ANC Mild");
    CHECK_TRUE(s40_anc_get_mode() == S40_ANC_ON, "mode ON");
    CHECK_TRUE(s40_anc_get_fade_gain_q14() == S40_ANC_GAIN_Q14_MILD, "Q14 4096");

    CHECK_TRUE(s40_anc_set_mode(S40_ANC_ON, S40_ANC_DEPTH_MODERATE, true) == 0, "ANC Mod+Wind");
    CHECK_TRUE(s40_anc_get_fade_gain_q14() == S40_ANC_GAIN_Q14_MODERATE, "Q14 8192");
    CHECK_TRUE(s40_anc_get_wind_noise_cancel(), "wind noise cancel active");

    CHECK_TRUE(s40_anc_set_mode(S40_ANC_ON, S40_ANC_DEPTH_DEEP, false) == 0, "ANC Deep");
    CHECK_TRUE(s40_anc_get_fade_gain_q14() == S40_ANC_GAIN_Q14_DEEP, "Q14 16384");

    CHECK_TRUE(s40_anc_set_mode(S40_ANC_TRANSPARENCY, S40_ANC_DEPTH_DEEP, false) == 0, "Trans");
    CHECK_TRUE(s40_anc_get_mode() == S40_ANC_TRANSPARENCY, "mode TRANSPARENCY");

    CHECK_TRUE(s40_anc_set_mode(S40_ANC_ADAPTIVE, S40_ANC_DEPTH_DEEP, true) == 0, "Adaptive");
    CHECK_TRUE(s40_anc_get_mode() == S40_ANC_ADAPTIVE, "mode ADAPTIVE");

    /* Construct a synthetic S40 v0x7081 ANCIF (256 B) partition & verify +2 migration */
    uint8_t ancif[256];
    memset(ancif, 0, sizeof(ancif));
    const uint32_t total_len = 252U;
    memcpy(&ancif[0], &total_len, 4U);
    ancif[6] = 0x81U; ancif[7] = 0x98U; /* group_type = 0x9881 */
    ancif[8] = 246U;  ancif[9] = 0U;    /* group_len  = 246 */
    memcpy(&ancif[10], "ANCGAIN01\0", 10U);
    ancif[20] = 0x81U; ancif[21] = 0x70U; /* version = 0x7081 (stock S40) */
    ancif[22] = 3U;                       /* dac_gain = 3 */
    ancif[23] = 3U;                       /* l_ffmic_gain = 3 -> should migrate to 5 */
    ancif[24] = 1U;                       /* l_fbmic_gain = 1 -> should migrate to 3 */
    ancif[25] = 3U;                       /* r_ffmic_gain = 3 -> should migrate to 5 */
    ancif[26] = 1U;                       /* r_fbmic_gain = 1 -> should migrate to 3 */
    ancif[154] = 1U;                      /* test mic_cmp_en forced back to 0 */
    uint16_t crc = test_crc16_xmodem(&ancif[6], total_len - 2U);
    ancif[4] = (uint8_t)(crc & 0xFFU);
    ancif[5] = (uint8_t)((crc >> 8) & 0xFFU);

    CHECK_TRUE(s40_anc_verify_and_migrate_gains(ancif) == 0, "ANCIF v0x7081 verify+migrate");
    CHECK_TRUE(ancif[20] == 0x82U && ancif[21] == 0x70U, "migrated version == 0x7082");
    CHECK_TRUE(ancif[23] == 5U && ancif[24] == 3U && ancif[25] == 5U && ancif[26] == 3U,
               "+2 mic gain index migration exact");
    CHECK_TRUE(ancif[154] == 0U, "mic_cmp_en forced to 0 (VM ID 8 protected)");

    /* Construct a synthetic S40 v0x00A4 ANCIF1 (988 B) partition & verify CRC + version */
    uint8_t ancif1[988];
    memset(ancif1, 0, sizeof(ancif1));
    const uint32_t c_tlen = 984U;
    memcpy(&ancif1[0], &c_tlen, 4U);
    ancif1[6] = 0xC1U; ancif1[7] = 0x98U;      /* group_type = 0x98C1 */
    ancif1[8] = (uint8_t)(978U & 0xFFU);
    ancif1[9] = (uint8_t)((978U >> 8) & 0xFFU); /* group_len = 978 */
    memcpy(&ancif1[10], "ANCCOEF01\0", 10U);
    ancif1[20] = 0xA4U; ancif1[21] = 0x00U;    /* version = 0x00A4 */
    ancif1[22] = 0x01U; ancif1[23] = 0x00U;    /* cnt = 1 scene */
    uint16_t ccrc = test_crc16_xmodem(&ancif1[6], c_tlen - 2U);
    ancif1[4] = (uint8_t)(ccrc & 0xFFU);
    ancif1[5] = (uint8_t)((ccrc >> 8) & 0xFFU);

    CHECK_TRUE(s40_anc_verify_coeff_partition(ancif1, sizeof(ancif1)) == 0,
               "ANCIF1 v0x00A4 verify");
}

/* --------------------------------------------------------------------------
 * 7. Verify Compiled Plaintext TLV assets/stream.bin
 * -------------------------------------------------------------------------- */

static void test_compiled_stream_bin_verifier(void)
{
    static const char *const candidates[] = {
        "assets/stream.bin",
        "../assets/stream.bin",
        "s40-firmware/assets/stream.bin"
    };

    FILE *fp = NULL;
    for (size_t i = 0U; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        fp = fopen(candidates[i], "rb");
        if (fp != NULL) {
            break;
        }
    }

    CHECK_TRUE(fp != NULL, "locate compiled assets/stream.bin");
    if (fp == NULL) {
        return;
    }

    uint8_t buf[16384];
    const size_t nread = fread(buf, 1U, sizeof(buf), fp);
    fclose(fp);

    CHECK_TRUE(nread > 256U && nread < sizeof(buf), "assets/stream.bin valid length");

    /* 1. Must be unencrypted plaintext TLV (magic != 0x534A 'JS', Chunk 0 at offset 0) */
    const uint16_t magic = (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    CHECK_TRUE(magic != 0x534AU, "stream.bin must not be 'JS' encrypted");
    CHECK_TRUE(buf[0] == 0x00U, "Chunk 0 (pipelines) must be at offset 0");

    /* 2. Walk all top-level TLV chunks & audit Chunk 0, 4, 8 invariants */
    uint32_t seen_mask = 0U;
    bool found_limiter_32b = false;
    bool found_a2dp_24b = false;
    bool found_lea_24b = false;
    size_t pos = 0U;

    while (pos + 4U <= nread) {
        const uint8_t ctype = buf[pos];
        const uint32_t plen = (((uint32_t)buf[pos + 1U] & 0x03U) << 16) |
                              (uint32_t)buf[pos + 2U] |
                              ((uint32_t)buf[pos + 3U] << 8);
        CHECK_TRUE(pos + 4U + plen <= nread, "TLV chunk within file bounds");
        if (pos + 4U + plen > nread) {
            break;
        }
        if (ctype < 16U) {
            seen_mask |= (1UL << ctype);
        }

        const uint8_t *p = &buf[pos + 4U];
        if (ctype == 0U) {
            /* Scan pipeline edges for forbidden Spatial / 16-bit WDRC UUIDs */
            size_t o = 0U;
            while (o + 4U <= plen) {
                const uint16_t elen = (uint16_t)((uint16_t)p[o + 2U] | ((uint16_t)p[o + 3U] << 8));
                for (size_t e = 0U; e + 8U <= elen && (o + 4U + e + 8U) <= plen; e += 8U) {
                    const uint16_t su = (uint16_t)((uint16_t)p[o + 4U + e] |
                                                   ((uint16_t)p[o + 5U + e] << 8));
                    const uint16_t du = (uint16_t)((uint16_t)p[o + 8U + e] |
                                                   ((uint16_t)p[o + 9U + e] << 8));
                    CHECK_TRUE(su != 0x83E1U && du != 0x83E1U, "zero SPATIAL_EFFECTS (0x83E1)");
                    CHECK_TRUE(su != 0xA4E1U && du != 0xA4E1U, "zero EFFECT_DEV0 (0xA4E1)");
                    CHECK_TRUE(su != 0xD911U && du != 0xD911U, "zero SOUND_SPLITTER (0xD911)");
                    CHECK_TRUE(su != 0x665CU && du != 0x665CU, "zero 2BAND_MERGE (0x665C)");
                    CHECK_TRUE(su != 0xDEFEU && du != 0xDEFEU, "zero 16-bit WDRC (0xDEFE)");
                }
                o += 4U + elen;
            }
        } else if (ctype == 4U) {
            /* Verify 32b->32b port width (01 01) on NODE_UUID_LIMITER (0x4E5B) */
            for (size_t o = 0U; o + 7U <= plen; o += 7U) {
                const uint16_t uu = (uint16_t)((uint16_t)p[o + 2U] | ((uint16_t)p[o + 3U] << 8));
                if (uu == 0x4E5BU && p[o + 5U] == 1U && p[o + 6U] == 1U) {
                    found_limiter_32b = true;
                }
            }
        } else if (ctype == 8U) {
            /* Verify 24-bit Hi-Res flag enabled on A2DP (0xD96F) & LE Audio (0x99AA) */
            for (size_t o = 0U; o + 5U <= plen; o += 5U) {
                const uint16_t pu = (uint16_t)((uint16_t)p[o] | ((uint16_t)p[o + 1U] << 8));
                if (pu == 0xD96FU && p[o + 4U] == 1U) {
                    found_a2dp_24b = true;
                }
                if (pu == 0x99AAU && p[o + 4U] == 1U) {
                    found_lea_24b = true;
                }
            }
        }
        pos += 4U + plen;
    }

    CHECK_TRUE(pos == nread, "TLV chunks cover exact file length");
    const uint32_t req_chunks = (1UL << 0) | (1UL << 2) | (1UL << 3) |
                                (1UL << 4) | (1UL << 5) | (1UL << 7) | (1UL << 8);
    CHECK_TRUE((seen_mask & req_chunks) == req_chunks, "all required TLV chunks 0,2,3,4,5,7,8 present");
    CHECK_TRUE(found_limiter_32b, "32-bit LIMITER (0x4E5B port 0101) present");
    CHECK_TRUE(found_a2dp_24b && found_lea_24b, "24-bit Q23 enabled on A2DP and LE Audio");
}

int main(void)
{
    test_factored_sos_convention_and_stability();
    test_all_eight_filter_frequency_responses();
    test_ultrasonic_nyquist_guard_roundtrip();
    test_64band_lr_spill_layout_and_independence();
    test_stage1_driver_comp_and_crossfade();
    test_anc_controller_and_partition_migration();
    test_compiled_stream_bin_verifier();

    if (g_failures != 0) {
        fprintf(stderr, "[FAILED] test_hw_eq_sos: %d assertion(s) failed.\n", g_failures);
        return 1;
    }
    printf("[PASS] test_hw_eq_sos: all SOS math, +-0.02 dB FR, 96k/48k Nyquist guard, "
           "128-slot Tier1/Tier2 spill, Stage-1 S40 curve, ANC migration, and stream.bin checks passed!\n");
    return 0;
}
