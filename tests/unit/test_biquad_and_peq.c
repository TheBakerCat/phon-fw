/*
 * Unit Test Suite: RBJ 8-Filter Factored SOS, 64-Band L/R PEQ & Stage-1 S40 Curve
 */

#include "phon/board/descriptor.h"
#include "phon/dsp/biquad_sos.h"
#include "phon/dsp/peq_engine.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_PI_D 3.14159265358979323846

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

static double eval_jl_sos_mag_db(const float sos[5], double freq_hz, double fs_hz)
{
    const double w  = (2.0 * TEST_PI_D * freq_hz) / fs_hz;
    const double c1 = cos(w), s1 = sin(w);
    const double c2 = cos(2.0 * w), s2 = sin(2.0 * w);
    const double nr = (double)sos[0] * (1.0 + (double)sos[4] * c1 + (double)sos[2] * c2);
    const double ni = (double)sos[0] * (-(double)sos[4] * s1 - (double)sos[2] * s2);
    const double dr = 1.0 - (double)sos[3] * c1 - (double)sos[1] * c2;
    const double di = (double)sos[3] * s1 + (double)sos[1] * s2;
    const double nm = hypot(nr, ni), dm = hypot(dr, di);
    return (nm <= 1.0e-30) ? -300.0 : (20.0 * log10(nm / dm));
}

static double measure_streaming_gain_db(double freq_hz, uint32_t fs_hz, bool right_ch)
{
    enum { WARMUP = 2048, MEAS = 4096, TOTAL = 6144 };
    float buf_l[TOTAL], buf_r[TOTAL];

    for (uint32_t n = 0u; n < TOTAL; n++) {
        float x = 0.5f;
        if (freq_hz > 0.0 && fabs(freq_hz - (0.5 * (double)fs_hz)) < 1.0e-6) {
            x = ((n & 1u) == 0u) ? 0.5f : -0.5f;
        } else if (freq_hz > 0.0) {
            x = 0.5f * (float)sin((2.0 * TEST_PI_D * freq_hz * (double)n) / (double)fs_hz);
        }
        buf_l[n] = x;
        buf_r[n] = x;
    }

    CHECK_TRUE(phon_peq_process_reference_f32(buf_l, buf_r, TOTAL) == 0, "DF2T process");
    const float *out = right_ch ? buf_r : buf_l;
    double sq_in = 0.0, sq_out = 0.0;
    for (uint32_t n = WARMUP; n < TOTAL; n++) {
        double xi = 0.5;
        if (freq_hz > 0.0 && fabs(freq_hz - (0.5 * (double)fs_hz)) < 1.0e-6) {
            xi = ((n & 1u) == 0u) ? 0.5 : -0.5;
        } else if (freq_hz > 0.0) {
            xi = 0.5 * sin((2.0 * TEST_PI_D * freq_hz * (double)n) / (double)fs_hz);
        }
        sq_in  += xi * xi;
        sq_out += (double)out[n] * (double)out[n];
    }
    return (sq_out <= 1.0e-30) ? -300.0 : (10.0 * log10(sq_out / sq_in));
}

static void test_sos_algebra_and_stability(void)
{
    float sos[5] = {0};
    CHECK_TRUE(phon_biquad_raw_to_jl_sos(2.0f, 3.0f, 5.0f, 4.0f, -1.0f, 0.5f, sos) == 0, "valid SOS");
    CHECK_NEAR(sos[0],  0.5f,   1.0e-6, "b0/a0");
    CHECK_NEAR(sos[1], -0.125f, 1.0e-6, "-a2/a0");
    CHECK_NEAR(sos[2],  2.5f,   1.0e-6, "b2/b0");
    CHECK_NEAR(sos[3],  0.25f,  1.0e-6, "-a1/a0");
    CHECK_NEAR(sos[4],  1.5f,   1.0e-6, "b1/b0");
    CHECK_TRUE(phon_biquad_sos_is_stable(sos) && eq_stable_check(sos) == 0, "stable poles");

    CHECK_TRUE(phon_biquad_raw_to_jl_sos(0.0f, 1.0f, 2.0f, 2.0f, -0.5f, 0.25f, sos) == 0, "b0==0 guard");
    CHECK_NEAR(sos[2], 0.0f, 1.0e-7, "b0==0 -> c2==0");
    CHECK_NEAR(sos[4], 0.0f, 1.0e-7, "b0==0 -> c4==0");

    float unst_c[5] = {1.0f, -1.2f, 1.0f, 0.0f, 0.0f};
    float unst_r[5] = {1.0f, -1.05f, 1.0f, 2.2f, 0.0f};
    CHECK_TRUE(!phon_biquad_sos_is_stable(unst_c) && eq_stable_check(unst_c) == -1, "unstable complex");
    CHECK_TRUE(!phon_biquad_sos_is_stable(unst_r) && eq_stable_check(unst_r) == -1, "unstable real");

    float bw4[10] = {0};
    butterworth_lp_design(2000, 48000, 4, bw4);
    CHECK_NEAR(eval_jl_sos_mag_db(&bw4[0], 2000.0, 48000.0) +
               eval_jl_sos_mag_db(&bw4[5], 2000.0, 48000.0), -3.0103, 0.02, "BW4 LPF -3.01 dB");
    butterworth_hp_design(200, 48000, 3, bw4);
    CHECK_NEAR(eval_jl_sos_mag_db(&bw4[0], 200.0, 48000.0) +
               eval_jl_sos_mag_db(&bw4[5], 200.0, 48000.0), -3.0103, 0.02, "BW3 HPF -3.01 dB");
}

static void test_all_eight_filter_types(void)
{
    const uint32_t fs = 48000u;
    float sos[5];
    phon_peq_init();
    CHECK_TRUE(phon_peq_set_driver_comp_enabled(false) == 0, "disable Stage 1");

    const phon_peq_band_t pk = {1u, PHON_BIQUAD_PEAKING, 1000.0f, 1.41421356f, 6.0f};
    CHECK_TRUE(phon_biquad_design_sos(&pk, fs, sos) == 0, "design PK");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 1000.0, fs), 6.0, 0.02, "PK +6 dB");
    (void)phon_peq_set_band(PHON_PEQ_CH_BOTH, 0u, &pk); (void)phon_peq_commit(fs);
    CHECK_NEAR(measure_streaming_gain_db(1000.0, fs, false), 6.0, 0.02, "DF2T PK +6 dB");

    const phon_peq_band_t ls = {1u, PHON_BIQUAD_LOW_SHELF, 250.0f, 0.70710678f, 8.0f};
    CHECK_TRUE(phon_biquad_design_sos(&ls, fs, sos) == 0, "design LS");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 0.0, fs), 8.0, 0.02, "LS DC +8 dB");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 250.0, fs), 4.0, 0.02, "LS f0 +4 dB");

    const phon_peq_band_t hs = {1u, PHON_BIQUAD_HIGH_SHELF, 4000.0f, 0.70710678f, -6.0f};
    CHECK_TRUE(phon_biquad_design_sos(&hs, fs, sos) == 0, "design HS");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 24000.0, fs), -6.0, 0.02, "HS Nyq -6 dB");

    const phon_peq_band_t lp = {1u, PHON_BIQUAD_LPF, 2000.0f, 0.70710678f, 0.0f};
    CHECK_TRUE(phon_biquad_design_sos(&lp, fs, sos) == 0, "design LPF");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 2000.0, fs), -3.0103, 0.02, "LPF -3.01 dB");

    const phon_peq_band_t hp = {1u, PHON_BIQUAD_HPF, 1000.0f, 0.70710678f, 0.0f};
    CHECK_TRUE(phon_biquad_design_sos(&hp, fs, sos) == 0, "design HPF");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 1000.0, fs), -3.0103, 0.02, "HPF -3.01 dB");

    const phon_peq_band_t nt = {1u, PHON_BIQUAD_NOTCH, 3000.0f, 2.0f, 0.0f};
    CHECK_TRUE(phon_biquad_design_sos(&nt, fs, sos) == 0, "design Notch");
    CHECK_TRUE(eval_jl_sos_mag_db(sos, 3000.0, fs) < -90.0, "Notch deep null");

    const phon_peq_band_t bp = {1u, PHON_BIQUAD_BANDPASS, 1500.0f, 2.0f, 0.0f};
    CHECK_TRUE(phon_biquad_design_sos(&bp, fs, sos) == 0, "design BPF");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 1500.0, fs), 0.0, 0.02, "BPF 0 dB peak");

    const phon_peq_band_t ap = {1u, PHON_BIQUAD_ALLPASS, 2500.0f, 1.2f, 0.0f};
    CHECK_TRUE(phon_biquad_design_sos(&ap, fs, sos) == 0, "design APF");
    CHECK_NEAR(eval_jl_sos_mag_db(sos, 2500.0, fs), 0.0, 0.02, "APF 0 dB");
}

static void test_nyquist_guard_and_64band_lr_and_xfade(void)
{
    phon_peq_init();
    CHECK_TRUE(phon_peq_get_driver_comp_enabled(), "Stage 1 enabled at init");
    double g6200 = measure_streaming_gain_db(6200.0, 48000u, false);
    if (phon_driver_curve_get_bands(NULL, PHON_DRIVER_COMP_BANDS) > 0u) {
        const double expect_6200 = -8.0 + (double)phon_driver_curve_global_gain_db();
        CHECK_TRUE(g6200 < (expect_6200 + 0.5) && g6200 > (expect_6200 - 1.5),
                   "Stage 1 driver curve notches 6.2 kHz (-8 dB + global makeup gain)");
    } else {
        CHECK_NEAR(g6200, 0.0, 0.05, "Flat 0-band driver curve passes 6.2 kHz at 0 dB");
    }

    /* Live 64-frame raised-cosine crossfade check */
    float xbuf[256];
    for (uint32_t n = 0u; n < 256u; n++) {
        xbuf[n] = 0.5f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / 48000.0);
    }
    CHECK_TRUE(phon_peq_process_reference_f32(xbuf, NULL, 128u) == 0, "prime stream");
    float prev = xbuf[127];
    CHECK_TRUE(phon_peq_set_driver_comp_enabled(false) == 0, "toggle Stage 1 off");
    CHECK_TRUE(phon_peq_process_reference_f32(&xbuf[128], NULL, 128u) == 0, "run xfade");
    float max_step = fabsf(xbuf[128] - prev);
    for (uint32_t n = 129u; n < 256u; n++) {
        float d = fabsf(xbuf[n] - xbuf[n - 1u]);
        if (d > max_step) max_step = d;
    }
    CHECK_TRUE(max_step < 0.12f, "64-frame crossfade click-free");

    /* 96 kHz vs 48 kHz ultrasonic Nyquist guard + 64-band L/R independence */
    const phon_peq_band_t ultra = {1u, PHON_BIQUAD_PEAKING, 30000.0f, 1.0f, 6.0f};
    const phon_peq_band_t l63   = {1u, PHON_BIQUAD_PEAKING,  8000.0f, 3.0f, 5.0f};
    const phon_peq_band_t r63   = {1u, PHON_BIQUAD_PEAKING,  8000.0f, 3.0f, -5.0f};
    CHECK_TRUE(phon_peq_set_preamp(-3.0f, 1.5f) == 0, "set L/R preamp");
    CHECK_TRUE(phon_peq_set_band(PHON_PEQ_CH_BOTH,  5u,  &ultra) == 0, "set 30k band");
    CHECK_TRUE(phon_peq_set_band(PHON_PEQ_CH_LEFT,  63u, &l63)   == 0, "set L[63]");
    CHECK_TRUE(phon_peq_set_band(PHON_PEQ_CH_RIGHT, 63u, &r63)   == 0, "set R[63]");

    CHECK_TRUE(phon_peq_commit(96000u) == 0, "commit 96k");
    CHECK_NEAR(measure_streaming_gain_db(30000.0, 96000u, false), 3.0, 0.03, "30k +6dB - 3dB preamp @ 96k");

    CHECK_TRUE(phon_peq_commit(48000u) == 0, "commit 48k");
    float sos5[5];
    CHECK_TRUE(phon_peq_read_slot_sos(false, 5u, sos5) == 0, "read slot 5 @ 48k");
    CHECK_NEAR(sos5[0], 1.0f, 1.0e-7, "30k auto-bypassed to unity @ 48k");
    phon_peq_band_t rb;
    CHECK_TRUE(phon_peq_get_band(PHON_PEQ_CH_LEFT, 5u, &rb) == 0 && rb.enabled == 1u, "30k spec preserved");
    CHECK_NEAR(measure_streaming_gain_db(8000.0, 48000u, false),  2.0, 0.03, "Left band 63 (-3+5=+2 dB)");
    CHECK_NEAR(measure_streaming_gain_db(8000.0, 48000u, true),  -3.5, 0.03, "Right band 63 (+1.5-5=-3.5 dB)");

    CHECK_TRUE(phon_peq_commit(96000u) == 0, "re-commit 96k");
    CHECK_NEAR(measure_streaming_gain_db(30000.0, 96000u, false), 3.0, 0.03, "30k re-activated @ 96k");
}

static void test_factory_sections_share_hardware_budget(void)
{
    const phon_peq_band_t cut = {1u, PHON_BIQUAD_PEAKING, 1500.0f, 1.0f, -1.0f};
    const unsigned active_driver = (unsigned)phon_driver_curve_get_bands(NULL, PHON_DRIVER_COMP_BANDS);
    const unsigned user_count = PHON_PEQ_MAX_BANDS - active_driver;
    float packed[PHON_PEQ_MAX_BANDS][5];
    phon_peq_init();
    for (unsigned i = 0u; i < user_count; ++i) {
        CHECK_TRUE(phon_peq_set_band(PHON_PEQ_CH_LEFT, (uint8_t)i, &cut) == 0, "stage user filter");
    }
    CHECK_TRUE(phon_peq_commit(48000u) == 0, "factory and user sections fit 64-slot budget");
    const float (*driver)[5] = phon_peq_get_driver_slots();
    CHECK_TRUE(phon_peq_pack_slots(packed, driver, PHON_DRIVER_COMP_BANDS,
                                  phon_peq_get_slots_l(), PHON_PEQ_MAX_BANDS) == PHON_PEQ_MAX_BANDS,
               "hardware fills all 64 sections on left");
    if (active_driver > 0u) {
        const float global_lin = powf(10.0f, phon_driver_curve_global_gain_db() / 20.0f);
        CHECK_TRUE(memcmp(packed[0], driver[0], sizeof(packed[0])) == 0 &&
                   packed[0][0] > (0.95f * global_lin) && packed[0][0] < (1.02f * global_lin) &&
                   memcmp(packed[active_driver], phon_peq_get_slots_l()[0],
                          sizeof(packed[0])) == 0, "factory HPF (+makeup gain) precedes first user section");
    } else {
        CHECK_TRUE(memcmp(packed[0], phon_peq_get_slots_l()[0], sizeof(packed[0])) == 0,
                   "flat 0-band driver places first user section at slot 0");
    }
    CHECK_TRUE(phon_peq_pack_slots(NULL, driver, PHON_DRIVER_COMP_BANDS,
                                  phon_peq_get_slots_r(), PHON_PEQ_MAX_BANDS) == active_driver,
               "right channel has only factory sections");
    if (active_driver > 0u) {
        CHECK_TRUE(phon_peq_set_band(PHON_PEQ_CH_LEFT, (uint8_t)user_count, &cut) == 0, "stage overflow");
        CHECK_TRUE(phon_peq_commit(48000u) != 0 &&
                   phon_peq_get_slots_l()[user_count][0] == 1.0f,
                   "reject overflow before changing current SOS");
    }
    CHECK_TRUE(phon_peq_set_driver_comp_enabled(false) == 0, "disable factory");
    for (unsigned i = user_count; i < PHON_PEQ_MAX_BANDS; ++i) {
        CHECK_TRUE(phon_peq_set_band(PHON_PEQ_CH_LEFT, (uint8_t)i, &cut) == 0, "use released factory slot");
    }
    CHECK_TRUE(phon_peq_commit(48000u) == 0 &&
               phon_peq_pack_slots(NULL, driver, PHON_DRIVER_COMP_BANDS,
                                  phon_peq_get_slots_l(), PHON_PEQ_MAX_BANDS) == PHON_PEQ_MAX_BANDS,
               "all 64 sections available to user with factory off");
}

int main(void)
{
    test_sos_algebra_and_stability();
    test_all_eight_filter_types();
    test_nyquist_guard_and_64band_lr_and_xfade();
    test_factory_sections_share_hardware_budget();
    if (g_failures != 0) {
        fprintf(stderr, "[FAILED] test_biquad_and_peq: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("[PASS] test_biquad_and_peq\n");
    return 0;
}
