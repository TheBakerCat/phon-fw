/*
 * tests/unit/test_src_polyphase.c — R2b Polyphase SRC & drift_ppm Unit Tests
 */

#include "phon/dsp/src_polyphase.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static void measure_sine_snr(uint32_t in_rate, uint32_t out_rate, float tone_hz, float drift_ppm)
{
    phon_src_polyphase_t src;
    assert(phon_src_init(&src, in_rate, out_rate, 2u) == 0);
    phon_src_set_drift_ppm(&src, drift_ppm);

    const size_t n_in = (in_rate * 40u) / 1000u; /* 40 ms */
    const size_t max_out = ((out_rate * 45u) / 1000u) + 64u;
    float *in_buf  = (float *)calloc(n_in * 2u, sizeof(float));
    float *out_buf = (float *)calloc(max_out * 2u, sizeof(float));
    assert(in_buf != NULL && out_buf != NULL);

    for (size_t i = 0u; i < n_in; ++i) {
        const float t = (float)i / (float)in_rate;
        in_buf[(i * 2u)]      = 0.5f * sinf(2.0f * 3.14159265f * tone_hz * t);
        in_buf[(i * 2u) + 1u] = 0.5f * cosf(2.0f * 3.14159265f * tone_hz * t);
    }

    const int n_out = phon_src_process_f32(&src, in_buf, n_in, out_buf, max_out);
    assert(n_out > (int)(out_rate * 25u / 1000u));

    /* Compute least-squares sine+cosine amplitude fit in steady-state interior */
    const size_t skip = 64u;
    const size_t count = (size_t)n_out - (skip * 2u);
    assert(count > 200u);

    const double step_hz = tone_hz * (1.0 + ((double)drift_ppm * 1.0e-6)) / (double)out_rate;
    double s1 = 0.0, c1 = 0.0, ref_pow = 0.0;
    for (size_t i = 0u; i < count; ++i) {
        const double ph = 2.0 * 3.141592653589793 * step_hz * (double)(i + skip);
        const double x = out_buf[((i + skip) * 2u)];
        s1 += x * sin(ph);
        c1 += x * cos(ph);
        ref_pow += x * x;
    }
    const double a_sin = (2.0 / (double)count) * s1;
    const double a_cos = (2.0 / (double)count) * c1;
    double err_pow = 0.0;
    for (size_t i = 0u; i < count; ++i) {
        const double ph = 2.0 * 3.141592653589793 * step_hz * (double)(i + skip);
        const double fit = (a_sin * sin(ph)) + (a_cos * cos(ph));
        const double err = out_buf[((i + skip) * 2u)] - fit;
        err_pow += err * err;
    }
    const double snr_db = 10.0 * log10((ref_pow + 1.0e-15) / (err_pow + 1.0e-15));
    const double mag = hypot(a_sin, a_cos);
    printf("    %u -> %u Hz (drift=%.0f ppm): n_out=%d amp=%.4f SNR=%.1f dB\n",
           in_rate, out_rate, (double)drift_ppm, n_out, mag, snr_db);
    assert(mag > 0.44 && mag < 0.54);
    assert(snr_db > 48.0);

    free(in_buf);
    free(out_buf);
}

int main(void)
{
    printf("=== R2b Polyphase SRC Unit Tests ===\n");
    measure_sine_snr(44100u, 48000u, 1000.0f, 0.0f);
    measure_sine_snr(96000u, 48000u, 1000.0f, 0.0f);
    measure_sine_snr(16000u, 48000u, 1000.0f, 0.0f);
    measure_sine_snr(48000u, 48000u, 1000.0f, 250.0f);
    measure_sine_snr(48000u, 48000u, 1000.0f, -250.0f);

    /* Unity passthrough & Q23 check */
    phon_src_polyphase_t src;
    assert(phon_src_init(&src, 48000u, 48000u, 2u) == 0);
    float in_u[128], out_u[128];
    for (size_t i = 0u; i < 128u; ++i) { in_u[i] = (float)(i % 19u) * 0.02f; }
    assert(phon_src_process_f32(&src, in_u, 64u, out_u, 64u) == 64);
    for (size_t i = 0u; i < 128u; ++i) { assert(fabsf(in_u[i] - out_u[i]) < 1.0e-6f); }

    assert(phon_src_init(&src, 44100u, 48000u, 2u) == 0);
    int32_t q_in[256], q_out[320];
    for (size_t i = 0u; i < 256u; ++i) { q_in[i] = (int32_t)(0.25f * 8388608.0f * sinf(0.1f * (float)i)); }
    const int nq = phon_src_process_q23(&src, q_in, 128u, q_out, 160u);
    assert(nq > 100);
    for (int i = 0; i < nq * 2; ++i) { assert(q_out[i] >= -8388608 && q_out[i] <= 8388607); }

    /* Bounds & error rejection */
    assert(phon_src_init(&src, 1000u, 48000u, 2u) != 0);
    assert(phon_src_init(&src, 48000u, 48000u, 3u) != 0);
    assert(phon_src_process_f32(NULL, in_u, 64u, out_u, 64u) < 0);
    printf("  [PASS] All polyphase SRC tests passed\n");
    return 0;
}
