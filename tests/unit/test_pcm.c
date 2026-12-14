#include "phon/dsp/pcm.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define INPUT_FRAMES 257u
#define MAX_OUTPUT_FRAMES (INPUT_FRAMES * 24u)

static int32_t input[INPUT_FRAMES * 2u];
static int32_t output[MAX_OUTPUT_FRAMES * 2u];

static void test_mix(void)
{
    const int32_t a[] = {1000000, -1000000, PHON_PCM_Q23_MAX, -PHON_PCM_Q23_MAX};
    const int32_t b[] = {500000, 500000, PHON_PCM_Q23_MAX, -PHON_PCM_Q23_MAX};
    int32_t out[4];
    assert(phon_pcm_mix_q23(out, a, b, 2u, PHON_PCM_GAIN_ONE, PHON_PCM_GAIN_ONE / 2u,
                           PHON_PCM_Q23_MAX) == 0);
    assert(out[0] == 1250000 && out[1] == -750000);
    assert(out[2] == PHON_PCM_Q23_MAX && out[3] == -PHON_PCM_Q23_MAX);
    memcpy(out, a, sizeof(out));
    assert(phon_pcm_mix_q23(out, out, NULL, 2u, PHON_PCM_GAIN_ONE, 0u, 2000000) == 0);
    assert(out[0] == a[0] && out[1] == a[1] && out[2] == 2000000 && out[3] == -2000000);
    assert(phon_pcm_mix_q23(out, a, NULL, 2u, 0u, 1u, PHON_PCM_Q23_MAX) != 0);
    assert(phon_pcm_mix_q23(out, a, b, 2u, PHON_PCM_GAIN_MAX + 1u, 0u, PHON_PCM_Q23_MAX) != 0);
    assert(phon_pcm_mix_q23(out, a, b, 2u, 0u, 0u, 0) != 0);
}

static void test_src(uint32_t in_rate, uint32_t out_rate)
{
    phon_pcm_src_t src;
    assert(phon_pcm_src_init(&src, in_rate, out_rate) == 0);
    size_t in_pos = 0u, out_pos = 0u;
    while (in_pos < INPUT_FRAMES) {
        const size_t chunk = INPUT_FRAMES - in_pos > 7u ? 7u : INPUT_FRAMES - in_pos;
        size_t consumed, produced;
        assert(phon_pcm_src_process(&src, &input[in_pos * 2u], chunk, &consumed,
                                   &output[out_pos * 2u], 37u, &produced) == 0);
        assert(consumed != 0u && consumed <= chunk);
        in_pos += consumed;
        out_pos += produced;
        assert(out_pos <= MAX_OUTPUT_FRAMES);
    }
    bool done = false;
    while (!done) {
        size_t produced;
        assert(phon_pcm_src_finish(&src, &output[out_pos * 2u], 37u, &produced, &done) == 0);
        out_pos += produced;
        assert(out_pos <= MAX_OUTPUT_FRAMES);
    }
    const size_t expected = ((size_t)INPUT_FRAMES * out_rate + in_rate - 1u) / in_rate;
    assert(out_pos == expected);
    for (size_t i = 0u; i < out_pos; ++i) {
        const uint64_t position = (uint64_t)i * in_rate;
        size_t index = (size_t)(position / out_rate);
        const uint32_t fraction = (uint32_t)(position % out_rate);
        const size_t next = index + 1u < INPUT_FRAMES ? index + 1u : index;
        for (size_t ch = 0u; ch < 2u; ++ch) {
            const int64_t a = input[index * 2u + ch];
            const int64_t b = input[next * 2u + ch];
            assert(output[i * 2u + ch] == a + (b - a) * fraction / out_rate);
        }
    }
}

static void test_src_backpressure(void)
{
    phon_pcm_src_t src;
    const int32_t samples[] = {100, -100, 200, -200};
    int32_t result[48];
    size_t consumed, produced;
    bool done;
    assert(phon_pcm_src_init(&src, 8000u, 192000u) == 0);
    assert(phon_pcm_src_process(&src, samples, 2u, &consumed, result, 1u, &produced) == 0 && consumed == 1u && produced == 0u);
    assert(phon_pcm_src_process(&src, &samples[2], 1u, &consumed, result, 24u, &produced) == 0 && consumed == 1u && produced == 24u);
    assert(phon_pcm_src_finish(&src, result, 3u, &produced, &done) == 0 && produced == 3u && !done);
    assert(phon_pcm_src_process(&src, NULL, 0u, &consumed, NULL, 0u, &produced) != 0);
    assert(phon_pcm_src_finish(&src, result, 24u, &produced, &done) == 0 && produced == 21u && done);
    assert(phon_pcm_src_finish(&src, NULL, 0u, &produced, &done) == 0 && produced == 0u && done);
    assert(phon_pcm_src_init(&src, 48000u, 48000u) == 0);
    assert(phon_pcm_src_finish(&src, NULL, 0u, &produced, &done) == 0 && produced == 0u && done);
}

#define DECIMATE_TEST_FRAMES 9600u
static int32_t decimate_input[DECIMATE_TEST_FRAMES * 2u];
static int32_t decimate_whole[(DECIMATE_TEST_FRAMES / 2u + 40u) * 2u];
static int32_t decimate_chunked[(DECIMATE_TEST_FRAMES / 2u + 40u) * 2u];

static size_t decimate_in_blocks(size_t input_frames, size_t chunk, size_t capacity, int32_t *out)
{
    phon_pcm_decimate_2_t src;
    assert(phon_pcm_decimate_2_init(&src) == 0);
    size_t in_pos = 0u, out_pos = 0u;
    while (in_pos < input_frames) {
        const size_t n = input_frames - in_pos < chunk ? input_frames - in_pos : chunk;
        size_t consumed = 0u, produced = 0u;
        assert(phon_pcm_decimate_2_process(&src, &decimate_input[in_pos * 2u], n, &consumed,
                                           &out[out_pos * 2u], capacity, &produced) == 0);
        assert(consumed > 0u && consumed <= n && produced <= capacity);
        in_pos += consumed; out_pos += produced;
    }
    bool done = false;
    while (!done) {
        size_t produced = 0u;
        assert(phon_pcm_decimate_2_finish(&src, &out[out_pos * 2u], capacity, &produced, &done) == 0);
        assert(produced <= capacity);
        out_pos += produced;
    }
    assert(out_pos == (input_frames + 1u) / 2u + 39u);
    size_t consumed = 0u, produced = 0u;
    assert(phon_pcm_decimate_2_process(&src, NULL, 0u, &consumed, NULL, 0u, &produced) != 0);
    return out_pos;
}

static void test_decimate_2_boundaries(void)
{
    for (size_t i = 0u; i < DECIMATE_TEST_FRAMES; ++i) {
        decimate_input[i * 2u] = (int32_t)((i * 7949u) % 600000u) - 300000;
        decimate_input[i * 2u + 1u] = 200000 - (int32_t)((i * 3571u) % 400000u);
    }
    for (size_t frames = 1u; frames <= 257u; ++frames) {
        const size_t total = decimate_in_blocks(frames, frames, 512u, decimate_whole);
        assert(decimate_in_blocks(frames, 7u, 1u, decimate_chunked) == total);
        assert(memcmp(decimate_whole, decimate_chunked, total * 2u * sizeof(int32_t)) == 0);
    }
    phon_pcm_decimate_2_t src;
    assert(phon_pcm_decimate_2_init(&src) == 0);
    size_t consumed, produced; bool done;
    assert(phon_pcm_decimate_2_process(&src, decimate_input, 2u, &consumed, NULL, 0u, &produced) == 0 && consumed == 0u && produced == 0u);
    assert(phon_pcm_decimate_2_process(&src, decimate_input, 1u, &consumed, decimate_whole, 1u, &produced) == 0 && consumed == 1u && produced == 1u);
    assert(phon_pcm_decimate_2_process(&src, &decimate_input[2], 1u, &consumed, NULL, 0u, &produced) == 0 && consumed == 1u && produced == 0u);
    assert(phon_pcm_decimate_2_finish(&src, NULL, 0u, &produced, &done) == 0 && produced == 0u && !done);
    assert(phon_pcm_decimate_2_finish(&src, decimate_whole, 40u, &produced, &done) == 0 && produced == 39u && done);
    assert(phon_pcm_decimate_2_finish(&src, NULL, 0u, &produced, &done) == 0 && produced == 0u && done);
    assert(phon_pcm_decimate_2_init(&src) == 0);
    assert(phon_pcm_decimate_2_finish(&src, NULL, 0u, &produced, &done) == 0 && done && produced == 0u);
}

static void test_decimate_2_impulse(void)
{
    memset(decimate_input, 0, 2u * sizeof(decimate_input[0])); decimate_input[0] = 4194304;
    assert(decimate_in_blocks(1u, 1u, 1u, decimate_chunked) == 40u);
    for (size_t i = 0u; i < 40u; ++i) {
        assert(decimate_chunked[i * 2u] == decimate_chunked[(39u - i) * 2u] && decimate_chunked[i * 2u + 1u] == 0);
    }
    memset(decimate_input, 0, 4u * sizeof(decimate_input[0])); decimate_input[3] = 4194304;
    assert(decimate_in_blocks(2u, 1u, 1u, decimate_chunked) == 40u);
    for (size_t i = 0u; i < 40u; ++i) {
        assert(decimate_chunked[i * 2u] == 0 && decimate_chunked[i * 2u + 1u] == (i == 20u ? 2097153 : 0));
    }
}

static void test_decimate_2_full_scale(void)
{
    for (size_t i = 0u; i < 512u; ++i) {
        decimate_input[i * 2u] = PHON_PCM_Q23_MAX; decimate_input[i * 2u + 1u] = -PHON_PCM_Q23_MAX - 1;
    }
    (void)decimate_in_blocks(512u, 23u, 8u, decimate_chunked);
    for (size_t i = 60u; i < 256u; ++i) {
        assert(decimate_chunked[i * 2u] == PHON_PCM_Q23_MAX && decimate_chunked[i * 2u + 1u] == -PHON_PCM_Q23_MAX - 1);
    }
    for (size_t i = 0u; i < 295u * 2u; ++i) {
        assert(decimate_chunked[i] >= -PHON_PCM_Q23_MAX - 1 && decimate_chunked[i] <= PHON_PCM_Q23_MAX);
    }
}

static double decimate_tone_rms(double hz)
{
    const double pi = 3.14159265358979323846, amplitude = 2000000.0;
    for (size_t i = 0u; i < DECIMATE_TEST_FRAMES; ++i) {
        decimate_input[i * 2u] = (int32_t)(amplitude * sin(2.0 * pi * hz * (double)i / 96000.0));
        decimate_input[i * 2u + 1u] = 0;
    }
    (void)decimate_in_blocks(DECIMATE_TEST_FRAMES, 73u, 31u, decimate_chunked);
    double sum = 0.0;
    for (size_t i = 100u; i < DECIMATE_TEST_FRAMES / 2u; ++i) {
        const double v = decimate_chunked[i * 2u];
        assert(decimate_chunked[i * 2u + 1u] == 0);
        sum += v * v;
    }
    return sqrt(sum / (DECIMATE_TEST_FRAMES / 2u - 100u));
}

static void test_decimate_2_response(void)
{
    const double ref = 2000000.0 / sqrt(2.0);
    assert(fabs(decimate_tone_rms(1000.0) / ref - 1.0) < 0.002);
    assert(fabs(decimate_tone_rms(20000.0) / ref - 1.0) < 0.002);
    assert(decimate_tone_rms(28000.0) / ref < 0.00032);
    assert(decimate_tone_rms(30000.0) / ref < 0.00032);
}

static void test_soft_clip_and_boundary(void)
{
    const int32_t knee = 6000000, ceil = 8000000;
    const int32_t x[] = { 1000000, -5999999, 6000000, -6000000, 8000000, -8000000, 12000000, -12000000 };
    int32_t y[8];
    size_t clipped = 0u;
    assert(phon_pcm_soft_clip_q23(y, x, 4u, knee, ceil, &clipped) == 0 && clipped == 4u);
    assert(y[0] == x[0] && y[1] == x[1] && y[2] == x[2] && y[3] == x[3]);
    assert(y[4] == -y[5] && y[4] > knee && y[4] < ceil);
    assert(y[6] == -y[7] && y[6] > y[4] && y[6] <= ceil);
    assert(phon_pcm_soft_clip_q23(y, x, 1u, 0, ceil, NULL) != 0);

    phon_pcm_drift_t d;
    int32_t ppm = 0;
    assert(phon_pcm_drift_init(&d, 48000u, 1024u, 4096u) == 0);
    assert(phon_pcm_drift_account(&d, 1024u, 0u, &ppm) == 0 && ppm == 0 && d.queued_frames == 1024u);
    assert(phon_pcm_drift_account(&d, 512u, 256u, &ppm) == 0 && ppm > 0 && d.queued_frames == 1280u);
    assert(phon_pcm_drift_account(&d, 0u, 2000u, &ppm) == 0 && d.underruns == 1u && d.queued_frames == 0u && ppm == -2000);
    assert(phon_pcm_drift_account(&d, 5000u, 0u, &ppm) == 0 && d.overruns == 1u && d.queued_frames == 4096u && ppm == 2000);

    phon_pcm_boundary_t b;
    assert(phon_pcm_boundary_init(&b, true, 48000u, 256u, 1024u, knee, ceil) == 0);
    for (size_t i = 0u; i < 512u; ++i) {
        decimate_input[i * 2u] = 5000000;
        decimate_input[i * 2u + 1u] = -5000000;
    }
    int32_t aux[512];
    for (size_t i = 0u; i < 256u; ++i) { aux[i * 2u] = 5000000; aux[i * 2u + 1u] = -5000000; }
    size_t cons = 0u, prod = 0u;
    assert(phon_pcm_boundary_process(&b, decimate_input, 512u, PHON_PCM_GAIN_ONE, aux, PHON_PCM_GAIN_ONE,
                                    &cons, decimate_whole, 256u, &prod, 256u) == 0);
    assert(cons == 512u && prod == 256u && b.clipped_samples > 0u);
    for (size_t i = 0u; i < prod * 2u; ++i) {
        assert(decimate_whole[i] >= -ceil && decimate_whole[i] <= ceil);
    }
}

int main(void)
{
    test_mix();
    test_src_backpressure();
    test_decimate_2_boundaries();
    test_decimate_2_impulse();
    test_decimate_2_full_scale();
    test_decimate_2_response();
    test_soft_clip_and_boundary();
    for (size_t i = 0u; i < INPUT_FRAMES; ++i) {
        input[i * 2u] = (int32_t)((i * 7949u) % 600000u) - 300000;
        input[i * 2u + 1u] = 200000 - (int32_t)((i * 3571u) % 400000u);
    }
    const uint32_t rates[] = {8000u, 44100u, 48000u, 88200u, 96000u, 192000u};
    for (size_t i = 0u; i < sizeof(rates) / sizeof(rates[0]); ++i) {
        for (size_t j = 0u; j < sizeof(rates) / sizeof(rates[0]); ++j) {
            test_src(rates[i], rates[j]);
        }
    }
    phon_pcm_src_t invalid;
    assert(phon_pcm_src_init(&invalid, 0u, 48000u) != 0);
    puts("PCM mix and streaming SRC: OK");
    return 0;
}
