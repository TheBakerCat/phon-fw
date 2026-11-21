#include "s40/dsp/pcm.h"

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
    const int32_t a[] = {1000000, -1000000, S40_PCM_Q23_MAX, -S40_PCM_Q23_MAX};
    const int32_t b[] = {500000, 500000, S40_PCM_Q23_MAX, -S40_PCM_Q23_MAX};
    int32_t out[4];
    assert(s40_pcm_mix_q23(out, a, b, 2u, S40_PCM_GAIN_ONE, S40_PCM_GAIN_ONE / 2u,
                           S40_PCM_Q23_MAX) == 0);
    assert(out[0] == 1250000 && out[1] == -750000);
    assert(out[2] == S40_PCM_Q23_MAX && out[3] == -S40_PCM_Q23_MAX);
    memcpy(out, a, sizeof(out));
    assert(s40_pcm_mix_q23(out, out, NULL, 2u, S40_PCM_GAIN_ONE, 0u, 2000000) == 0);
    assert(out[0] == a[0] && out[1] == a[1] && out[2] == 2000000 && out[3] == -2000000);
    assert(s40_pcm_mix_q23(out, a, NULL, 2u, 0u, 1u, S40_PCM_Q23_MAX) != 0);
    assert(s40_pcm_mix_q23(out, a, b, 2u, S40_PCM_GAIN_MAX + 1u, 0u, S40_PCM_Q23_MAX) != 0);
    assert(s40_pcm_mix_q23(out, a, b, 2u, 0u, 0u, 0) != 0);
}

static void test_src(uint32_t in_rate, uint32_t out_rate)
{
    s40_pcm_src_t src;
    assert(s40_pcm_src_init(&src, in_rate, out_rate) == 0);
    size_t in_pos = 0u, out_pos = 0u;
    while (in_pos < INPUT_FRAMES) {
        const size_t chunk = INPUT_FRAMES - in_pos > 7u ? 7u : INPUT_FRAMES - in_pos;
        size_t consumed, produced;
        assert(s40_pcm_src_process(&src, &input[in_pos * 2u], chunk, &consumed,
                                   &output[out_pos * 2u], 37u, &produced) == 0);
        assert(consumed != 0u && consumed <= chunk);
        in_pos += consumed;
        out_pos += produced;
        assert(out_pos <= MAX_OUTPUT_FRAMES);
    }
    bool done = false;
    while (!done) {
        size_t produced;
        assert(s40_pcm_src_finish(&src, &output[out_pos * 2u], 37u, &produced, &done) == 0);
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
    s40_pcm_src_t src;
    const int32_t samples[] = {100, -100, 200, -200};
    int32_t result[48];
    size_t consumed, produced;
    bool done;
    assert(s40_pcm_src_init(&src, 8000u, 192000u) == 0);
    assert(s40_pcm_src_process(&src, samples, 2u, &consumed, result, 1u, &produced) == 0);
    assert(consumed == 1u && produced == 0u);
    assert(s40_pcm_src_process(&src, &samples[2], 1u, &consumed, result, 24u, &produced) == 0);
    assert(consumed == 1u && produced == 24u);
    assert(s40_pcm_src_finish(&src, result, 3u, &produced, &done) == 0);
    assert(produced == 3u && !done);
    assert(s40_pcm_src_process(&src, NULL, 0u, &consumed, NULL, 0u, &produced) != 0);
    assert(s40_pcm_src_finish(&src, result, 24u, &produced, &done) == 0);
    assert(produced == 21u && done);
    assert(s40_pcm_src_finish(&src, NULL, 0u, &produced, &done) == 0);
    assert(produced == 0u && done);
    assert(s40_pcm_src_init(&src, 48000u, 48000u) == 0);
    assert(s40_pcm_src_finish(&src, NULL, 0u, &produced, &done) == 0);
    assert(produced == 0u && done);
}

#define DECIMATE_TEST_FRAMES 9600u
static int32_t decimate_input[DECIMATE_TEST_FRAMES * 2u];
static int32_t decimate_whole[(DECIMATE_TEST_FRAMES / 2u + 40u) * 2u];
static int32_t decimate_chunked[(DECIMATE_TEST_FRAMES / 2u + 40u) * 2u];

static size_t decimate_in_blocks(size_t input_frames, size_t chunk, size_t capacity, int32_t *out)
{
    s40_pcm_decimate_2_t src;
    assert(s40_pcm_decimate_2_init(&src) == 0);
    size_t in_pos = 0u;
    size_t out_pos = 0u;
    while (in_pos < input_frames) {
        const size_t n = input_frames - in_pos < chunk ? input_frames - in_pos : chunk;
        size_t consumed = 0u, produced = 0u;
        assert(s40_pcm_decimate_2_process(&src, &decimate_input[in_pos * 2u], n, &consumed,
                                           &out[out_pos * 2u], capacity, &produced) == 0);
        assert(consumed > 0u && consumed <= n && produced <= capacity);
        in_pos += consumed;
        out_pos += produced;
    }
    bool done = false;
    while (!done) {
        size_t produced = 0u;
        assert(s40_pcm_decimate_2_finish(&src, &out[out_pos * 2u], capacity, &produced, &done) == 0);
        assert(produced <= capacity);
        out_pos += produced;
    }
    assert(out_pos == (input_frames + 1u) / 2u + 39u);
    size_t consumed = 0u, produced = 0u;
    assert(s40_pcm_decimate_2_process(&src, NULL, 0u, &consumed, NULL, 0u, &produced) != 0);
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
    s40_pcm_decimate_2_t src;
    assert(s40_pcm_decimate_2_init(&src) == 0);
    size_t consumed, produced;
    bool done;
    assert(s40_pcm_decimate_2_process(&src, decimate_input, 2u, &consumed, NULL, 0u, &produced) == 0);
    assert(consumed == 0u && produced == 0u);
    assert(s40_pcm_decimate_2_process(&src, decimate_input, 1u, &consumed,
                                       decimate_whole, 1u, &produced) == 0);
    assert(consumed == 1u && produced == 1u);
    assert(s40_pcm_decimate_2_process(&src, &decimate_input[2], 1u, &consumed, NULL, 0u, &produced) == 0);
    assert(consumed == 1u && produced == 0u);
    assert(s40_pcm_decimate_2_finish(&src, NULL, 0u, &produced, &done) == 0);
    assert(produced == 0u && !done);
    assert(s40_pcm_decimate_2_finish(&src, decimate_whole, 40u, &produced, &done) == 0);
    assert(produced == 39u && done);
    assert(s40_pcm_decimate_2_finish(&src, NULL, 0u, &produced, &done) == 0);
    assert(produced == 0u && done);
    assert(s40_pcm_decimate_2_init(&src) == 0);
    assert(s40_pcm_decimate_2_finish(&src, NULL, 0u, &produced, &done) == 0 && done && produced == 0u);
}

static void test_decimate_2_impulse(void)
{
    memset(decimate_input, 0, 2u * sizeof(decimate_input[0]));
    decimate_input[0] = 4194304;
    assert(decimate_in_blocks(1u, 1u, 1u, decimate_chunked) == 40u);
    for (size_t i = 0u; i < 40u; ++i) {
        assert(decimate_chunked[i * 2u] == decimate_chunked[(39u - i) * 2u]);
        assert(decimate_chunked[i * 2u + 1u] == 0);
    }
    memset(decimate_input, 0, 4u * sizeof(decimate_input[0]));
    decimate_input[3] = 4194304;
    assert(decimate_in_blocks(2u, 1u, 1u, decimate_chunked) == 40u);
    for (size_t i = 0u; i < 40u; ++i) {
        assert(decimate_chunked[i * 2u] == 0);
        assert(decimate_chunked[i * 2u + 1u] == (i == 20u ? 2097153 : 0));
    }
}

static void test_decimate_2_full_scale(void)
{
    for (size_t i = 0u; i < 512u; ++i) {
        decimate_input[i * 2u] = S40_PCM_Q23_MAX;
        decimate_input[i * 2u + 1u] = -S40_PCM_Q23_MAX - 1;
    }
    (void)decimate_in_blocks(512u, 23u, 8u, decimate_chunked);
    for (size_t i = 60u; i < 256u; ++i) {
        assert(decimate_chunked[i * 2u] == S40_PCM_Q23_MAX);
        assert(decimate_chunked[i * 2u + 1u] == -S40_PCM_Q23_MAX - 1);
    }
    for (size_t i = 0u; i < 295u * 2u; ++i) {
        assert(decimate_chunked[i] >= -S40_PCM_Q23_MAX - 1 &&
               decimate_chunked[i] <= S40_PCM_Q23_MAX);
    }
}

static double decimate_tone_rms(double hz)
{
    const double pi = 3.14159265358979323846;
    const double amplitude = 2000000.0;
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
    const double reference = 2000000.0 / sqrt(2.0);
    const double rms_1khz = decimate_tone_rms(1000.0);
    const double rms_20khz = decimate_tone_rms(20000.0);
    const double rms_28khz = decimate_tone_rms(28000.0);
    const double rms_30khz = decimate_tone_rms(30000.0);
    assert(fabs(rms_1khz / reference - 1.0) < 0.002);
    assert(fabs(rms_20khz / reference - 1.0) < 0.002);
    assert(rms_28khz / reference < 0.00032);
    assert(rms_30khz / reference < 0.00032);
}

int main(void)
{
    test_mix();
    test_src_backpressure();
    test_decimate_2_boundaries();
    test_decimate_2_impulse();
    test_decimate_2_full_scale();
    test_decimate_2_response();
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
    s40_pcm_src_t invalid;
    assert(s40_pcm_src_init(&invalid, 0u, 48000u) != 0);
    puts("PCM mix and streaming SRC: OK");
    return 0;
}
