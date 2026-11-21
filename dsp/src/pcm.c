#include "s40/dsp/pcm.h"

#include <stdint.h>
#include <string.h>

int s40_pcm_mix_q23(int32_t *out, const int32_t *a, const int32_t *b,
                    size_t frames, uint32_t gain_a, uint32_t gain_b, int32_t ceiling)
{
    if ((frames != 0u && (out == NULL || a == NULL || (b == NULL && gain_b != 0u))) ||
        frames > SIZE_MAX / 2u || gain_a > S40_PCM_GAIN_MAX || gain_b > S40_PCM_GAIN_MAX ||
        ceiling <= 0 || ceiling > S40_PCM_Q23_MAX) { return -1; }
    for (size_t i = 0u; i < frames * 2u; ++i) {
        int64_t mixed = (int64_t)a[i] * gain_a;
        if (b != NULL) { mixed += (int64_t)b[i] * gain_b; }
        mixed /= S40_PCM_GAIN_ONE;
        if (mixed > ceiling) { mixed = ceiling; }
        if (mixed < -ceiling) { mixed = -ceiling; }
        out[i] = (int32_t)mixed;
    }
    return 0;
}

int s40_pcm_src_init(s40_pcm_src_t *src, uint32_t input_rate, uint32_t output_rate)
{
    if (src == NULL || input_rate < 8000u || input_rate > 192000u ||
        output_rate < 8000u || output_rate > 192000u) { return -1; }
    memset(src, 0, sizeof(*src));
    src->input_rate = input_rate;
    src->output_rate = output_rate;
    return 0;
}

int s40_pcm_src_process(s40_pcm_src_t *src, const int32_t *input, size_t input_frames,
                        size_t *consumed, int32_t *output, size_t output_capacity,
                        size_t *produced)
{
    if (src == NULL || consumed == NULL || produced == NULL || src->input_rate == 0u ||
        src->output_rate == 0u || src->finishing || input_frames > SIZE_MAX / 2u ||
        output_capacity > SIZE_MAX / 2u || (input_frames != 0u && input == NULL) ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *consumed = 0u;
    *produced = 0u;
    if (!src->have_previous && input_frames != 0u) {
        src->previous[0] = input[0];
        src->previous[1] = input[1];
        src->have_previous = true;
        *consumed = 1u;
    }
    while (*consumed < input_frames) {
        const uint32_t need = src->phase < src->output_rate
            ? (src->output_rate - src->phase + src->input_rate - 1u) / src->input_rate : 0u;
        if (need > output_capacity - *produced) { break; }
        const int32_t *next = &input[*consumed * 2u];
        while (src->phase < src->output_rate) {
            for (size_t ch = 0u; ch < 2u; ++ch) {
                const int64_t delta = (int64_t)next[ch] - src->previous[ch];
                output[*produced * 2u + ch] = (int32_t)((int64_t)src->previous[ch] +
                    delta * src->phase / src->output_rate);
            }
            ++*produced;
            src->phase += src->input_rate;
        }
        src->phase -= src->output_rate;
        src->previous[0] = next[0];
        src->previous[1] = next[1];
        ++*consumed;
    }
    return 0;
}

int s40_pcm_src_finish(s40_pcm_src_t *src, int32_t *output, size_t output_capacity,
                       size_t *produced, bool *done)
{
    if (src == NULL || produced == NULL || done == NULL || src->input_rate == 0u ||
        src->output_rate == 0u || output_capacity > SIZE_MAX / 2u ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *produced = 0u;
    src->finishing = true;
    while (src->have_previous && !src->finished && src->phase < src->output_rate &&
           *produced < output_capacity) {
        output[*produced * 2u] = src->previous[0];
        output[*produced * 2u + 1u] = src->previous[1];
        ++*produced;
        src->phase += src->input_rate;
    }
    if (!src->have_previous || src->phase >= src->output_rate) { src->finished = true; }
    *done = src->finished;
    return 0;
}

/* Blackman-windowed half-band sinc, Fc=24 kHz at 96 kHz. Symmetric Q30
 * coefficients sum exactly to one. Zero taps and symmetric pairs are omitted. */
static const int32_t k_decimate_2_pairs[19] = {
    21780, -94598, 235283, -468970, 829902, -1362058, 2119847, -3169307,
    4590570, -6482942, 8975103, -12245427, 16563316, -22378088,
    30528728, -42815143, 63941235, -111228332, 340874492,
};
#define S40_DECIMATE_2_CENTER 536871042
#define S40_DECIMATE_2_SCALE (INT64_C(1) << 30)

int s40_pcm_decimate_2_init(s40_pcm_decimate_2_t *src)
{
    if (src == NULL) { return -1; }
    memset(src, 0, sizeof(*src));
    return 0;
}

static int32_t decimate_2_round(int64_t value)
{
    value += value >= 0 ? S40_DECIMATE_2_SCALE / 2 : -S40_DECIMATE_2_SCALE / 2;
    value /= S40_DECIMATE_2_SCALE;
    if (value > S40_PCM_Q23_MAX) { return S40_PCM_Q23_MAX; }
    if (value < -S40_PCM_Q23_MAX - 1) { return -S40_PCM_Q23_MAX - 1; }
    return (int32_t)value;
}

static void decimate_2_push(s40_pcm_decimate_2_t *src, int32_t left, int32_t right,
                            int32_t *output)
{
    const unsigned newest = src->position;
    src->history[newest][0] = left;
    src->history[newest][1] = right;
    if (src->phase == 0u) {
        const unsigned center = (newest + S40_PCM_DECIMATE_2_TAPS -
                                 S40_PCM_DECIMATE_2_DELAY_INPUT_FRAMES) %
                                S40_PCM_DECIMATE_2_TAPS;
        int64_t sum[2] = {
            (int64_t)src->history[center][0] * S40_DECIMATE_2_CENTER,
            (int64_t)src->history[center][1] * S40_DECIMATE_2_CENTER,
        };
        for (unsigned i = 0u; i < 19u; ++i) {
            const unsigned offset = 2u + i * 2u;
            const unsigned near = (newest + S40_PCM_DECIMATE_2_TAPS - offset) %
                                  S40_PCM_DECIMATE_2_TAPS;
            const unsigned far = (newest + 1u + offset) % S40_PCM_DECIMATE_2_TAPS;
            for (unsigned ch = 0u; ch < 2u; ++ch) {
                const int64_t pair = (int64_t)src->history[near][ch] + src->history[far][ch];
                sum[ch] += pair * k_decimate_2_pairs[i];
            }
        }
        output[0] = decimate_2_round(sum[0]);
        output[1] = decimate_2_round(sum[1]);
    }
    src->position = (uint8_t)((newest + 1u) % S40_PCM_DECIMATE_2_TAPS);
    src->phase ^= 1u;
}

int s40_pcm_decimate_2_process(s40_pcm_decimate_2_t *src,
                               const int32_t *input, size_t input_frames, size_t *consumed,
                               int32_t *output, size_t output_capacity, size_t *produced)
{
    if (src == NULL || consumed == NULL || produced == NULL || src->finishing ||
        input_frames > SIZE_MAX / 2u || output_capacity > SIZE_MAX / 2u ||
        (input_frames != 0u && input == NULL) ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *consumed = 0u;
    *produced = 0u;
    while (*consumed < input_frames) {
        if (src->phase == 0u && *produced == output_capacity) { break; }
        int32_t *out = output != NULL ? &output[*produced * 2u] : NULL;
        const bool emit = src->phase == 0u;
        decimate_2_push(src, input[*consumed * 2u], input[*consumed * 2u + 1u], out);
        src->have_input = true;
        ++*consumed;
        if (emit) { ++*produced; }
    }
    return 0;
}

int s40_pcm_decimate_2_finish(s40_pcm_decimate_2_t *src, int32_t *output,
                              size_t output_capacity, size_t *produced, bool *done)
{
    if (src == NULL || produced == NULL || done == NULL || output_capacity > SIZE_MAX / 2u ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *produced = 0u;
    if (!src->finishing) {
        src->finishing = true;
        src->tail_remaining = src->have_input ? S40_PCM_DECIMATE_2_TAPS - 1u : 0u;
    }
    while (src->tail_remaining != 0u) {
        if (src->phase == 0u && *produced == output_capacity) { break; }
        int32_t *out = output != NULL ? &output[*produced * 2u] : NULL;
        const bool emit = src->phase == 0u;
        decimate_2_push(src, 0, 0, out);
        --src->tail_remaining;
        if (emit) { ++*produced; }
    }
    src->finished = src->tail_remaining == 0u;
    *done = src->finished;
    return 0;
}
