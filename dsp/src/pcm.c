#include "phon/dsp/pcm.h"

#include <stdint.h>
#include <string.h>

static int32_t soft_clip_sample(int64_t x, int32_t knee, int32_t ceiling, size_t *clipped)
{
    const int64_t ax = x < 0 ? -x : x;
    if (ax <= knee) { return (int32_t)x; }
    if (clipped != NULL) { ++*clipped; }
    const int64_t headroom = (int64_t)ceiling - (int64_t)knee;
    int64_t y_abs = ceiling;
    if (headroom > 0) {
        y_abs = knee + (headroom * (ax - knee)) / (headroom + (ax - knee));
        if (y_abs > ceiling) { y_abs = ceiling; }
    }
    return (int32_t)(x < 0 ? -y_abs : y_abs);
}

int phon_pcm_mix_q23(int32_t *out, const int32_t *a, const int32_t *b,
                    size_t frames, uint32_t gain_a, uint32_t gain_b, int32_t ceiling)
{
    if ((frames != 0u && (out == NULL || a == NULL || (b == NULL && gain_b != 0u))) ||
        frames > SIZE_MAX / 2u || gain_a > PHON_PCM_GAIN_MAX || gain_b > PHON_PCM_GAIN_MAX ||
        ceiling <= 0 || ceiling > PHON_PCM_Q23_MAX) { return -1; }
    for (size_t i = 0u; i < frames * 2u; ++i) {
        int64_t m = ((int64_t)a[i] * gain_a + (b != NULL ? (int64_t)b[i] * gain_b : 0)) / PHON_PCM_GAIN_ONE;
        out[i] = (int32_t)(m > ceiling ? ceiling : (m < -ceiling ? -ceiling : m));
    }
    return 0;
}

int phon_pcm_src_init(phon_pcm_src_t *src, uint32_t input_rate, uint32_t output_rate)
{
    if (src == NULL || input_rate < 8000u || input_rate > 192000u ||
        output_rate < 8000u || output_rate > 192000u) { return -1; }
    memset(src, 0, sizeof(*src));
    src->input_rate = input_rate; src->output_rate = output_rate;
    return 0;
}

int phon_pcm_src_process(phon_pcm_src_t *src, const int32_t *input, size_t input_frames,
                        size_t *consumed, int32_t *output, size_t output_capacity, size_t *produced)
{
    if (src == NULL || consumed == NULL || produced == NULL || src->input_rate == 0u ||
        src->output_rate == 0u || src->finishing || input_frames > SIZE_MAX / 2u ||
        output_capacity > SIZE_MAX / 2u || (input_frames != 0u && input == NULL) ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *consumed = 0u; *produced = 0u;
    if (!src->have_previous && input_frames != 0u) {
        src->previous[0] = input[0]; src->previous[1] = input[1];
        src->have_previous = true; *consumed = 1u;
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
            ++*produced; src->phase += src->input_rate;
        }
        src->phase -= src->output_rate;
        src->previous[0] = next[0]; src->previous[1] = next[1]; ++*consumed;
    }
    return 0;
}

int phon_pcm_src_finish(phon_pcm_src_t *src, int32_t *output, size_t output_capacity,
                       size_t *produced, bool *done)
{
    if (src == NULL || produced == NULL || done == NULL || src->input_rate == 0u ||
        src->output_rate == 0u || output_capacity > SIZE_MAX / 2u ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *produced = 0u; src->finishing = true;
    while (src->have_previous && !src->finished && src->phase < src->output_rate &&
           *produced < output_capacity) {
        output[*produced * 2u] = src->previous[0]; output[*produced * 2u + 1u] = src->previous[1];
        ++*produced; src->phase += src->input_rate;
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
#define PHON_DECIMATE_2_CENTER 536871042
#define PHON_DECIMATE_2_SCALE (INT64_C(1) << 30)

int phon_pcm_decimate_2_init(phon_pcm_decimate_2_t *src)
{
    if (src == NULL) { return -1; }
    memset(src, 0, sizeof(*src));
    return 0;
}

static int32_t decimate_2_round(int64_t value)
{
    value += value >= 0 ? PHON_DECIMATE_2_SCALE / 2 : -PHON_DECIMATE_2_SCALE / 2;
    value /= PHON_DECIMATE_2_SCALE;
    if (value > PHON_PCM_Q23_MAX) { return PHON_PCM_Q23_MAX; }
    return value < -PHON_PCM_Q23_MAX - 1 ? -PHON_PCM_Q23_MAX - 1 : (int32_t)value;
}

static void decimate_2_push(phon_pcm_decimate_2_t *src, int32_t left, int32_t right, int32_t *output)
{
    const unsigned newest = src->position;
    src->history[newest][0] = left; src->history[newest][1] = right;
    if (src->phase == 0u) {
        const unsigned center = (newest + PHON_PCM_DECIMATE_2_TAPS -
                                 PHON_PCM_DECIMATE_2_DELAY_INPUT_FRAMES) % PHON_PCM_DECIMATE_2_TAPS;
        int64_t sum[2] = { (int64_t)src->history[center][0] * PHON_DECIMATE_2_CENTER,
                           (int64_t)src->history[center][1] * PHON_DECIMATE_2_CENTER };
        for (unsigned i = 0u; i < 19u; ++i) {
            const unsigned off = 2u + i * 2u;
            const unsigned near = (newest + PHON_PCM_DECIMATE_2_TAPS - off) % PHON_PCM_DECIMATE_2_TAPS;
            const unsigned far = (newest + 1u + off) % PHON_PCM_DECIMATE_2_TAPS;
            sum[0] += ((int64_t)src->history[near][0] + src->history[far][0]) * k_decimate_2_pairs[i];
            sum[1] += ((int64_t)src->history[near][1] + src->history[far][1]) * k_decimate_2_pairs[i];
        }
        output[0] = decimate_2_round(sum[0]); output[1] = decimate_2_round(sum[1]);
    }
    src->position = (uint8_t)((newest + 1u) % PHON_PCM_DECIMATE_2_TAPS);
    src->phase ^= 1u;
}

static bool decimate_2_step(phon_pcm_decimate_2_t *src, int32_t left, int32_t right,
                            int32_t *output, size_t output_capacity, size_t *produced)
{
    if (src->phase == 0u && *produced == output_capacity) { return false; }
    const bool emit = src->phase == 0u;
    decimate_2_push(src, left, right, output != NULL ? &output[*produced * 2u] : NULL);
    if (emit) { ++*produced; }
    return true;
}

int phon_pcm_decimate_2_process(phon_pcm_decimate_2_t *src, const int32_t *input, size_t input_frames,
                               size_t *consumed, int32_t *output, size_t output_capacity, size_t *produced)
{
    if (src == NULL || consumed == NULL || produced == NULL || src->finishing ||
        input_frames > SIZE_MAX / 2u || output_capacity > SIZE_MAX / 2u ||
        (input_frames != 0u && input == NULL) || (output_capacity != 0u && output == NULL)) { return -1; }
    *consumed = 0u; *produced = 0u;
    while (*consumed < input_frames &&
           decimate_2_step(src, input[*consumed * 2u], input[*consumed * 2u + 1u],
                           output, output_capacity, produced)) {
        src->have_input = true; ++*consumed;
    }
    return 0;
}

int phon_pcm_decimate_2_finish(phon_pcm_decimate_2_t *src, int32_t *output,
                              size_t output_capacity, size_t *produced, bool *done)
{
    if (src == NULL || produced == NULL || done == NULL || output_capacity > SIZE_MAX / 2u ||
        (output_capacity != 0u && output == NULL)) { return -1; }
    *produced = 0u;
    if (!src->finishing) {
        src->finishing = true;
        src->tail_remaining = src->have_input ? PHON_PCM_DECIMATE_2_TAPS - 1u : 0u;
    }
    while (src->tail_remaining != 0u && decimate_2_step(src, 0, 0, output, output_capacity, produced)) {
        --src->tail_remaining;
    }
    src->finished = src->tail_remaining == 0u; *done = src->finished;
    return 0;
}

int phon_pcm_soft_clip_q23(int32_t *out, const int32_t *in, size_t frames,
                          int32_t knee, int32_t ceiling, size_t *out_clipped)
{
    if (out_clipped != NULL) { *out_clipped = 0u; }
    if ((frames != 0u && (out == NULL || in == NULL)) || frames > SIZE_MAX / 2u ||
        knee <= 0 || knee > ceiling || ceiling > PHON_PCM_Q23_MAX) { return -1; }
    size_t clipped = 0u;
    for (size_t i = 0u; i < frames * 2u; ++i) { out[i] = soft_clip_sample(in[i], knee, ceiling, &clipped); }
    if (out_clipped != NULL) { *out_clipped = clipped; }
    return 0;
}

int phon_pcm_drift_init(phon_pcm_drift_t *d, uint32_t nominal_rate_hz,
                       uint32_t target_level_frames, uint32_t max_level_frames)
{
    if (d == NULL || nominal_rate_hz < 8000u || nominal_rate_hz > 192000u ||
        target_level_frames == 0u || max_level_frames < target_level_frames) { return -1; }
    memset(d, 0, sizeof(*d));
    d->nominal_rate_hz = nominal_rate_hz; d->target_level_frames = target_level_frames;
    d->max_level_frames = max_level_frames; d->min_level_frames = max_level_frames;
    return 0;
}

int phon_pcm_drift_account(phon_pcm_drift_t *d, size_t pushed_frames,
                          size_t popped_frames, int32_t *out_trim_ppm)
{
    if (d == NULL || d->target_level_frames == 0u) { return -1; }
    d->produced_frames += pushed_frames; d->consumed_frames += popped_frames;
    uint64_t q = (uint64_t)d->queued_frames + pushed_frames;
    if (q > d->max_level_frames) { q = d->max_level_frames; ++d->overruns; }
    if (popped_frames > q) { q = 0u; ++d->underruns; } else { q -= popped_frames; }
    d->queued_frames = (uint32_t)q;
    if (d->queued_frames < d->min_level_frames) { d->min_level_frames = d->queued_frames; }
    if (d->queued_frames > d->peak_level_frames) { d->peak_level_frames = d->queued_frames; }
    int64_t ppm = (((int64_t)d->queued_frames - (int64_t)d->target_level_frames) * 1000000) /
                  ((int64_t)d->target_level_frames * 16);
    d->drift_ppm = (int32_t)(ppm > 2000 ? 2000 : (ppm < -2000 ? -2000 : ppm));
    if (out_trim_ppm != NULL) { *out_trim_ppm = d->drift_ppm; }
    return 0;
}

int phon_pcm_boundary_init(phon_pcm_boundary_t *b, bool decimate_96_to_48,
                          uint32_t out_rate_hz, uint32_t target_level_frames,
                          uint32_t max_level_frames, int32_t knee, int32_t ceiling)
{
    if (b == NULL || knee <= 0 || knee > ceiling || ceiling > PHON_PCM_Q23_MAX) { return -1; }
    memset(b, 0, sizeof(*b));
    b->decimate_96_to_48 = decimate_96_to_48; b->knee = knee; b->ceiling = ceiling;
    if (decimate_96_to_48 && phon_pcm_decimate_2_init(&b->decim) != 0) { return -1; }
    return phon_pcm_drift_init(&b->drift, out_rate_hz, target_level_frames, max_level_frames);
}

int phon_pcm_boundary_process(phon_pcm_boundary_t *b, const int32_t *a, size_t a_frames,
                             uint32_t gain_a, const int32_t *b_aux, uint32_t gain_b,
                             size_t *out_consumed, int32_t *out, size_t out_capacity,
                             size_t *out_produced, size_t dac_popped_frames)
{
    if (b == NULL || out_consumed == NULL || out_produced == NULL ||
        gain_a > PHON_PCM_GAIN_MAX || gain_b > PHON_PCM_GAIN_MAX ||
        (b_aux == NULL && gain_b != 0u)) { return -1; }
    size_t consumed = 0u, produced = 0u;
    if (b->decimate_96_to_48) {
        if (phon_pcm_decimate_2_process(&b->decim, a, a_frames, &consumed, out, out_capacity, &produced) != 0) { return -1; }
    } else {
        if (a_frames > SIZE_MAX / 2u || out_capacity > SIZE_MAX / 2u ||
            (a_frames != 0u && a == NULL) || (out_capacity != 0u && out == NULL)) { return -1; }
        produced = a_frames < out_capacity ? a_frames : out_capacity; consumed = produced;
    }
    const int32_t *mix_a = b->decimate_96_to_48 ? out : a;
    size_t clipped = 0u;
    for (size_t i = 0u; i < produced * 2u; ++i) {
        int64_t m = ((int64_t)mix_a[i] * gain_a + (b_aux != NULL ? (int64_t)b_aux[i] * gain_b : 0)) / PHON_PCM_GAIN_ONE;
        out[i] = soft_clip_sample(m, b->knee, b->ceiling, &clipped);
    }
    b->clipped_samples += clipped;
    if (phon_pcm_drift_account(&b->drift, produced, dac_popped_frames, NULL) != 0) { return -1; }
    *out_consumed = consumed; *out_produced = produced;
    return 0;
}
