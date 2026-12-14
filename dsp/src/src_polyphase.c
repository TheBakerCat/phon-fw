/*
 * dsp/src/src_polyphase.c — Windowed-Sinc Polyphase Resampler (R2b)
 *
 * Uses a Blackman-Harris windowed sinc kernel (cutoff = min(1.0, out_rate/in_rate)).
 * Precomputes exact single-precision taps per sub-phase with 0 soft-double and 0 heap.
 */

#include "phon/dsp/src_polyphase.h"
#include "dsp_math.h"

#include <string.h>

static inline int32_t clamp_q23_src(float x)
{
    const float v = x * 8388608.0f;
    if (v > 8388607.0f)  { return 8388607; }
    if (v < -8388608.0f) { return -8388608; }
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

/* Compute exact normalized Blackman-Harris 12-tap windowed sinc kernel at offset frac in [0, 1) */
static void compute_bh_sinc_taps(float frac, float cutoff, float taps[PHON_SRC_TAPS])
{
    const float half_m = 0.5f * (float)(PHON_SRC_TAPS - 1u); /* 5.5 */
    const float win_scale = (2.0f * PHON_DSP_PI_F) / (float)PHON_SRC_TAPS;
    float sum = 0.0f;

    for (uint32_t i = 0u; i < PHON_SRC_TAPS; ++i) {
        /* Distance from center sample (history[PHON_SRC_TAPS-1] is newest): center = half_m - 1 + frac */
        const float n = ((float)i - half_m) - frac;
        const float u = (float)i + 0.5f - frac;

        float sinc_v = 1.0f;
        const float ang = PHON_DSP_PI_F * cutoff * n;
        if (phon_dsp_fabsf(ang) > 1.0e-5f) {
            float sn = 0.0f;
            phon_dsp_sin_cosf(ang, &sn, NULL);
            sinc_v = sn / ang;
        }

        /* 4-term Blackman-Harris window centered across [0 .. PHON_SRC_TAPS] */
        const float phi = win_scale * u;
        float s1 = 0.0f, c1 = 1.0f;
        phon_dsp_sin_cosf(phi, &s1, &c1);
        const float c2 = (2.0f * c1 * c1) - 1.0f;
        const float c3 = (4.0f * c1 * c1 * c1) - (3.0f * c1);
        float w = 0.35875f - (0.48829f * c1) + (0.14128f * c2) - (0.01168f * c3);
        if (w < 0.0f) { w = 0.0f; }

        const float tap = cutoff * sinc_v * w;
        taps[i] = tap;
        sum += tap;
    }

    if (sum > 1.0e-5f) {
        const float inv = 1.0f / sum;
        for (uint32_t i = 0u; i < PHON_SRC_TAPS; ++i) {
            taps[i] *= inv;
        }
    }
}

int phon_src_init(phon_src_polyphase_t *src, uint32_t in_rate_hz,
                 uint32_t out_rate_hz, uint8_t channels)
{
    if (src == NULL || in_rate_hz < 4000u || in_rate_hz > 192000u ||
        out_rate_hz < 4000u || out_rate_hz > 192000u ||
        channels == 0u || channels > PHON_SRC_MAX_CH) {
        return -1;
    }
    memset(src, 0, sizeof(*src));
    src->channels = channels;
    src->initialized = 1u;
    return phon_src_set_rates(src, in_rate_hz, out_rate_hz);
}

void phon_src_reset(phon_src_polyphase_t *src)
{
    if (src == NULL) { return; }
    memset(src->hist, 0, sizeof(src->hist));
    src->phase_acc = 0.0f;
}

int phon_src_set_rates(phon_src_polyphase_t *src, uint32_t in_rate_hz, uint32_t out_rate_hz)
{
    if (src == NULL || !src->initialized ||
        in_rate_hz < 4000u || in_rate_hz > 192000u ||
        out_rate_hz < 4000u || out_rate_hz > 192000u) {
        return -1;
    }
    src->in_rate_hz  = in_rate_hz;
    src->out_rate_hz = out_rate_hz;
    src->base_step   = (float)in_rate_hz / (float)out_rate_hz;
    src->cutoff_ratio = (in_rate_hz > out_rate_hz)
                      ? phon_dsp_clampf(0.92f * ((float)out_rate_hz / (float)in_rate_hz), 0.10f, 1.0f)
                      : 0.96f;
    return 0;
}

void phon_src_set_drift_ppm(phon_src_polyphase_t *src, float drift_ppm)
{
    if (src == NULL) { return; }
    src->drift_ppm = phon_dsp_clampf(drift_ppm, -PHON_SRC_MAX_DRIFT_PPM, PHON_SRC_MAX_DRIFT_PPM);
}

int phon_src_process_f32(phon_src_polyphase_t *src,
                        const float *in_pcm, size_t in_frames,
                        float *out_pcm, size_t max_out_frames)
{
    if (src == NULL || !src->initialized || in_pcm == NULL || out_pcm == NULL || max_out_frames == 0u) {
        return -1;
    }
    if (in_frames == 0u) {
        return 0;
    }

    const uint8_t ch = src->channels;
    const float step = src->base_step * (1.0f + (src->drift_ppm * 1.0e-6f));

    /* Exact unity passthrough optimization when 1:1 rate & zero drift */
    if (src->in_rate_hz == src->out_rate_hz && phon_dsp_fabsf(src->drift_ppm) < 0.01f &&
        phon_dsp_fabsf(src->phase_acc) < 1.0e-4f) {
        const size_t n = (in_frames < max_out_frames) ? in_frames : max_out_frames;
        memcpy(out_pcm, in_pcm, n * ch * sizeof(float));
        const size_t tail = (n >= PHON_SRC_TAPS) ? PHON_SRC_TAPS : n;
        for (size_t i = 0u; i < tail; ++i) {
            for (uint8_t c = 0u; c < ch; ++c) {
                src->hist[c][PHON_SRC_TAPS - tail + i] = in_pcm[(n - tail + i) * ch + c];
            }
        }
        return (int)n;
    }

    size_t in_pos = 0u;
    size_t out_cnt = 0u;

    /* Advance history and emit interpolated outputs whenever integer delay fits current input */
    while (out_cnt < max_out_frames) {
        while (src->phase_acc >= 1.0f) {
            if (in_pos >= in_frames) {
                return (int)out_cnt;
            }
            for (uint8_t c = 0u; c < ch; ++c) {
                memmove(&src->hist[c][0], &src->hist[c][1], (PHON_SRC_TAPS - 1u) * sizeof(float));
                src->hist[c][PHON_SRC_TAPS - 1u] = in_pcm[(in_pos * ch) + c];
            }
            ++in_pos;
            src->phase_acc -= 1.0f;
        }

        /* Quantize phase to 64 sub-phases + linear blend for crystal smoothness */
        const float scaled = src->phase_acc * (float)PHON_SRC_PHASES;
        uint32_t p0 = (uint32_t)scaled;
        if (p0 >= PHON_SRC_PHASES) { p0 = PHON_SRC_PHASES - 1u; }
        const float frac0 = (float)p0 / (float)PHON_SRC_PHASES;
        float taps[PHON_SRC_TAPS];
        compute_bh_sinc_taps(frac0 + ((scaled - (float)p0) / (float)PHON_SRC_PHASES),
                             src->cutoff_ratio, taps);

        for (uint8_t c = 0u; c < ch; ++c) {
            float acc = 0.0f;
            for (uint32_t t = 0u; t < PHON_SRC_TAPS; ++t) {
                acc += src->hist[c][t] * taps[t];
            }
            out_pcm[(out_cnt * ch) + c] = acc;
        }
        ++out_cnt;
        src->phase_acc += step;
    }

    return (int)out_cnt;
}

int phon_src_process_q23(phon_src_polyphase_t *src,
                        const int32_t *in_q23, size_t in_frames,
                        int32_t *out_q23, size_t max_out_frames)
{
    if (src == NULL || !src->initialized || in_q23 == NULL || out_q23 == NULL || max_out_frames == 0u) {
        return -1;
    }
    const uint8_t ch = src->channels;
    const float step = src->base_step * (1.0f + (src->drift_ppm * 1.0e-6f));
    const float inv_q23 = 1.0f / 8388608.0f;

    size_t in_pos = 0u;
    size_t out_cnt = 0u;
    while (out_cnt < max_out_frames) {
        while (src->phase_acc >= 1.0f) {
            if (in_pos >= in_frames) {
                return (int)out_cnt;
            }
            for (uint8_t c = 0u; c < ch; ++c) {
                memmove(&src->hist[c][0], &src->hist[c][1], (PHON_SRC_TAPS - 1u) * sizeof(float));
                src->hist[c][PHON_SRC_TAPS - 1u] = (float)in_q23[(in_pos * ch) + c] * inv_q23;
            }
            ++in_pos;
            src->phase_acc -= 1.0f;
        }

        float taps[PHON_SRC_TAPS];
        compute_bh_sinc_taps(src->phase_acc, src->cutoff_ratio, taps);
        for (uint8_t c = 0u; c < ch; ++c) {
            float acc = 0.0f;
            for (uint32_t t = 0u; t < PHON_SRC_TAPS; ++t) {
                acc += src->hist[c][t] * taps[t];
            }
            out_q23[(out_cnt * ch) + c] = clamp_q23_src(acc);
        }
        ++out_cnt;
        src->phase_acc += step;
    }
    return (int)out_cnt;
}
