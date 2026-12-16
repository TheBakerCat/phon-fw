/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * dsp/src/pcm_utils.c
 *
 * Portable pure-C11 PCM splicing, silence/noise analysis, format conversion,
 * and saturation primitives (zero heap, zero SDK headers, stack < 512 B).
 */

#include "phon/dsp/pcm_utils.h"

#include <string.h>

static inline int16_t clamp_i16(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)v;
}

static inline int32_t clamp_q23(int32_t v)
{
    if (v > PHON_PCM_Q23_MAX_VAL) {
        return PHON_PCM_Q23_MAX_VAL;
    }
    if (v < PHON_PCM_Q23_MIN_VAL) {
        return PHON_PCM_Q23_MIN_VAL;
    }
    return v;
}

static inline int64_t floor_div2_i64(int64_t sum)
{
    if (sum >= 0) {
        return sum >> 1;
    }
    return -(((-sum) + 1) >> 1);
}

static inline int64_t floor_div256_i64(int64_t sum)
{
    if (sum >= 0) {
        return sum >> 8;
    }
    return -(((-sum) + 255) >> 8);
}

void phon_pcm_dual_to_single_i16(int16_t *out, const int16_t *in, size_t frames)
{
    if (out == NULL || in == NULL || frames == 0u) {
        return;
    }
    for (size_t i = 0u; i < frames; ++i) {
        const int64_t sum = (int64_t)in[2u * i] + (int64_t)in[2u * i + 1u];
        out[i] = (int16_t)floor_div2_i64(sum);
    }
}

void phon_pcm_single_to_dual_i16(int16_t *out, const int16_t *in, size_t samples)
{
    if (out == NULL || in == NULL || samples == 0u) {
        return;
    }
    for (size_t i = samples; i-- > 0u;) {
        const int16_t s = in[i];
        out[2u * i + 1u] = s;
        out[2u * i]      = s;
    }
}

void phon_pcm_dual_to_single_i32(int32_t *out, const int32_t *in, size_t frames)
{
    if (out == NULL || in == NULL || frames == 0u) {
        return;
    }
    for (size_t i = 0u; i < frames; ++i) {
        const int64_t sum = (int64_t)in[2u * i] + (int64_t)in[2u * i + 1u];
        out[i] = (int32_t)floor_div2_i64(sum);
    }
}

void phon_pcm_single_to_dual_i32(int32_t *out, const int32_t *in, size_t samples)
{
    if (out == NULL || in == NULL || samples == 0u) {
        return;
    }
    for (size_t i = samples; i-- > 0u;) {
        const int32_t s = in[i];
        out[2u * i + 1u] = s;
        out[2u * i]      = s;
    }
}

bool phon_pcm_silence_check(const void *ptr, size_t byte_len, bool is_32bit)
{
    if (ptr == NULL) {
        return false;
    }
    const uint8_t *p = (const uint8_t *)ptr;
    if (is_32bit) {
        const size_t n = byte_len >> 2u;
        for (size_t i = 0u; i < n; ++i) {
            int32_t v = 0;
            memcpy(&v, p + i * sizeof(v), sizeof(v));
            if (v != 0) {
                return true;
            }
        }
        return false;
    }
    const size_t n = byte_len >> 1u;
    for (size_t i = 0u; i < n; ++i) {
        int16_t v = 0;
        memcpy(&v, p + i * sizeof(v), sizeof(v));
        if (v != 0) {
            return true;
        }
    }
    return false;
}

bool phon_pcm_noise_check(const void *ptr, size_t byte_len, bool is_32bit, int32_t thr_16bit)
{
    if (ptr == NULL) {
        return false;
    }
    const uint8_t *p = (const uint8_t *)ptr;
    if (is_32bit) {
        const int64_t thr = (int64_t)thr_16bit * 256;
        const size_t n = byte_len >> 2u;
        for (size_t i = 0u; i < n; ++i) {
            int32_t v = 0;
            memcpy(&v, p + i * sizeof(v), sizeof(v));
            if ((int64_t)v > thr || (int64_t)v < -thr) {
                return true;
            }
        }
        return false;
    }
    const int64_t thr = (int64_t)thr_16bit;
    const size_t n = byte_len >> 1u;
    for (size_t i = 0u; i < n; ++i) {
        int16_t v = 0;
        memcpy(&v, p + i * sizeof(v), sizeof(v));
        if ((int64_t)v > thr || (int64_t)v < -thr) {
            return true;
        }
    }
    return false;
}

void phon_pcm_i16_to_i32_q23(const int16_t *in, int32_t *out, size_t npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = npoint; i-- > 0u;) {
        out[i] = (int32_t)((uint32_t)(int32_t)in[i] << 8u);
    }
}

void phon_pcm_i32_q23_to_i16_round(const int32_t *in, int16_t *out, size_t npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = 0u; i < npoint; ++i) {
        const int64_t rounded = floor_div256_i64((int64_t)in[i] + 128);
        out[i] = clamp_i16(rounded);
    }
}

void phon_pcm_i16_to_i32_signext(const int16_t *in, int32_t *out, size_t npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = npoint; i-- > 0u;) {
        out[i] = (int32_t)in[i];
    }
}

void phon_pcm_i32_to_i16_sat(const int32_t *in, int16_t *out, size_t npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = 0u; i < npoint; ++i) {
        out[i] = clamp_i16((int64_t)in[i]);
    }
}

void phon_pcm_24p_to_i16(const uint8_t *in, int16_t *out, size_t npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = 0u; i < npoint; ++i) {
        const uint8_t *src = in + 3u * i;
        const uint16_t raw = (uint16_t)src[1] | (uint16_t)((uint16_t)src[2] << 8u);
        out[i] = (int16_t)raw;
    }
}

void phon_pcm_24p_to_i32(const uint8_t *in, int32_t *out, size_t npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = npoint; i-- > 0u;) {
        const uint8_t *src = in + 3u * i;
        uint32_t raw = (uint32_t)src[0] |
                       ((uint32_t)src[1] << 8u) |
                       ((uint32_t)src[2] << 16u);
        if ((raw & 0x00800000u) != 0u) {
            raw |= 0xFF000000u;
        }
        out[i] = (int32_t)raw;
    }
}

void phon_pcm_saturate_q23(int32_t *data, size_t npoint)
{
    if (data == NULL || npoint == 0u) {
        return;
    }
    for (size_t i = 0u; i < npoint; ++i) {
        data[i] = clamp_q23(data[i]);
    }
}

/* -------------------------------------------------------------------------
 * Peak & mean-square power analysis (Wave 9A)
 * ------------------------------------------------------------------------- */

int32_t phon_pcm_peak_i16(const int16_t *mono_pcm, size_t npoint)
{
    if (mono_pcm == NULL || npoint == 0u) {
        return 0;
    }
    int32_t peak = 0;
    for (size_t i = 0u; i < npoint; ++i) {
        const int32_t v = (int32_t)mono_pcm[i];
        const int32_t a = (v < 0) ? -v : v;
        if (a > peak) {
            peak = a;
        }
    }
    return peak;
}

int32_t phon_pcm_peak_i32(const int32_t *mono_pcm, size_t npoint)
{
    if (mono_pcm == NULL || npoint == 0u) {
        return 0;
    }
    uint32_t peak = 0u;
    for (size_t i = 0u; i < npoint; ++i) {
        const int32_t v = mono_pcm[i];
        const uint32_t a = (v < 0) ? (0u - (uint32_t)v) : (uint32_t)v;
        if (a > peak) {
            peak = a;
        }
    }
    return (peak > (uint32_t)INT32_MAX) ? INT32_MAX : (int32_t)peak;
}

float phon_pcm_mean_square_i16(const int16_t *mono_pcm, size_t npoint)
{
    if (mono_pcm == NULL || npoint == 0u) {
        return 0.0f;
    }
    double acc = 0.0;
    for (size_t i = 0u; i < npoint; ++i) {
        const double x = (double)mono_pcm[i];
        acc += x * x;
    }
    return (float)(acc / (double)npoint);
}

float phon_pcm_mean_square_i32(const int32_t *mono_pcm, size_t npoint)
{
    if (mono_pcm == NULL || npoint == 0u) {
        return 0.0f;
    }
    double acc = 0.0;
    for (size_t i = 0u; i < npoint; ++i) {
        const double x = (double)mono_pcm[i];
        acc += x * x;
    }
    return (float)(acc / (double)npoint);
}

/* -------------------------------------------------------------------------
 * Q14 integer fade / crossfade (PHON_PCM_FADE_GAIN_MAX = 16384)
 * ------------------------------------------------------------------------- */

static inline int32_t scale_q14(int32_t sample, int32_t gain_q14)
{
    const int64_t prod = (int64_t)sample * (int64_t)gain_q14;
    if (prod >= 0) {
        return (int32_t)(prod >> 14);
    }
    return -(int32_t)(((-prod) + 16383) >> 14);
}

int32_t phon_pcm_fade_in_i16(int32_t value, int16_t step, int16_t *data,
                             size_t byte_len, uint8_t ch)
{
    if (data == NULL || ch == 0u || byte_len < (size_t)ch * sizeof(int16_t)) {
        return value;
    }
    const size_t frames = byte_len / ((size_t)ch * sizeof(int16_t));
    int32_t g = value;
    if (g < 0) { g = 0; }
    if (g > PHON_PCM_FADE_GAIN_MAX) { g = PHON_PCM_FADE_GAIN_MAX; }
    const int32_t st = (step > 0) ? (int32_t)step : 0;

    for (size_t f = 0u; f < frames; ++f) {
        g += st;
        if (g > PHON_PCM_FADE_GAIN_MAX) {
            g = PHON_PCM_FADE_GAIN_MAX;
        }
        int16_t *row = data + f * (size_t)ch;
        for (uint8_t c = 0u; c < ch; ++c) {
            row[c] = clamp_i16((int64_t)scale_q14((int32_t)row[c], g));
        }
    }
    return g;
}

int32_t phon_pcm_fade_out_i16(int32_t value, int16_t step, int16_t *data,
                              size_t byte_len, uint8_t ch)
{
    if (data == NULL || ch == 0u || byte_len == 0u) {
        return value;
    }
    if (value <= 0) {
        memset(data, 0, byte_len);
        return 0;
    }
    const size_t frames = byte_len / ((size_t)ch * sizeof(int16_t));
    int32_t g = (value > PHON_PCM_FADE_GAIN_MAX) ? PHON_PCM_FADE_GAIN_MAX : value;
    const int32_t st = (step > 0) ? (int32_t)step : 0;

    for (size_t f = 0u; f < frames; ++f) {
        g -= st;
        if (g < 0) {
            g = 0;
        }
        int16_t *row = data + f * (size_t)ch;
        for (uint8_t c = 0u; c < ch; ++c) {
            row[c] = clamp_i16((int64_t)scale_q14((int32_t)row[c], g));
        }
    }
    return g;
}

int32_t phon_pcm_fade_in_i32(int32_t value, int16_t step, int32_t *data,
                             size_t byte_len, uint8_t ch)
{
    if (data == NULL || ch == 0u || byte_len < (size_t)ch * sizeof(int32_t)) {
        return value;
    }
    const size_t frames = byte_len / ((size_t)ch * sizeof(int32_t));
    int32_t g = value;
    if (g < 0) { g = 0; }
    if (g > PHON_PCM_FADE_GAIN_MAX) { g = PHON_PCM_FADE_GAIN_MAX; }
    const int32_t st = (step > 0) ? (int32_t)step : 0;

    for (size_t f = 0u; f < frames; ++f) {
        g += st;
        if (g > PHON_PCM_FADE_GAIN_MAX) {
            g = PHON_PCM_FADE_GAIN_MAX;
        }
        int32_t *row = data + f * (size_t)ch;
        for (uint8_t c = 0u; c < ch; ++c) {
            row[c] = scale_q14(row[c], g);
        }
    }
    return g;
}

int32_t phon_pcm_fade_out_i32(int32_t value, int16_t step, int32_t *data,
                              size_t byte_len, uint8_t ch)
{
    if (data == NULL || ch == 0u || byte_len == 0u) {
        return value;
    }
    if (value <= 0) {
        memset(data, 0, byte_len);
        return 0;
    }
    const size_t frames = byte_len / ((size_t)ch * sizeof(int32_t));
    int32_t g = (value > PHON_PCM_FADE_GAIN_MAX) ? PHON_PCM_FADE_GAIN_MAX : value;
    const int32_t st = (step > 0) ? (int32_t)step : 0;

    for (size_t f = 0u; f < frames; ++f) {
        g -= st;
        if (g < 0) {
            g = 0;
        }
        int32_t *row = data + f * (size_t)ch;
        for (uint8_t c = 0u; c < ch; ++c) {
            row[c] = scale_q14(row[c], g);
        }
    }
    return g;
}

void phon_pcm_crossfade_i16(int16_t *fin, int16_t *fout, int16_t *out,
                            size_t byte_len, uint8_t ch)
{
    if (fin == NULL || fout == NULL || out == NULL || ch == 0u) {
        return;
    }
    const size_t frames = byte_len / ((size_t)ch * sizeof(int16_t));
    if (frames == 0u) {
        return;
    }
    int32_t step = (int32_t)(PHON_PCM_FADE_GAIN_MAX / (uint32_t)frames);
    if (step < 1) { step = 1; }
    if (step > INT16_MAX) { step = INT16_MAX; }
    (void)phon_pcm_fade_in_i16(0, (int16_t)step, fin, byte_len, ch);
    (void)phon_pcm_fade_out_i16(PHON_PCM_FADE_GAIN_MAX, (int16_t)step, fout, byte_len, ch);
    const size_t total = frames * (size_t)ch;
    for (size_t i = 0u; i < total; ++i) {
        out[i] = clamp_i16((int64_t)fin[i] + (int64_t)fout[i]);
    }
}

void phon_pcm_crossfade_i32(int32_t *fin, int32_t *fout, int32_t *out,
                            size_t byte_len, uint8_t ch)
{
    if (fin == NULL || fout == NULL || out == NULL || ch == 0u) {
        return;
    }
    const size_t frames = byte_len / ((size_t)ch * sizeof(int32_t));
    if (frames == 0u) {
        return;
    }
    int32_t step = (int32_t)(PHON_PCM_FADE_GAIN_MAX / (uint32_t)frames);
    if (step < 1) { step = 1; }
    if (step > INT16_MAX) { step = INT16_MAX; }
    (void)phon_pcm_fade_in_i32(0, (int16_t)step, fin, byte_len, ch);
    (void)phon_pcm_fade_out_i32(PHON_PCM_FADE_GAIN_MAX, (int16_t)step, fout, byte_len, ch);
    const size_t total = frames * (size_t)ch;
    for (size_t i = 0u; i < total; ++i) {
        const int64_t sum = (int64_t)fin[i] + (int64_t)fout[i];
        if (sum > INT32_MAX) {
            out[i] = INT32_MAX;
        } else if (sum < INT32_MIN) {
            out[i] = INT32_MIN;
        } else {
            out[i] = (int32_t)sum;
        }
    }
}

/* -------------------------------------------------------------------------
 * Float [0.0f, 1.0f] gain fade / crossfade
 * ------------------------------------------------------------------------- */

float phon_pcm_fade_in_f32(void *data, float step, float value,
                           int ch, int per_ch_npoint, bool is_32bit)
{
    if (data == NULL || ch <= 0 || per_ch_npoint <= 0) {
        return value;
    }
    float g = value;
    if (g < 0.0f) { g = 0.0f; }
    if (g > 1.0f) { g = 1.0f; }
    const float st = (step > 0.0f) ? step : 0.0f;

    if (is_32bit) {
        int32_t *p = (int32_t *)data;
        for (int f = 0; f < per_ch_npoint; ++f) {
            g += st;
            if (g > 1.0f) { g = 1.0f; }
            for (int c = 0; c < ch; ++c) {
                p[f * ch + c] = (int32_t)((float)p[f * ch + c] * g);
            }
        }
    } else {
        int16_t *p = (int16_t *)data;
        for (int f = 0; f < per_ch_npoint; ++f) {
            g += st;
            if (g > 1.0f) { g = 1.0f; }
            for (int c = 0; c < ch; ++c) {
                p[f * ch + c] = clamp_i16((int64_t)((float)p[f * ch + c] * g));
            }
        }
    }
    return g;
}

float phon_pcm_fade_out_f32(void *data, float step, float value,
                            int ch, int per_ch_npoint, bool is_32bit)
{
    if (data == NULL || ch <= 0 || per_ch_npoint <= 0) {
        return value;
    }
    float g = value;
    if (g < 0.0f) { g = 0.0f; }
    if (g > 1.0f) { g = 1.0f; }
    const float st = (step > 0.0f) ? step : 0.0f;

    if (is_32bit) {
        int32_t *p = (int32_t *)data;
        if (g <= 0.0f) {
            memset(p, 0, (size_t)per_ch_npoint * (size_t)ch * sizeof(int32_t));
            return 0.0f;
        }
        for (int f = 0; f < per_ch_npoint; ++f) {
            g -= st;
            if (g < 0.0f) { g = 0.0f; }
            for (int c = 0; c < ch; ++c) {
                p[f * ch + c] = (int32_t)((float)p[f * ch + c] * g);
            }
        }
    } else {
        int16_t *p = (int16_t *)data;
        if (g <= 0.0f) {
            memset(p, 0, (size_t)per_ch_npoint * (size_t)ch * sizeof(int16_t));
            return 0.0f;
        }
        for (int f = 0; f < per_ch_npoint; ++f) {
            g -= st;
            if (g < 0.0f) { g = 0.0f; }
            for (int c = 0; c < ch; ++c) {
                p[f * ch + c] = clamp_i16((int64_t)((float)p[f * ch + c] * g));
            }
        }
    }
    return g;
}

void phon_pcm_xfade_f32(float *fin_value, float *fout_value, float step,
                        void *fin, void *fout, void *out,
                        size_t byte_len, uint8_t ch, bool is_32bit)
{
    if (fin_value == NULL || fout_value == NULL || fin == NULL || fout == NULL ||
        out == NULL || ch == 0u) {
        return;
    }
    const size_t sb = is_32bit ? sizeof(int32_t) : sizeof(int16_t);
    const size_t frames = byte_len / ((size_t)ch * sb);
    if (frames == 0u) {
        return;
    }
    *fin_value  = phon_pcm_fade_in_f32(fin, step, *fin_value, (int)ch, (int)frames, is_32bit);
    *fout_value = phon_pcm_fade_out_f32(fout, step, *fout_value, (int)ch, (int)frames, is_32bit);
    const size_t total = frames * (size_t)ch;
    if (is_32bit) {
        const int32_t *a = (const int32_t *)fin;
        const int32_t *b = (const int32_t *)fout;
        int32_t *dst = (int32_t *)out;
        for (size_t i = 0u; i < total; ++i) {
            dst[i] = clamp_q23((int32_t)((int64_t)a[i] + (int64_t)b[i]));
        }
    } else {
        const int16_t *a = (const int16_t *)fin;
        const int16_t *b = (const int16_t *)fout;
        int16_t *dst = (int16_t *)out;
        for (size_t i = 0u; i < total; ++i) {
            dst[i] = clamp_i16((int64_t)a[i] + (int64_t)b[i]);
        }
    }
}

/* -------------------------------------------------------------------------
 * Unsigned division with ceiling / half-up rounding & container magic probe
 * ------------------------------------------------------------------------- */

uint64_t phon_udiv64_u32_ceil(uint64_t n, uint32_t d)
{
    if (d == 0u) {
        return 0u;
    }
    const uint64_t q = n / (uint64_t)d;
    const uint64_t rem = n - q * (uint64_t)d;
    return q + ((rem != 0u) ? 1u : 0u);
}

uint64_t phon_udiv64_u32_round(uint64_t n, uint32_t d)
{
    if (d == 0u) {
        return 0u;
    }
    const uint64_t q = n / (uint64_t)d;
    const uint64_t rem = n - q * (uint64_t)d;
    return q + (((rem << 1u) >= (uint64_t)d) ? 1u : 0u);
}

uint32_t phon_udiv32_round(uint32_t n, uint32_t d)
{
    if (d == 0u) {
        return 0u;
    }
    const uint32_t q = n / d;
    const uint32_t rem = n - q * d;
    return q + ((((uint64_t)rem << 1u) >= (uint64_t)d) ? 1u : 0u);
}

phon_demux_fmt_t phon_demux_probe_magic(const uint8_t *data, size_t len)
{
    if (data == NULL || len < 4u) {
        return PHON_DEMUX_FMT_UNKNOWN;
    }
    if (memcmp(data, "fLaC", 4u) == 0) {
        return PHON_DEMUX_FMT_FLAC;
    }
    if (memcmp(data, "RIFF", 4u) == 0) {
        return PHON_DEMUX_FMT_WAV;
    }
    if (memcmp(data, "MAC ", 4u) == 0) {
        return PHON_DEMUX_FMT_APE;
    }
    if (memcmp(data, "OggS", 4u) == 0) {
        return PHON_DEMUX_FMT_OGG;
    }
    if (len >= 6u && memcmp(data, "#!AMR\n", 6u) == 0) {
        return PHON_DEMUX_FMT_AMR;
    }
    if (len >= 8u) {
        static const uint8_t k_asf_hdr[8] = {
            0x30u, 0x26u, 0xB2u, 0x75u, 0x8Eu, 0x66u, 0xCFu, 0x11u
        };
        if (memcmp(data, k_asf_hdr, sizeof(k_asf_hdr)) == 0) {
            return PHON_DEMUX_FMT_WMA;
        }
        if (memcmp(data + 4u, "ftyp", 4u) == 0) {
            return PHON_DEMUX_FMT_M4A;
        }
        if (memcmp(data, "DTSHDHDR", 8u) == 0) {
            return PHON_DEMUX_FMT_DTS;
        }
    }
    return PHON_DEMUX_FMT_UNKNOWN;
}

void phon_pcm_mix_accum_i16(int16_t *dst, const int16_t *src, size_t samples)
{
    if (dst == NULL || src == NULL || samples == 0u) {
        return;
    }
    for (size_t i = 0u; i < samples; ++i) {
        dst[i] = clamp_i16((int64_t)dst[i] + (int64_t)src[i]);
    }
}

void phon_pcm_mix_accum_q23(int32_t *dst, const int32_t *src, size_t samples)
{
    if (dst == NULL || src == NULL || samples == 0u) {
        return;
    }
    for (size_t i = 0u; i < samples; ++i) {
        const int64_t sum = (int64_t)dst[i] + (int64_t)src[i];
        if (sum > PHON_PCM_Q23_MAX_VAL) {
            dst[i] = PHON_PCM_Q23_MAX_VAL;
        } else if (sum < PHON_PCM_Q23_MIN_VAL) {
            dst[i] = PHON_PCM_Q23_MIN_VAL;
        } else {
            dst[i] = (int32_t)sum;
        }
    }
}
