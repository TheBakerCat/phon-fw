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
