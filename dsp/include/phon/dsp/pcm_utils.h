/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * dsp/include/phon/dsp/pcm_utils.h
 *
 * Portable pure-C11 PCM splicing, silence/noise analysis, format conversion,
 * and saturation primitives (zero heap, zero SDK headers, stack < 512 B).
 */

#ifndef PHON_DSP_PCM_UTILS_H
#define PHON_DSP_PCM_UTILS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_PCM_Q23_MIN_VAL     (-8388608)
#define PHON_PCM_Q23_MAX_VAL     (8388607)
#define PHON_PCM_FADE_GAIN_MAX   (16384)

typedef enum {
    PHON_DEMUX_FMT_UNKNOWN = 0u,
    PHON_DEMUX_FMT_FLAC    = 1u,
    PHON_DEMUX_FMT_WAV     = 2u,
    PHON_DEMUX_FMT_WMA     = 3u,
    PHON_DEMUX_FMT_M4A     = 4u,
    PHON_DEMUX_FMT_APE     = 5u,
    PHON_DEMUX_FMT_DTS     = 6u,
    PHON_DEMUX_FMT_AMR     = 7u,
    PHON_DEMUX_FMT_OGG     = 8u,
} phon_demux_fmt_t;

/* -------------------------------------------------------------------------
 * Channel splicing (interleaved stereo <-> mono)
 * ------------------------------------------------------------------------- */

/* Downmix interleaved 16-bit stereo (L, R) to mono ((L + R) >> 1).
 * In-place safe when out == in. */
void phon_pcm_dual_to_single_i16(int16_t *out, const int16_t *in, size_t frames);

/* Duplicate mono 16-bit samples to interleaved stereo (L=x, R=x).
 * In-place safe when out == in. */
void phon_pcm_single_to_dual_i16(int16_t *out, const int16_t *in, size_t samples);

/* Downmix interleaved 32-bit stereo (L, R) to mono ((L + R) >> 1).
 * In-place safe when out == in. */
void phon_pcm_dual_to_single_i32(int32_t *out, const int32_t *in, size_t frames);

/* Duplicate mono 32-bit samples to interleaved stereo (L=x, R=x).
 * In-place safe when out == in. */
void phon_pcm_single_to_dual_i32(int32_t *out, const int32_t *in, size_t samples);

/* -------------------------------------------------------------------------
 * PCM silence & noise-threshold analysis
 * ------------------------------------------------------------------------- */

/* Return true if any sample in the buffer is non-zero, false if all-zero
 * (or ptr == NULL / too short for one sample). byte_len is in bytes;
 * trailing partial sample bytes (<2 or <4) are ignored. */
bool phon_pcm_silence_check(const void *ptr, size_t byte_len, bool is_32bit);

/* Return true if any sample strictly exceeds +/- threshold (|sample| > thr).
 * For is_32bit == true, thr_16bit is scaled by 256 (<< 8) into Q23 domain. */
bool phon_pcm_noise_check(const void *ptr, size_t byte_len, bool is_32bit, int32_t thr_16bit);

/* -------------------------------------------------------------------------
 * Format conversion & saturation
 * ------------------------------------------------------------------------- */

/* Convert 16-bit Q15 samples to 32-bit Q23 (x << 8). In-place safe if out == in. */
void phon_pcm_i16_to_i32_q23(const int16_t *in, int32_t *out, size_t npoint);

/* Convert 32-bit Q23 samples to 16-bit Q15 with rounding ((x + 0x80) >> 8)
 * and saturation to [INT16_MIN, INT16_MAX]. In-place safe if out == in. */
void phon_pcm_i32_q23_to_i16_round(const int32_t *in, int16_t *out, size_t npoint);

/* Sign-extend 16-bit samples to 32-bit without shifting. In-place safe if out == in. */
void phon_pcm_i16_to_i32_signext(const int16_t *in, int32_t *out, size_t npoint);

/* Saturate 32-bit samples to [INT16_MIN, INT16_MAX] without shifting.
 * In-place safe if out == in. */
void phon_pcm_i32_to_i16_sat(const int32_t *in, int16_t *out, size_t npoint);

/* Unpack 3-byte little-endian 24-bit samples to 16-bit (top 16 bits, truncating
 * LSB byte). In-place safe if out == (const int16_t *)in. */
void phon_pcm_24p_to_i16(const uint8_t *in, int16_t *out, size_t npoint);

/* Unpack 3-byte little-endian 24-bit samples to sign-extended 32-bit integers.
 * In-place safe if (const uint8_t *)out == in. */
void phon_pcm_24p_to_i32(const uint8_t *in, int32_t *out, size_t npoint);

/* Saturate 32-bit samples in-place to signed 24-bit Q23 [-8388608, 8388607]. */
void phon_pcm_saturate_q23(int32_t *data, size_t npoint);

/* -------------------------------------------------------------------------
 * Peak & mean-square power analysis (Wave 9A)
 * ------------------------------------------------------------------------- */

/* Return peak absolute integer amplitude max(|mono_pcm[i]|) in [0, 32768]. */
int32_t phon_pcm_peak_i16(const int16_t *mono_pcm, size_t npoint);

/* Return peak absolute integer amplitude max(|mono_pcm[i]|) saturated to INT32_MAX. */
int32_t phon_pcm_peak_i32(const int32_t *mono_pcm, size_t npoint);

/* Return mean-square power sum(x[i]^2) / npoint (SDK rms_calc contract). */
float phon_pcm_mean_square_i16(const int16_t *mono_pcm, size_t npoint);
float phon_pcm_mean_square_i32(const int32_t *mono_pcm, size_t npoint);

/* -------------------------------------------------------------------------
 * Q14 integer fade / crossfade (PHON_PCM_FADE_GAIN_MAX = 16384)
 * ------------------------------------------------------------------------- */

int32_t phon_pcm_fade_in_i16(int32_t value, int16_t step, int16_t *data,
                             size_t byte_len, uint8_t ch);
int32_t phon_pcm_fade_out_i16(int32_t value, int16_t step, int16_t *data,
                              size_t byte_len, uint8_t ch);
int32_t phon_pcm_fade_in_i32(int32_t value, int16_t step, int32_t *data,
                             size_t byte_len, uint8_t ch);
int32_t phon_pcm_fade_out_i32(int32_t value, int16_t step, int32_t *data,
                              size_t byte_len, uint8_t ch);

void phon_pcm_crossfade_i16(int16_t *fin, int16_t *fout, int16_t *out,
                            size_t byte_len, uint8_t ch);
void phon_pcm_crossfade_i32(int32_t *fin, int32_t *fout, int32_t *out,
                            size_t byte_len, uint8_t ch);

/* -------------------------------------------------------------------------
 * Float [0.0f, 1.0f] gain fade / crossfade
 * ------------------------------------------------------------------------- */

float phon_pcm_fade_in_f32(void *data, float step, float value,
                           int ch, int per_ch_npoint, bool is_32bit);
float phon_pcm_fade_out_f32(void *data, float step, float value,
                            int ch, int per_ch_npoint, bool is_32bit);
void phon_pcm_xfade_f32(float *fin_value, float *fout_value, float step,
                        void *fin, void *fout, void *out,
                        size_t byte_len, uint8_t ch, bool is_32bit);

/* -------------------------------------------------------------------------
 * Unsigned division with ceiling / half-up rounding & container magic probe
 * ------------------------------------------------------------------------- */

uint64_t phon_udiv64_u32_ceil(uint64_t n, uint32_t d);
uint64_t phon_udiv64_u32_round(uint64_t n, uint32_t d);
uint32_t phon_udiv32_round(uint32_t n, uint32_t d);

phon_demux_fmt_t phon_demux_probe_magic(const uint8_t *data, size_t len);

/* -------------------------------------------------------------------------
 * Saturating multi-channel PCM accumulation (Wave 9B mixer core)
 * ------------------------------------------------------------------------- */

/* Saturating accumulate src into dst: dst[i] = clamp_i16(dst[i] + src[i]). */
void phon_pcm_mix_accum_i16(int16_t *dst, const int16_t *src, size_t samples);

/* Saturating accumulate src into dst in 24-bit Q23 domain [-8388608, 8388607]. */
void phon_pcm_mix_accum_q23(int32_t *dst, const int32_t *src, size_t samples);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_PCM_UTILS_H */
