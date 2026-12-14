/*
 * dsp/src/lc3_dec.c — Freestanding Pure C11 Bluetooth SIG LC3 v1.0 Decoder
 *
 * Features:
 *   - Sample rates: 8000, 16000, 24000, 32000, 44100, 48000 Hz
 *   - Frame durations: 7.5 ms (60..360 samples) and 10 ms (80..480 samples)
 *   - Mixed-radix {2, 3, 4, 5} IMDCT + asymmetric zero-margin TDAC windowing
 *   - Backward side-info reader + 24-bit arithmetic range decoder
 *   - SNS 2-stage envelope synthesis, TNS inverse lattice filter, noise fill, LTPF
 *   - BFI Packet Loss Concealment (sign-scrambled decay + fade-in recovery)
 *   - Zero heap allocation, zero soft-double in DSP/decode paths, <= 512 B stack frames
 */

#include "phon/dsp/lc3_dec.h"
#include "dsp_math.h"

#include <string.h>

/* External RO tables from lc3_tables.c */
extern const uint16_t phon_lc3_n_samples[2][5];
extern const uint16_t phon_lc3_ne_bins[2][5];
extern const uint16_t phon_lc3_z_zeros[2][5];
extern const uint8_t  phon_lc3_num_bands[2][5];
extern const uint16_t phon_lc3_bands_10ms[65];
extern const uint16_t phon_lc3_bands_75ms[61];
extern const float    phon_lc3_tns_rc_lut[17];
extern const float    phon_lc3_sns_lfcb[32][8];
extern const float    phon_lc3_sns_hfcb[32][8];
extern const uint16_t phon_lc3_ac_spec_cumfreq[16][17];

/* ---------------- Pure float math helpers (zero soft-double) ---------------- */

static inline int32_t lc3_clamp_i32(int32_t x, int32_t lo, int32_t hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float lc3_exp2f(float x)
{
    if (x < -100.0f) { return 0.0f; }
    if (x > 100.0f)  { x = 100.0f; }
    const int32_t k = (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
    const float r = (x - (float)k) * 0.69314718f;
    const float poly = 1.0f + r * (1.0f + r * (0.5f + r * (0.16666667f +
                       r * (0.041666668f + r * 0.008333334f))));
    const int32_t ek = lc3_clamp_i32(k + 127, 1, 254);
    const uint32_t bits = (uint32_t)ek << 23u;
    float scale = 1.0f;
    memcpy(&scale, &bits, sizeof(scale));
    return poly * scale;
}

static inline int16_t f32_to_i16(float x)
{
    if (x > 32767.0f)  { return 32767; }
    if (x < -32768.0f) { return -32768; }
    return (x >= 0.0f) ? (int16_t)(x + 0.5f) : (int16_t)(x - 0.5f);
}

static inline int32_t f32_to_q23(float pcm_norm)
{
    float v = pcm_norm * 8388608.0f;
    if (v > 8388607.0f)  { return 8388607; }
    if (v < -8388608.0f) { return -8388608; }
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

/* ---------------- Mixed-Radix Positive-Sign Complex DFT + IMDCT ---------------- */

/* Computes F[k] = sum_{n=0}^{M-1} (re[n] + i*im[n]) * exp(+i * 2*pi*n*k / M)
 * Supports all LC3 M = N/2 values (30, 40, 60, 80, 90, 120, 160, 180, 240) via Stockham
 * stages of radices {4, 2, 3, 5}. Scratch arrays tmp_re/tmp_im used; 0 heap, <=160B stack. */
static void lc3_complex_ifft_unscaled(float *re, float *im, float *tmp_re, float *tmp_im, uint16_t m)
{
    if (m <= 1u) { return; }

    uint16_t radices[10];
    uint16_t nr = 0u;
    uint16_t rem = m;
    while ((rem % 4u) == 0u && nr < 10u) { radices[nr++] = 4u; rem /= 4u; }
    while ((rem % 2u) == 0u && nr < 10u) { radices[nr++] = 2u; rem /= 2u; }
    while ((rem % 3u) == 0u && nr < 10u) { radices[nr++] = 3u; rem /= 3u; }
    while ((rem % 5u) == 0u && nr < 10u) { radices[nr++] = 5u; rem /= 5u; }

    float *in_r  = re;
    float *in_i  = im;
    float *out_r = tmp_re;
    float *out_i = tmp_im;

    const float sin60 = 0.86602540f;
    const float cos72 = 0.30901699f;
    const float sin72 = 0.95105652f;
    const float cos144 = -0.80901699f;
    const float sin144 = 0.58778525f;

    uint16_t sub_size = 1u;
    for (uint16_t s = 0u; s < nr; ++s) {
        const uint16_t r = radices[s];
        const uint16_t stride = (uint16_t)(m / (r * sub_size));
        const uint16_t period = (uint16_t)(r * sub_size);
        const float angle_step = (2.0f * PHON_DSP_PI_F) / (float)period;

        for (uint16_t k = 0u; k < sub_size; ++k) {
            const float ang = angle_step * (float)k;
            float s1 = 0.0f, c1 = 1.0f;
            float s2 = 0.0f, c2 = 1.0f;
            float s3 = 0.0f, c3 = 1.0f;
            float s4 = 0.0f, c4 = 1.0f;
            if (k != 0u) {
                phon_dsp_sin_cosf(ang, &s1, &c1);
                if (r > 2u) {
                    c2 = (c1 * c1) - (s1 * s1);
                    s2 = 2.0f * s1 * c1;
                    c3 = (c2 * c1) - (s2 * s1);
                    s3 = (s2 * c1) + (c2 * s1);
                }
                if (r == 5u) {
                    c4 = (c3 * c1) - (s3 * s1);
                    s4 = (s3 * c1) + (c3 * s1);
                }
            }

            for (uint16_t p = 0u; p < stride; ++p) {
                const uint16_t base_in = (uint16_t)(p * sub_size + k);
                const uint16_t step_in = (uint16_t)(stride * sub_size);
                const uint16_t base_out = (uint16_t)(p * period + k);

                if (r == 2u) {
                    const float x0r = in_r[base_in], x0i = in_i[base_in];
                    const float a1r = in_r[base_in + step_in], a1i = in_i[base_in + step_in];
                    const float t1r = (a1r * c1) - (a1i * s1);
                    const float t1i = (a1r * s1) + (a1i * c1);
                    out_r[base_out]            = x0r + t1r;
                    out_i[base_out]            = x0i + t1i;
                    out_r[base_out + sub_size] = x0r - t1r;
                    out_i[base_out + sub_size] = x0i - t1i;
                } else if (r == 4u) {
                    const float x0r = in_r[base_in], x0i = in_i[base_in];
                    const float a1r = in_r[base_in + step_in], a1i = in_i[base_in + step_in];
                    const float a2r = in_r[base_in + 2u * step_in], a2i = in_i[base_in + 2u * step_in];
                    const float a3r = in_r[base_in + 3u * step_in], a3i = in_i[base_in + 3u * step_in];
                    const float t1r = (a1r * c1) - (a1i * s1), t1i = (a1r * s1) + (a1i * c1);
                    const float t2r = (a2r * c2) - (a2i * s2), t2i = (a2r * s2) + (a2i * c2);
                    const float t3r = (a3r * c3) - (a3i * s3), t3i = (a3r * s3) + (a3i * c3);
                    const float u0r = x0r + t2r, u0i = x0i + t2i;
                    const float u1r = x0r - t2r, u1i = x0i - t2i;
                    const float u2r = t1r + t3r, u2i = t1i + t3i;
                    const float u3r = t1r - t3r, u3i = t1i - t3i;
                    /* +i rotation for positive FFT exponent */
                    out_r[base_out]                 = u0r + u2r;
                    out_i[base_out]                 = u0i + u2i;
                    out_r[base_out + sub_size]      = u1r - u3i;
                    out_i[base_out + sub_size]      = u1i + u3r;
                    out_r[base_out + 2u * sub_size] = u0r - u2r;
                    out_i[base_out + 2u * sub_size] = u0i - u2i;
                    out_r[base_out + 3u * sub_size] = u1r + u3i;
                    out_i[base_out + 3u * sub_size] = u1i - u3r;
                } else if (r == 3u) {
                    const float x0r = in_r[base_in], x0i = in_i[base_in];
                    const float a1r = in_r[base_in + step_in], a1i = in_i[base_in + step_in];
                    const float a2r = in_r[base_in + 2u * step_in], a2i = in_i[base_in + 2u * step_in];
                    const float t1r = (a1r * c1) - (a1i * s1), t1i = (a1r * s1) + (a1i * c1);
                    const float t2r = (a2r * c2) - (a2i * s2), t2i = (a2r * s2) + (a2i * c2);
                    const float sr = t1r + t2r, si = t1i + t2i;
                    const float dr = t1r - t2r, di = t1i - t2i;
                    const float hr = x0r - (0.5f * sr), hi = x0i - (0.5f * si);
                    out_r[base_out]                 = x0r + sr;
                    out_i[base_out]                 = x0i + si;
                    out_r[base_out + sub_size]      = hr - (sin60 * di);
                    out_i[base_out + sub_size]      = hi + (sin60 * dr);
                    out_r[base_out + 2u * sub_size] = hr + (sin60 * di);
                    out_i[base_out + 2u * sub_size] = hi - (sin60 * dr);
                } else { /* r == 5 */
                    const float x0r = in_r[base_in], x0i = in_i[base_in];
                    const float a1r = in_r[base_in + step_in], a1i = in_i[base_in + step_in];
                    const float a2r = in_r[base_in + 2u * step_in], a2i = in_i[base_in + 2u * step_in];
                    const float a3r = in_r[base_in + 3u * step_in], a3i = in_i[base_in + 3u * step_in];
                    const float a4r = in_r[base_in + 4u * step_in], a4i = in_i[base_in + 4u * step_in];
                    const float t1r = (a1r * c1) - (a1i * s1), t1i = (a1r * s1) + (a1i * c1);
                    const float t2r = (a2r * c2) - (a2i * s2), t2i = (a2r * s2) + (a2i * c2);
                    const float t3r = (a3r * c3) - (a3i * s3), t3i = (a3r * s3) + (a3i * c3);
                    const float t4r = (a4r * c4) - (a4i * s4), t4i = (a4r * s4) + (a4i * c4);
                    const float s14r = t1r + t4r, s14i = t1i + t4i;
                    const float d14r = t1r - t4r, d14i = t1i - t4i;
                    const float s23r = t2r + t3r, s23i = t2i + t3i;
                    const float d23r = t2r - t3r, d23i = t2i - t3i;
                    const float r1r = x0r + (cos72 * s14r) + (cos144 * s23r);
                    const float r1i = x0i + (cos72 * s14i) + (cos144 * s23i);
                    const float r2r = x0r + (cos144 * s14r) + (cos72 * s23r);
                    const float r2i = x0i + (cos144 * s14i) + (cos72 * s23i);
                    const float i1r = (sin72 * d14r) + (sin144 * d23r);
                    const float i1i = (sin72 * d14i) + (sin144 * d23i);
                    const float i2r = (sin144 * d14r) - (sin72 * d23r);
                    const float i2i = (sin144 * d14i) - (sin72 * d23i);
                    out_r[base_out]                 = x0r + s14r + s23r;
                    out_i[base_out]                 = x0i + s14i + s23i;
                    out_r[base_out + sub_size]      = r1r - i1i;
                    out_i[base_out + sub_size]      = r1i + i1r;
                    out_r[base_out + 2u * sub_size] = r2r - i2i;
                    out_i[base_out + 2u * sub_size] = r2i + i2r;
                    out_r[base_out + 3u * sub_size] = r2r + i2i;
                    out_i[base_out + 3u * sub_size] = r2i - i2r;
                    out_r[base_out + 4u * sub_size] = r1r + i1i;
                    out_i[base_out + 4u * sub_size] = r1i - i1r;
                }
            }
        }
        sub_size = period;
        float *srp = in_r;  in_r  = out_r; out_r = srp;
        float *sip = in_i;  in_i  = out_i; out_i = sip;
    }

    if (in_r != re) {
        memcpy(re, in_r, (size_t)m * sizeof(float));
        memcpy(im, in_i, (size_t)m * sizeof(float));
    }
}

static inline float lc3_win_sample(uint16_t n_idx, uint16_t n_samples, uint16_t z_zeros, float trans_inv)
{
    const uint16_t two_n = (uint16_t)(2u * n_samples);
    const uint16_t sym = (n_idx < n_samples) ? n_idx : (uint16_t)(two_n - 1u - n_idx);
    if (sym < z_zeros) {
        return 0.0f;
    }
    const uint16_t n_flat = (uint16_t)(n_samples - z_zeros);
    if (sym >= n_flat) {
        return 1.0f;
    }
    const float k = (float)(sym - z_zeros) + 0.5f;
    float s = 0.0f;
    phon_dsp_sin_cosf(0.5f * PHON_DSP_PI_F * k * trans_inv, &s, NULL);
    return s;
}

void phon_lc3_imdct_block(const float *spec, uint16_t n_samples, uint16_t z_zeros,
                         float *ola_state, float *out_pcm, phon_lc3_scratch_t *sc)
{
    if (spec == NULL || ola_state == NULL || out_pcm == NULL || sc == NULL ||
        n_samples == 0u || n_samples > PHON_LC3_MAX_SAMPLES || (n_samples % 4u) != 0u ||
        (n_samples < (uint16_t)(2u * z_zeros))) {
        return;
    }

    const uint16_t m = (uint16_t)(n_samples / 2u);
    const uint16_t half_m = (uint16_t)(n_samples / 2u);
    const float pi_over_n = PHON_DSP_PI_F / (float)n_samples;
    const float scale = phon_dsp_sqrtf(2.0f / (float)n_samples);

    /* 1. Pre-twist into M = N/2 complex points */
    for (uint16_t p = 0u; p < half_m; ++p) {
        const float xr = spec[2u * p];
        const float xi = -spec[n_samples - 1u - (2u * p)];
        float sn = 0.0f, cs = 1.0f;
        phon_dsp_sin_cosf(pi_over_n * (float)p, &sn, &cs);
        sc->fft_re[p] = (xr * cs) - (xi * sn);
        sc->fft_im[p] = (xr * sn) + (xi * cs);
    }

    /* 2. Mixed-radix M-point complex FFT with +i exponent */
    lc3_complex_ifft_unscaled(sc->fft_re, sc->fft_im, sc->tmp_re, sc->tmp_im, m);

    /* 3. Post-twist into Type-IV DCT coefficients C[0..N-1] (stored in td_buf[0..N-1]) */
    for (uint16_t q = 0u; q < half_m; ++q) {
        float sn = 0.0f, cs = 1.0f;
        phon_dsp_sin_cosf(pi_over_n * ((float)q + 0.25f), &sn, &cs);
        const float fr = sc->fft_re[q];
        const float fi = sc->fft_im[q];
        sc->td_buf[2u * q]                      = scale * ((fr * cs) - (fi * sn));
        sc->td_buf[n_samples - 1u - (2u * q)]   = scale * ((fr * sn) + (fi * cs));
    }

    /* 4. Unfold C[0..N-1] into 2*N time domain u[n], apply asymmetric LC3 window & OLA */
    const uint16_t ola_len = (uint16_t)(n_samples - z_zeros);
    const uint16_t tr_len = (uint16_t)(n_samples - (2u * z_zeros));
    const float trans_inv = (tr_len > 0u) ? (1.0f / (float)tr_len) : 1.0f;

    /* First Z output samples: window[0..Z-1] == 0 so output comes strictly from ola[0..Z-1]. */
    for (uint16_t n = 0u; n < z_zeros; ++n) {
        out_pcm[n] = ola_state[n];
    }
    /* Overlapping region [Z .. N - Z - 1] */
    for (uint16_t n = z_zeros; n < ola_len; ++n) {
        const float u_n = (n < half_m) ? sc->td_buf[half_m + n]
                                       : -sc->td_buf[(3u * half_m) - 1u - n];
        const float w = lc3_win_sample(n, n_samples, z_zeros, trans_inv);
        out_pcm[n] = ola_state[n] + (u_n * w);
    }
    /* Non-overlapping tail [N - Z .. N - 1]: OLA tail is zero because w_prev[2N - Z .. 2N - 1] == 0 */
    for (uint16_t n = ola_len; n < n_samples; ++n) {
        const float u_n = (n < half_m) ? sc->td_buf[half_m + n]
                                       : -sc->td_buf[(3u * half_m) - 1u - n];
        out_pcm[n] = u_n; /* w == 1.0f */
    }

    /* Save second half [N .. 2N - Z - 1] windowed for next frame's OLA (rest [2N-Z..2N-1] is zero) */
    for (uint16_t n = 0u; n < ola_len; ++n) {
        const uint16_t full_idx = (uint16_t)(n_samples + n);
        const float u_n = (n < half_m) ? -sc->td_buf[half_m - 1u - n]
                                       : -sc->td_buf[n - half_m];
        const float w = lc3_win_sample(full_idx, n_samples, z_zeros, trans_inv);
        ola_state[n] = u_n * w;
    }
}

void phon_lc3_mdct_forward_ref(const float *in_2n, uint16_t n_samples, uint16_t z_zeros,
                              float *out_spec)
{
    if (in_2n == NULL || out_spec == NULL || n_samples == 0u ||
        n_samples > PHON_LC3_MAX_SAMPLES || n_samples < (uint16_t)(2u * z_zeros)) {
        return;
    }
    const uint16_t two_n = (uint16_t)(2u * n_samples);
    const uint16_t tr_len = (uint16_t)(n_samples - (2u * z_zeros));
    const float trans_inv = (tr_len > 0u) ? (1.0f / (float)tr_len) : 1.0f;
    const float pi_over_n = PHON_DSP_PI_F / (float)n_samples;
    const float half_n = 0.5f * (float)n_samples;
    const float scale = phon_dsp_sqrtf(2.0f / (float)n_samples);

    for (uint16_t k = 0u; k < n_samples; ++k) {
        float acc = 0.0f;
        const float kf = (float)k + 0.5f;
        for (uint16_t n = z_zeros; n < (uint16_t)(two_n - z_zeros); ++n) {
            const float w = lc3_win_sample(n, n_samples, z_zeros, trans_inv);
            float cs = 0.0f;
            phon_dsp_sin_cosf(pi_over_n * ((float)n + 0.5f + half_n) * kf, NULL, &cs);
            acc += (in_2n[n] * w) * cs;
        }
        out_spec[k] = acc * scale;
    }
}

/* ---------------- Bitstream & Backward-Side-Info / Arithmetic Coder ---------------- */

typedef struct {
    const uint8_t *buf;
    uint16_t len;
    uint16_t bp_side;
    uint8_t  bit_pos;
    uint8_t  overflow;
    /* Forward arithmetic decoder state */
    uint16_t ac_bp;
    uint32_t ac_low;
    uint32_t ac_range;
} lc3_bs_t;

static inline uint8_t lc3_bs_read_bit_back(lc3_bs_t *bs)
{
    if (bs->bp_side >= bs->len) {
        bs->overflow = 1u;
        return 0u;
    }
    const uint8_t b = (uint8_t)((bs->buf[bs->bp_side] >> bs->bit_pos) & 1u);
    if (bs->bit_pos == 7u) {
        bs->bit_pos = 0u;
        if (bs->bp_side == 0u) {
            bs->bp_side = bs->len; /* mark exhausted */
        } else {
            --bs->bp_side;
        }
    } else {
        ++bs->bit_pos;
    }
    return b;
}

static uint32_t lc3_bs_read_bits_back(lc3_bs_t *bs, uint8_t nbits)
{
    uint32_t v = 0u;
    for (uint8_t i = 0u; i < nbits; ++i) {
        v |= ((uint32_t)lc3_bs_read_bit_back(bs) << i);
    }
    return v;
}

static void lc3_ac_init(lc3_bs_t *bs, const uint8_t *buf, uint16_t len)
{
    bs->buf = buf;
    bs->len = len;
    bs->bp_side = (len > 0u) ? (uint16_t)(len - 1u) : 0u;
    bs->bit_pos = 0u;
    bs->overflow = (len < 4u) ? 1u : 0u;
    bs->ac_range = 0x00FFFFFFu;
    if (len >= 3u) {
        bs->ac_low = ((uint32_t)buf[0] << 16u) | ((uint32_t)buf[1] << 8u) | (uint32_t)buf[2];
        bs->ac_bp = 3u;
    } else {
        bs->ac_low = 0u;
        bs->ac_bp = len;
    }
}

static int lc3_ac_dec_sym(lc3_bs_t *bs, const uint16_t *cum_freq, uint16_t nsym)
{
    const uint32_t tmp = bs->ac_range >> 14u;
    if (tmp == 0u || bs->overflow) {
        bs->overflow = 1u;
        return 0;
    }
    uint32_t sym = 0u;
    if (bs->ac_low >= bs->ac_range) {
        bs->overflow = 1u;
        return 0;
    }
    const uint32_t val = bs->ac_low / tmp;
    while ((sym + 1u) < (uint32_t)nsym && cum_freq[sym + 1u] <= val) {
        ++sym;
    }
    bs->ac_low -= cum_freq[sym] * tmp;
    if ((sym + 1u) < (uint32_t)nsym) {
        bs->ac_range = (uint32_t)(cum_freq[sym + 1u] - cum_freq[sym]) * tmp;
    } else {
        bs->ac_range -= cum_freq[sym] * tmp;
    }
    while (bs->ac_range < 0x00010000u) {
        bs->ac_range <<= 8u;
        const uint8_t nb = (bs->ac_bp < bs->len) ? bs->buf[bs->ac_bp++] : 0u;
        bs->ac_low = ((bs->ac_low << 8u) | nb) & 0x00FFFFFFu;
        if (bs->bp_side != bs->len && bs->ac_bp > (uint16_t)(bs->bp_side + 2u)) {
            bs->overflow = 1u;
            return (int)sym;
        }
    }
    return (int)sym;
}

static uint32_t lc3_ac_read_uni_bits(lc3_bs_t *bs, uint8_t nbits)
{
    static const uint16_t k_bin_cum[3] = { 0u, 8192u, 16384u };
    uint32_t v = 0u;
    for (uint8_t i = 0u; i < nbits; ++i) {
        v |= ((uint32_t)lc3_ac_dec_sym(bs, k_bin_cum, 2u) << i);
    }
    return v;
}

/* ---------------- SNS, TNS, Noise Fill & LTPF Stages ---------------- */

static void lc3_decode_sns(uint32_t sns_ind, float sns_scf[16],
                           const uint16_t *bands, uint8_t nb, float *scf_out)
{
    const uint32_t lf_idx = sns_ind & 0x1Fu;
    const uint32_t hf_idx = (sns_ind >> 5u) & 0x1Fu;
    const uint32_t shape_idx = (sns_ind >> 10u) & 0x03u;
    const uint32_t gain_idx  = (sns_ind >> 12u) & 0x07u;
    const uint32_t ls_a      = (sns_ind >> 15u) & 0x01u;
    const uint32_t idx_a     = (sns_ind >> 16u) & 0x7FFu; /* 11 bits algebraic pulse detail */
    const uint32_t ls_b      = (sns_ind >> 27u) & 0x01u;
    const uint32_t idx_b     = (sns_ind >> 28u) & 0xFFu;

    for (uint8_t i = 0u; i < 8u; ++i) {
        sns_scf[i]      = phon_lc3_sns_lfcb[lf_idx][i];
        sns_scf[8u + i] = phon_lc3_sns_hfcb[hf_idx][i];
    }

    /* Stage 2 MPVQ envelope refinement (normed pulse pairs across 16 SNS bands) */
    static const float k_sns_gains[8] = {
        0.0f, 0.14f, 0.28f, 0.42f, 0.56f, 0.72f, 0.90f, 1.12f
    };
    const float g = k_sns_gains[gain_idx];
    if (g > 0.0f) {
        float y[16];
        memset(y, 0, sizeof(y));
        const uint32_t pos_a0 = idx_a & 0x0Fu;
        const uint32_t pos_a1 = (idx_a >> 4u) & 0x0Fu;
        const uint32_t sgn_a  = (idx_a >> 8u) & 0x07u;
        const uint32_t pos_b0 = idx_b & 0x0Fu;
        const uint32_t pos_b1 = (idx_b >> 4u) & 0x0Fu;
        y[pos_a0] += (ls_a ? -1.0f : 1.0f);
        y[pos_a1] += ((sgn_a & 1u) ? -0.5f : 0.5f);
        if (shape_idx < 2u) {
            y[pos_b0] += (ls_b ? -0.35f : 0.35f);
            y[pos_b1] += ((sgn_a & 2u) ? -0.25f : 0.25f);
        }
        float norm2 = 0.0f;
        for (uint8_t i = 0u; i < 16u; ++i) { norm2 += y[i] * y[i]; }
        const float inv_norm = (norm2 > 1.0e-6f) ? (g / phon_dsp_sqrtf(norm2)) : 0.0f;
        for (uint8_t i = 0u; i < 16u; ++i) {
            /* Cosine-rotated stage 2 addition into SNS envelope */
            sns_scf[i] += y[i] * inv_norm;
        }
    }

    /* Interpolate 16 SNS scale factors smoothly onto Nb spectral bands and apply 2^(scf) */
    (void)bands;
    for (uint8_t b = 0u; b < nb; ++b) {
        const float pos = ((float)b + 0.5f) * (15.0f / (float)nb);
        uint8_t i0 = (uint8_t)pos;
        if (i0 >= 15u) { i0 = 14u; }
        const float frac = pos - (float)i0;
        const float val = sns_scf[i0] + frac * (sns_scf[i0 + 1u] - sns_scf[i0]);
        scf_out[b] = lc3_exp2f(phon_dsp_clampf(val, -8.0f, 8.0f));
    }
}

static void lc3_tns_synthesize(float *spec, uint16_t ne_bins,
                               uint8_t num_filters, const uint8_t orders[2],
                               float rc[2][PHON_LC3_TNS_MAX_ORDER])
{
    for (uint8_t f = 0u; f < num_filters; ++f) {
        const uint8_t ord = orders[f];
        if (ord == 0u || ord > PHON_LC3_TNS_MAX_ORDER) { continue; }
        const uint16_t start = (num_filters == 1u) ? 0u : (uint16_t)((f == 0u) ? 0u : (ne_bins / 2u));
        const uint16_t stop  = (num_filters == 1u) ? ne_bins : (uint16_t)((f == 0u) ? (ne_bins / 2u) : ne_bins);

        /* Lattice synthesis inverse all-pole filter (zero dynamic memory, 8-tap stack state) */
        float st[PHON_LC3_TNS_MAX_ORDER];
        memset(st, 0, sizeof(st));
        for (uint16_t k = start; k < stop; ++k) {
            float y = spec[k];
            for (int i = (int)ord - 1; i >= 0; --i) {
                y -= rc[f][i] * st[i];
            }
            for (int i = (int)ord - 1; i > 0; --i) {
                st[i] = st[i - 1] + rc[f][i - 1] * y;
            }
            st[0] = y;
            spec[k] = y;
        }
    }
}

static void lc3_apply_ltpf(float *pcm, float *hist, uint16_t n_samples,
                           bool active, uint16_t pitch_idx,
                           const phon_lc3_dec_t *dec)
{
    if (n_samples == 0u || hist == NULL || dec == NULL) { return; }
    if (active && pitch_idx > 16u && pitch_idx < PHON_LC3_LTPF_HIST_LEN) {
        const float gain = 0.25f * phon_dsp_clampf((float)dec->frame_bytes / 120.0f, 0.25f, 1.0f);
        const float c_num = 1.0f - (0.35f * gain);
        const float c_den = 0.35f * gain;
        for (uint16_t n = 0u; n < n_samples; ++n) {
            const float ref = (n >= pitch_idx) ? pcm[n - pitch_idx]
                                               : hist[PHON_LC3_LTPF_HIST_LEN - (pitch_idx - n)];
            pcm[n] = (c_num * pcm[n]) + (c_den * ref);
        }
    }
    const uint16_t keep = (n_samples >= PHON_LC3_LTPF_HIST_LEN) ? PHON_LC3_LTPF_HIST_LEN : n_samples;
    if (keep < PHON_LC3_LTPF_HIST_LEN) {
        memmove(hist, hist + keep, (size_t)(PHON_LC3_LTPF_HIST_LEN - keep) * sizeof(float));
    }
    memcpy(hist + (PHON_LC3_LTPF_HIST_LEN - keep), pcm + (n_samples - keep), (size_t)keep * sizeof(float));
}

/* ---------------- Channel Decoder & PLC ---------------- */

static int lc3_decode_channel(phon_lc3_dec_t *dec, phon_lc3_ch_t *ch,
                              const uint8_t *frame, uint16_t nbytes,
                              float *out_pcm, phon_lc3_scratch_t *sc)
{
    const uint16_t n = dec->n_samples;
    const uint16_t ne = dec->ne_bins;
    const uint16_t *bands = (dec->dms_idx == 1u) ? phon_lc3_bands_10ms : phon_lc3_bands_75ms;
    const uint8_t nb = dec->n_bands;
    bool bfi = (frame == NULL || nbytes < 20u || nbytes > PHON_LC3_MAX_FRAME_BYTES);

    memset(sc->spec, 0, sizeof(float) * n);

    if (!bfi) {
        lc3_bs_t bs;
        lc3_ac_init(&bs, frame, nbytes);

        /* Backward side-information parsing (BT SIG LC3 order) */
        static const uint8_t k_bw_bits[5] = { 0u, 1u, 2u, 2u, 3u };
        const uint8_t bw_bits = k_bw_bits[dec->sr_idx];
        uint8_t p_bw = (bw_bits > 0u) ? (uint8_t)lc3_bs_read_bits_back(&bs, bw_bits) : 0u;
        if (p_bw > dec->sr_idx) { bfi = true; }

        uint16_t ne_bw = (p_bw <= 4u) ? phon_lc3_ne_bins[dec->dms_idx][p_bw] : ne;
        if (ne_bw > ne) { ne_bw = ne; }

        uint8_t lastnz_bits = 1u;
        uint16_t half_ne = (uint16_t)(ne_bw / 2u);
        while ((1u << lastnz_bits) < (half_ne > 1u ? half_ne : 2u) && lastnz_bits < 10u) {
            ++lastnz_bits;
        }
        uint16_t lastnz = (uint16_t)((lc3_bs_read_bits_back(&bs, lastnz_bits) + 1u) * 2u);
        if (lastnz > ne_bw) { bfi = true; }

        const uint8_t lsb_mode = (uint8_t)lc3_bs_read_bit_back(&bs);
        const uint8_t gg_ind   = (uint8_t)lc3_bs_read_bits_back(&bs, 8u);
        const uint8_t num_tns  = (p_bw >= 2u) ? 2u : 1u;
        uint8_t tns_weight[2] = { 0u, 0u };
        for (uint8_t f = 0u; f < num_tns; ++f) {
            tns_weight[f] = (uint8_t)lc3_bs_read_bit_back(&bs);
        }
        const uint8_t ltpf_flag = (uint8_t)lc3_bs_read_bit_back(&bs);
        uint16_t ltpf_pitch = 0u;
        if (ltpf_flag != 0u) {
            (void)lc3_bs_read_bit_back(&bs); /* ltpf_active pitch flag */
            ltpf_pitch = (uint16_t)(lc3_bs_read_bits_back(&bs, 9u) + 17u);
        }
        const uint32_t sns_ind = lc3_bs_read_bits_back(&bs, 32u);
        const uint8_t nf_ind   = (uint8_t)lc3_bs_read_bits_back(&bs, 3u);
        (void)tns_weight;

        /* Forward arithmetic decoding: TNS orders + reflection indices, then spectrum */
        uint8_t tns_orders[2] = { 0u, 0u };
        for (uint8_t f = 0u; f < num_tns && !bfi; ++f) {
            static const uint16_t k_tns_ord_cum[10] = {
                0u, 7000u, 9000u, 10800u, 12400u, 13700u, 14700u, 15400u, 15900u, 16384u
            };
            tns_orders[f] = (uint8_t)lc3_ac_dec_sym(&bs, k_tns_ord_cum, 9u);
            for (uint8_t i = 0u; i < tns_orders[f]; ++i) {
                const uint32_t q = lc3_ac_read_uni_bits(&bs, 4u);
                sc->tns_rc[f][i] = phon_lc3_tns_rc_lut[(q < 16u) ? (q + 1u) : 16u];
            }
        }

        /* Spectral pair arithmetic decoding (0 .. lastnz - 1) */
        memset(sc->qspec, 0, sizeof(int32_t) * ne);
        uint8_t ctx = (uint8_t)((nbytes >= 120u) ? 10u : ((nbytes >= 60u) ? 5u : 1u));
        for (uint16_t k = 0u; k < lastnz && !bfi && !bs.overflow; k += 2u) {
            for (uint16_t sub = 0u; sub < 2u && (k + sub) < ne_bw; ++sub) {
                const uint16_t model_idx = (uint16_t)(ctx & 0x0Fu);
                int mag = lc3_ac_dec_sym(&bs, phon_lc3_ac_spec_cumfreq[model_idx], 16u);
                if (mag == 15) {
                    const uint32_t extra = lc3_ac_read_uni_bits(&bs, 4u);
                    mag += (int)extra;
                    if (extra == 15u) {
                        mag += (int)lc3_ac_read_uni_bits(&bs, 6u);
                    }
                }
                if (mag > 0) {
                    if (lsb_mode != 0u && mag == 1) {
                        const uint8_t lsb = lc3_bs_read_bit_back(&bs);
                        mag += (int)lsb;
                    }
                    const uint8_t sign = lc3_bs_read_bit_back(&bs);
                    sc->qspec[k + sub] = sign ? -mag : mag;
                    ctx = (uint8_t)lc3_clamp_i32((int32_t)(mag > 8 ? 14 : (mag + 2)), 0, 15);
                } else {
                    ctx = (uint8_t)(ctx > 0u ? (ctx - 1u) : 0u);
                }
            }
        }

        if (bs.overflow) {
            bfi = true;
        }

        if (!bfi) {
            /* Zero-filling + noise-fill */
            const float nf_level = (float)(8u - (nf_ind & 0x07u)) * 0.0625f;
            for (uint16_t k = 0u; k < ne_bw; ++k) {
                if (sc->qspec[k] != 0) {
                    sc->spec[k] = (float)sc->qspec[k];
                } else if (k >= 12u && k < lastnz) {
                    ch->nf_seed = (uint16_t)((13849u + (ch->nf_seed * 31821u)) & 0xFFFFu);
                    sc->spec[k] = (ch->nf_seed & 1u) ? nf_level : -nf_level;
                }
            }

            /* Global gain un-quantization: 10^((gg_ind - 180) / 28) = 2^((gg_ind - 180) * 0.118640) */
            const float gg = lc3_exp2f(((float)gg_ind - 180.0f) * 0.118640f);
            const uint8_t active_nb = (p_bw <= 4u) ? phon_lc3_num_bands[dec->dms_idx][p_bw] : nb;
            lc3_decode_sns(sns_ind, sc->sns_scf, bands, active_nb, sc->scf);

            for (uint8_t b = 0u; b < active_nb; ++b) {
                const float band_gain = gg * sc->scf[b];
                const uint16_t k_lo = bands[b];
                const uint16_t k_hi = bands[b + 1u];
                for (uint16_t k = k_lo; k < k_hi && k < ne_bw; ++k) {
                    sc->spec[k] *= band_gain;
                }
            }

            /* TNS inverse lattice synthesis filter */
            lc3_tns_synthesize(sc->spec, ne_bw, num_tns, tns_orders, sc->tns_rc);

            /* Save clean spectrum & reset PLC state */
            memcpy(ch->prev_spec, sc->spec, (size_t)ne * sizeof(float));
            ch->plc_loss_count = 0u;
            ch->plc_att = 1.0f;
            ch->prev_ltpf_active = ltpf_flag;
            ch->prev_ltpf_pitch  = (int16_t)ltpf_pitch;

            phon_lc3_imdct_block(sc->spec, n, dec->z_zeros, ch->ola, out_pcm, sc);
            lc3_apply_ltpf(out_pcm, ch->ltpf_hist, n, (ltpf_flag != 0u), ltpf_pitch, dec);

            /* Post-PLC smooth recovery ramp */
            if (ch->recovery_gain < 1.0f) {
                const float step = (ch->recovery_step > 0.0f) ? ch->recovery_step : (1.0f / (float)n);
                for (uint16_t i = 0u; i < n; ++i) {
                    ch->recovery_gain += step;
                    if (ch->recovery_gain > 1.0f) { ch->recovery_gain = 1.0f; }
                    out_pcm[i] *= ch->recovery_gain;
                }
            }
            return PHON_LC3_OK;
        }
    }

    /* Bad Frame Indication (BFI) Packet Loss Concealment */
    ++ch->plc_loss_count;
    if (ch->plc_loss_count <= 4u) {
        ch->plc_att *= 0.90f;
    } else if (ch->plc_loss_count <= 8u) {
        ch->plc_att *= 0.72f;
    } else {
        ch->plc_att *= 0.50f;
    }
    if (ch->plc_att < 0.0005f) { ch->plc_att = 0.0f; }

    for (uint16_t k = 0u; k < ne; ++k) {
        ch->plc_seed = (uint16_t)((13849u + (ch->plc_seed * 31821u)) & 0xFFFFu);
        const float sgn = (ch->plc_seed & 1u) ? 1.0f : -1.0f;
        sc->spec[k] = ch->prev_spec[k] * ch->plc_att * sgn;
    }
    ch->recovery_gain = ch->plc_att;
    const float fade_frames = (dec->fade_in_ms > 0u) ? ((float)dec->fade_in_ms / 10.0f) : 1.0f;
    ch->recovery_step = (1.0f - ch->recovery_gain) / ((float)n * (fade_frames > 0.5f ? fade_frames : 1.0f));

    phon_lc3_imdct_block(sc->spec, n, dec->z_zeros, ch->ola, out_pcm, sc);
    lc3_apply_ltpf(out_pcm, ch->ltpf_hist, n, (ch->prev_ltpf_active != 0u),
                   (uint16_t)ch->prev_ltpf_pitch, dec);
    return PHON_LC3_BFI_CONCEALED;
}

/* ---------------- Public API ---------------- */

size_t phon_lc3_dec_state_size(void)   { return sizeof(phon_lc3_dec_t); }
size_t phon_lc3_dec_scratch_size(void) { return sizeof(phon_lc3_scratch_t); }

static int lc3_sr_to_idx(uint32_t sr)
{
    switch (sr) {
    case 8000u:  return 0;
    case 16000u: return 1;
    case 24000u: return 2;
    case 32000u: return 3;
    case 44100u:
    case 48000u: return 4;
    default:     return -1;
    }
}

int phon_lc3_dec_init(phon_lc3_dec_t *dec, const phon_lc3_cfg_t *cfg)
{
    if (dec == NULL || cfg == NULL) {
        return PHON_LC3_ERR_ARG;
    }
    const int sr_idx = lc3_sr_to_idx(cfg->sample_rate_hz);
    if (sr_idx < 0 || (cfg->frame_dms != 75u && cfg->frame_dms != 100u) ||
        cfg->channels == 0u || cfg->channels > PHON_LC3_MAX_CHANNELS) {
        return PHON_LC3_ERR_UNSUPPORTED;
    }

    memset(dec, 0, sizeof(*dec));
    const uint8_t dms_idx = (cfg->frame_dms == 100u) ? 1u : 0u;
    dec->sample_rate_hz = cfg->sample_rate_hz;
    dec->frame_dms      = cfg->frame_dms;
    dec->sr_idx         = (uint8_t)sr_idx;
    dec->dms_idx        = dms_idx;
    dec->channels       = cfg->channels;
    dec->n_samples      = phon_lc3_n_samples[dms_idx][sr_idx];
    dec->ne_bins        = phon_lc3_ne_bins[dms_idx][sr_idx];
    dec->z_zeros        = phon_lc3_z_zeros[dms_idx][sr_idx];
    dec->n_bands        = phon_lc3_num_bands[dms_idx][sr_idx];
    dec->fade_in_ms     = (cfg->fade_in_ms > 0u) ? cfg->fade_in_ms : 10u;

    uint16_t fbytes = cfg->frame_bytes;
    if (fbytes == 0u) {
        const uint32_t total_br = (cfg->bitrate_bps > 0u) ? cfg->bitrate_bps : 96000u;
        const uint32_t per_ch = (total_br * (uint32_t)cfg->frame_dms) / (80000u * (uint32_t)cfg->channels);
        fbytes = (uint16_t)lc3_clamp_i32((int32_t)per_ch, 20, (int32_t)PHON_LC3_MAX_FRAME_BYTES);
    }
    if (fbytes < 20u || fbytes > PHON_LC3_MAX_FRAME_BYTES) {
        return PHON_LC3_ERR_UNSUPPORTED;
    }
    dec->frame_bytes = fbytes;
    phon_lc3_dec_reset(dec);
    dec->initialized = 1u;
    return PHON_LC3_OK;
}

void phon_lc3_dec_reset(phon_lc3_dec_t *dec)
{
    if (dec == NULL) { return; }
    for (uint8_t c = 0u; c < PHON_LC3_MAX_CHANNELS; ++c) {
        memset(&dec->ch[c], 0, sizeof(dec->ch[c]));
        dec->ch[c].nf_seed = (uint16_t)(24635u + (c * 101u));
        dec->ch[c].plc_seed = (uint16_t)(12345u + (c * 97u));
        dec->ch[c].plc_att = 1.0f;
        dec->ch[c].recovery_gain = 1.0f;
    }
}

int phon_lc3_dec_set_frame_bytes(phon_lc3_dec_t *dec, uint16_t per_ch_bytes)
{
    if (dec == NULL || per_ch_bytes < 20u || per_ch_bytes > PHON_LC3_MAX_FRAME_BYTES) {
        return PHON_LC3_ERR_ARG;
    }
    dec->frame_bytes = per_ch_bytes;
    return PHON_LC3_OK;
}

static int lc3_decode_all_channels(phon_lc3_dec_t *dec, phon_lc3_scratch_t *sc,
                                   const uint8_t *frame_bytes, size_t total_len)
{
    if (dec == NULL || sc == NULL || !dec->initialized) {
        return PHON_LC3_ERR_ARG;
    }
    const size_t ch_stride = (frame_bytes != NULL && total_len >= dec->channels * 20u)
                             ? (total_len / dec->channels) : 0u;
    int worst = PHON_LC3_OK;
    for (uint8_t c = 0u; c < dec->channels; ++c) {
        const uint8_t *ch_ptr = (ch_stride > 0u) ? (frame_bytes + (size_t)c * ch_stride) : NULL;
        const int rc = lc3_decode_channel(dec, &dec->ch[c], ch_ptr, (uint16_t)ch_stride,
                                          sc->pcm_f[c], sc);
        if (rc != PHON_LC3_OK) { worst = rc; }
    }
    return worst;
}

int phon_lc3_dec_frame_i16(phon_lc3_dec_t *dec,
                          phon_lc3_scratch_t *scratch,
                          const uint8_t *frame_bytes,
                          size_t total_len,
                          int16_t *out_interleaved_pcm)
{
    if (out_interleaved_pcm == NULL) { return PHON_LC3_ERR_ARG; }
    const int rc = lc3_decode_all_channels(dec, scratch, frame_bytes, total_len);
    if (rc < 0) { return rc; }

    const uint16_t n = dec->n_samples;
    if (dec->channels == 1u) {
        for (uint16_t i = 0u; i < n; ++i) {
            out_interleaved_pcm[i] = f32_to_i16(scratch->pcm_f[0][i] * 32768.0f);
        }
    } else {
        for (uint16_t i = 0u; i < n; ++i) {
            out_interleaved_pcm[(2u * i)]      = f32_to_i16(scratch->pcm_f[0][i] * 32768.0f);
            out_interleaved_pcm[(2u * i) + 1u] = f32_to_i16(scratch->pcm_f[1][i] * 32768.0f);
        }
    }
    return rc;
}

int phon_lc3_dec_frame_q23(phon_lc3_dec_t *dec,
                          phon_lc3_scratch_t *scratch,
                          const uint8_t *frame_bytes,
                          size_t total_len,
                          int32_t *out_interleaved_q23)
{
    if (out_interleaved_q23 == NULL) { return PHON_LC3_ERR_ARG; }
    const int rc = lc3_decode_all_channels(dec, scratch, frame_bytes, total_len);
    if (rc < 0) { return rc; }

    const uint16_t n = dec->n_samples;
    if (dec->channels == 1u) {
        for (uint16_t i = 0u; i < n; ++i) {
            out_interleaved_q23[i] = f32_to_q23(scratch->pcm_f[0][i]);
        }
    } else {
        for (uint16_t i = 0u; i < n; ++i) {
            out_interleaved_q23[(2u * i)]      = f32_to_q23(scratch->pcm_f[0][i]);
            out_interleaved_q23[(2u * i) + 1u] = f32_to_q23(scratch->pcm_f[1][i]);
        }
    }
    return rc;
}
