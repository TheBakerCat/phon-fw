/*
 * dsp/src/lc3_common.c
 *
 * Shared Bluetooth SIG LC3 v1.0 DSP primitives:
 *   - Frame parameter resolution, gg_off, rateFlag, modeFlag, TNS bands
 *   - Mixed-radix {2, 3, 4, 5} Stockham FFT + orthonormal Type-IV DCT
 *   - Asymmetric low-delay MDCT analysis & IMDCT synthesis + Z-offset OLA
 *   - 16-point orthogonalized DCT-II / IDCT-II, MPVQ index/de-index, SNS interpolation
 *
 * Zero heap allocation, zero soft-double, per-function stack <= 512 B.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "lc3_internal.h"
#include "dsp_math.h"

#include <string.h>

/* ---------------- Pure float math helpers (zero soft-double) ---------------- */

static inline int32_t lc3_clamp_i32(int32_t x, int32_t lo, int32_t hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

float phon_lc3_exp2f(float x)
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

float phon_lc3_pow10f(float x)
{
    return phon_lc3_exp2f(x * 3.32192809f);
}

float phon_lc3_log2f(float x)
{
    if (x <= 1e-30f) {
        return -100.0f;
    }
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    int32_t exp_i = (int32_t)((bits >> 23u) & 0xffu) - 127;
    uint32_t mbits = (bits & 0x007fffffu) | 0x3f800000u; /* mantissa in [1, 2) */
    float m = 1.0f;
    memcpy(&m, &mbits, sizeof(m));
    if (m > 1.41421356f) {
        m *= 0.5f;
        exp_i += 1;
    }
    /* Atanh series: ln(m) = 2*(u + u^3/3 + u^5/5 + u^7/7), u = (m-1)/(m+1), |u| <= 0.1716 */
    const float u  = (m - 1.0f) * phon_dsp_rcpf_pos(m + 1.0f);
    const float u2 = u * u;
    const float ln_m = 2.0f * u * (1.0f + u2 * (0.33333334f + u2 * (0.20000000f + u2 * 0.14285715f)));
    return (float)exp_i + (ln_m * 1.44269504f);
}

float phon_lc3_log10f(float x)
{
    return phon_lc3_log2f(x) * 0.301029996f;
}

uint32_t phon_lc3_floor_log2_u32(uint32_t x)
{
    if (x <= 1u) {
        return 0u;
    }
#if defined(__GNUC__) || defined(__clang__)
    return 31u - (uint32_t)__builtin_clz(x);
#else
    uint32_t r = 0u;
    while (x > 1u) {
        x >>= 1u;
        ++r;
    }
    return r;
#endif
}

/* ---------------- Parameter & Bit-Budget Helpers ---------------- */

int phon_lc3_resolve_params(const phon_lc3_cfg_t *cfg,
                            uint8_t *out_sr_idx, uint8_t *out_dms_idx,
                            uint16_t *out_n, uint16_t *out_ne,
                            uint16_t *out_z, uint16_t *out_nb,
                            uint16_t *out_fbytes)
{
    if (cfg == NULL || cfg->channels == 0u || cfg->channels > PHON_LC3_MAX_CHANNELS) {
        return PHON_LC3_ERR_ARG;
    }

    uint8_t sr_idx = 0u;
    switch (cfg->sample_rate_hz) {
    case 8000u:  sr_idx = 0u; break;
    case 16000u: sr_idx = 1u; break;
    case 24000u: sr_idx = 2u; break;
    case 32000u: sr_idx = 3u; break;
    case 44100u:
    case 48000u: sr_idx = 4u; break;
    default: return PHON_LC3_ERR_UNSUPPORTED;
    }

    uint8_t dms_idx = 1u;
    if (cfg->frame_dms == 75u) {
        dms_idx = 0u;
    } else if (cfg->frame_dms == 100u) {
        dms_idx = 1u;
    } else {
        return PHON_LC3_ERR_UNSUPPORTED;
    }

    uint16_t fbytes = cfg->frame_bytes;
    if (fbytes == 0u && cfg->bitrate_bps > 0u) {
        const uint32_t per_ch_bps = cfg->bitrate_bps / (uint32_t)cfg->channels;
        uint32_t calc = (per_ch_bps * (uint32_t)cfg->frame_dms) / 80000u;
        if (calc < 20u) { calc = 20u; }
        if (calc > PHON_LC3_MAX_FRAME_BYTES) { calc = PHON_LC3_MAX_FRAME_BYTES; }
        fbytes = (uint16_t)calc;
    }
    if (fbytes < 20u || fbytes > PHON_LC3_MAX_FRAME_BYTES) {
        return PHON_LC3_ERR_ARG;
    }

    *out_sr_idx  = sr_idx;
    *out_dms_idx = dms_idx;
    *out_n       = phon_lc3_n_samples[dms_idx][sr_idx];
    *out_ne      = phon_lc3_ne_bins[dms_idx][sr_idx];
    *out_z       = phon_lc3_z_zeros[dms_idx][sr_idx];
    *out_nb      = phon_lc3_num_bands[dms_idx][sr_idx];
    *out_fbytes  = fbytes;
    return PHON_LC3_OK;
}

int32_t phon_lc3_gg_off(uint32_t nbits, uint8_t sr_idx)
{
    const uint32_t fs_k = (uint32_t)sr_idx + 1u; /* 1..5 */
    uint32_t term = nbits / (10u * fs_k);
    if (term > 115u) {
        term = 115u;
    }
    return -(int32_t)term - 105 - (5 * (int32_t)fs_k);
}

uint32_t phon_lc3_rate_flag(uint32_t nbits, uint8_t sr_idx)
{
    return (nbits > (160u + ((uint32_t)sr_idx * 160u))) ? 512u : 0u;
}

uint8_t phon_lc3_mode_flag(uint32_t nbits, uint8_t sr_idx)
{
    return (nbits >= (480u + ((uint32_t)sr_idx * 160u))) ? 1u : 0u;
}

uint8_t phon_lc3_tns_lpc_weighting(uint32_t nbits, uint8_t dms_idx)
{
    const uint32_t thresh = (dms_idx == 0u) ? 360u : 480u;
    return (nbits < thresh) ? 1u : 0u;
}

uint16_t phon_lc3_bw_stop_bin(uint8_t dms_idx, uint8_t p_bw)
{
    const uint16_t step = (dms_idx == 0u) ? 60u : 80u;
    return (uint16_t)(((uint16_t)p_bw + 1u) * step);
}

void phon_lc3_tns_bands(uint8_t dms_idx, uint8_t p_bw,
                        uint8_t *num_filters,
                        uint16_t start_freq[2], uint16_t stop_freq[2])
{
    const uint16_t s0 = (dms_idx == 0u) ? 9u : 12u;
    const uint16_t bw_stop = phon_lc3_bw_stop_bin(dms_idx, p_bw);
    if (p_bw < 3u) {
        *num_filters = 1u;
        start_freq[0] = s0;
        stop_freq[0]  = bw_stop;
        start_freq[1] = 0u;
        stop_freq[1]  = 0u;
    } else {
        const uint16_t mid = (uint16_t)(bw_stop >> 1u);
        *num_filters = 2u;
        start_freq[0] = s0;
        stop_freq[0]  = mid;
        start_freq[1] = mid;
        stop_freq[1]  = bw_stop;
    }
}

void phon_lc3_tns_subbands(uint8_t dms_idx, uint8_t p_bw, uint8_t f,
                           uint16_t sub_start[3], uint16_t sub_stop[3])
{
    static const uint16_t sb_10[5][2][4] = {
        { { 12u, 34u,  57u,  80u }, {   0u,   0u,   0u,   0u } }, /* NB */
        { { 12u, 61u, 110u, 160u }, {   0u,   0u,   0u,   0u } }, /* WB */
        { { 12u, 88u, 164u, 240u }, {   0u,   0u,   0u,   0u } }, /* SSWB */
        { { 12u, 61u, 110u, 160u }, { 160u, 213u, 266u, 320u } }, /* SWB */
        { { 12u, 74u, 137u, 200u }, { 200u, 266u, 333u, 400u } }, /* FB */
    };
    static const uint16_t sb_75[5][2][4] = {
        { {  9u, 26u,  43u,  60u }, {   0u,   0u,   0u,   0u } }, /* NB */
        { {  9u, 46u,  83u, 120u }, {   0u,   0u,   0u,   0u } }, /* WB */
        { {  9u, 66u, 123u, 180u }, {   0u,   0u,   0u,   0u } }, /* SSWB */
        { {  9u, 46u,  82u, 120u }, { 120u, 159u, 200u, 240u } }, /* SWB */
        { {  9u, 56u, 103u, 150u }, { 150u, 200u, 250u, 300u } }, /* FB */
    };
    const uint8_t bw = (p_bw < 5u) ? p_bw : 4u;
    const uint8_t fi = (f < 2u) ? f : 0u;
    const uint16_t *pts = (dms_idx == 0u) ? sb_75[bw][fi] : sb_10[bw][fi];
    for (uint8_t i = 0u; i < 3u; ++i) {
        sub_start[i] = pts[i];
        sub_stop[i]  = pts[i + 1u];
    }
}

/* ---------------- Mixed-Radix Stockham Complex FFT + Orthonormal DCT-IV ---------------- */

/* Computes F[k] = sum_{n=0}^{M-1} (re[n] + i*im[n]) * exp(+i * 2*pi*n*k / M) */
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

    const float sin60  =  0.86602540f;
    const float cos72  =  0.30901699f;
    const float sin72  =  0.95105652f;
    const float cos144 = -0.80901699f;
    const float sin144 =  0.58778525f;

    uint16_t sub_size = 1u;
    for (uint16_t s = 0u; s < nr; ++s) {
        const uint16_t r = radices[s];
        const uint16_t stride = (uint16_t)(m / (r * sub_size));
        const uint16_t period = (uint16_t)(r * sub_size);
        const float angle_step = (2.0f * PHON_DSP_PI_F) * phon_dsp_rcpf_pos((float)period);
        float sd = 0.0f, cd = 1.0f;
        if (sub_size > 1u) {
            phon_dsp_sin_cosf(angle_step, &sd, &cd);
        }
        float s1 = 0.0f, c1 = 1.0f;

        for (uint16_t k = 0u; k < sub_size; ++k) {
            float s2 = 0.0f, c2 = 1.0f;
            float s3 = 0.0f, c3 = 1.0f;
            float s4 = 0.0f, c4 = 1.0f;
            if (k != 0u) {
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
                const uint16_t base_in  = (uint16_t)(p * sub_size + k);
                const uint16_t step_in  = (uint16_t)(stride * sub_size);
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
                } else {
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
            if ((uint16_t)(k + 1u) < sub_size) {
                const float nc = (c1 * cd) - (s1 * sd);
                const float ns = (s1 * cd) + (c1 * sd);
                c1 = nc;
                s1 = ns;
                if ((k & 31u) == 31u) {
                    const float renorm = 0.5f * (3.0f - ((c1 * c1) + (s1 * s1)));
                    c1 *= renorm;
                    s1 *= renorm;
                }
            }
        }
        sub_size = period;
        float *srp = in_r; in_r = out_r; out_r = srp;
        float *sip = in_i; in_i = out_i; out_i = sip;
    }

    if (in_r != re) {
        memcpy(re, in_r, (size_t)m * sizeof(float));
        memcpy(im, in_i, (size_t)m * sizeof(float));
    }
}

/* Orthonormal Type-IV DCT of length N (even):
 *   out[k] = sqrt(2/N) * sum_{m=0}^{N-1} in[m] * cos(pi/N * (m + 0.5) * (k + 0.5))
 * Uses half-length M = N/2 complex FFT with pre/post twiddle. */
static void lc3_dct4_ortho(const float *in, float *out, uint16_t n, phon_lc3_scratch_t *sc)
{
    const uint16_t m = (uint16_t)(n >> 1u);
    const float inv_n = phon_dsp_rcpf_pos((float)n);
    const float step  = PHON_DSP_PI_F * inv_n;
    const float base  = (0.125f * PHON_DSP_PI_F) * inv_n;
    const float norm  = phon_dsp_sqrtf(2.0f * inv_n);

    float sd = 0.0f, cd = 1.0f;
    float s0 = 0.0f, c0 = 1.0f;
    phon_dsp_sin_cosf(step, &sd, &cd);
    phon_dsp_sin_cosf(base, &s0, &c0);

    /* Split angle: pi/N * (2r + 0.5) * (2k + 0.5) = 2pi/M*r*k + pi/N*(r + 0.125) + pi/N*(k + 0.125) */
    float sr = s0, cr = c0;
    for (uint16_t r = 0u; r < m; ++r) {
        const float a = in[2u * r];
        const float b = -in[(uint16_t)(n - 1u - (2u * r))];
        sc->u_work.fft.re[r] = (a * cr) - (b * sr);
        sc->u_work.fft.im[r] = (a * sr) + (b * cr);
        const float nc = (cr * cd) - (sr * sd);
        const float ns = (sr * cd) + (cr * sd);
        cr = nc;
        sr = ns;
        if ((r & 31u) == 31u) {
            const float renorm = 0.5f * (3.0f - ((cr * cr) + (sr * sr)));
            cr *= renorm;
            sr *= renorm;
        }
    }

    lc3_complex_ifft_unscaled(sc->u_work.fft.re, sc->u_work.fft.im,
                              sc->u_work.fft.tmp_re, sc->u_work.fft.tmp_im, m);

    float sk = s0, ck = c0;
    for (uint16_t k = 0u; k < m; ++k) {
        const float zr = sc->u_work.fft.re[k];
        const float zi = sc->u_work.fft.im[k];
        out[2u * k] = norm * ((zr * ck) - (zi * sk));
        out[(uint16_t)(n - 1u - (2u * k))] = norm * ((zr * sk) + (zi * ck));
        const float nc = (ck * cd) - (sk * sd);
        const float ns = (sk * cd) + (ck * sd);
        ck = nc;
        sk = ns;
        if ((k & 31u) == 31u) {
            const float renorm = 0.5f * (3.0f - ((ck * ck) + (sk * sk)));
            ck *= renorm;
            sk *= renorm;
        }
    }
}

/* ---------------- Asymmetric Low-Delay MDCT & IMDCT ---------------- */

void phon_lc3_mdct_block(const float *in_pcm, uint8_t dms_idx, uint8_t sr_idx,
                         float *ola_state, float *out_spec, phon_lc3_scratch_t *sc)
{
    const uint16_t n = phon_lc3_n_samples[dms_idx][sr_idx];
    const uint16_t z = phon_lc3_z_zeros[dms_idx][sr_idx];
    const uint16_t nz = (uint16_t)(n - z);
    const uint16_t two_n = (uint16_t)(2u * n);
    const uint16_t h = (uint16_t)(n >> 1u);
    const int16_t *win_q14 = phon_lc3_mdct_win_q14[dms_idx][sr_idx];
    const float q14_inv = 1.0f / 16384.0f;

    float *tmp = sc->u_work.td_buf;
    memcpy(tmp, ola_state, (size_t)nz * sizeof(float));
    memcpy(tmp + nz, in_pcm, (size_t)n * sizeof(float));
    memset(tmp + two_n - z, 0, (size_t)z * sizeof(float));

    /* Update analysis delay buffer with tail [N .. 2N-Z-1] before windowing */
    memcpy(ola_state, tmp + n, (size_t)nz * sizeof(float));

    const uint16_t active = (uint16_t)(two_n - z);
    for (uint16_t i = 0u; i < active; ++i) {
        tmp[i] *= (float)win_q14[i] * q14_inv;
    }

    /* Fold directly into out_spec (alias-safe even when out_spec == in_pcm) */
    for (uint16_t i = 0u; i < h; ++i) {
        out_spec[i]     = -tmp[(uint16_t)(3u * h - 1u - i)] - tmp[(uint16_t)(3u * h + i)];
        out_spec[h + i] =  tmp[i] - tmp[(uint16_t)(2u * h - 1u - i)];
    }

    lc3_dct4_ortho(out_spec, out_spec, n, sc);
}

void phon_lc3_imdct_block(const float *spec, uint8_t dms_idx, uint8_t sr_idx,
                          float *ola_state, float *out_pcm, phon_lc3_scratch_t *sc)
{
    const uint16_t n = phon_lc3_n_samples[dms_idx][sr_idx];
    const uint16_t z = phon_lc3_z_zeros[dms_idx][sr_idx];
    const uint16_t nz = (uint16_t)(n - z);
    const uint16_t two_n = (uint16_t)(2u * n);
    const uint16_t h = (uint16_t)(n >> 1u);
    const int16_t *win_q14 = phon_lc3_mdct_win_q14[dms_idx][sr_idx];
    const float q14_inv = 1.0f / 16384.0f;

    /* DCT-IV directly into out_pcm (uses u_work.fft, does not touch out_pcm until end) */
    lc3_dct4_ortho(spec, out_pcm, n, sc);

    /* Unfold out_pcm -> u_work.td_buf[0..2N-1] with flipped analysis window w[2N - 1 - i] */
    float *ov = sc->u_work.td_buf;
    const uint16_t active = (uint16_t)(two_n - z);

    for (uint16_t i = 0u; i < h; ++i) {
        const float a = out_pcm[h + i];
        const float b = out_pcm[i];
        const uint16_t i0 = i;
        const uint16_t i1 = (uint16_t)(2u * h - 1u - i);
        const uint16_t i2 = (uint16_t)(3u * h - 1u - i);
        const uint16_t i3 = (uint16_t)(3u * h + i);

        const uint16_t w0 = (uint16_t)(two_n - 1u - i0);
        const uint16_t w1 = (uint16_t)(two_n - 1u - i1);
        const uint16_t w2 = (uint16_t)(two_n - 1u - i2);
        const uint16_t w3 = (uint16_t)(two_n - 1u - i3);

        ov[i0] = (w0 < active) ? ( a * (float)win_q14[w0] * q14_inv) : 0.0f;
        ov[i1] = (w1 < active) ? (-a * (float)win_q14[w1] * q14_inv) : 0.0f;
        ov[i2] = (w2 < active) ? (-b * (float)win_q14[w2] * q14_inv) : 0.0f;
        ov[i3] = (w3 < active) ? (-b * (float)win_q14[w3] * q14_inv) : 0.0f;
    }

    for (uint16_t i = 0u; i < nz; ++i) {
        out_pcm[i] = ola_state[i] + ov[z + i];
    }
    for (uint16_t i = 0u; i < z; ++i) {
        out_pcm[nz + i] = ov[n + i];
    }
    memcpy(ola_state, ov + n + z, (size_t)nz * sizeof(float));
}

/* ---------------- 16-Point Orthogonalized DCT-II / IDCT-II ---------------- */

static inline float lc3_cos32_lut(uint32_t m)
{
    static const float k_cos32[17] = {
        1.00000000f, 0.99518473f, 0.98078528f, 0.95694034f,
        0.92387953f, 0.88192126f, 0.83146961f, 0.77301045f,
        0.70710678f, 0.63439328f, 0.55557023f, 0.47139674f,
        0.38268343f, 0.29028468f, 0.19509032f, 0.09801714f,
        0.00000000f
    };
    m &= 63u;
    if (m <= 16u) { return  k_cos32[m]; }
    if (m <= 32u) { return -k_cos32[32u - m]; }
    if (m <= 48u) { return -k_cos32[m - 32u]; }
    return k_cos32[64u - m];
}

void phon_lc3_dct16_fwd(const float in[16], float out[16])
{
    const float c0 = 0.25f;
    const float ck = 0.35355339f; /* sqrt(2)/4 */
    for (uint8_t k = 0u; k < 16u; ++k) {
        float acc = 0.0f;
        const float scale = (k == 0u) ? c0 : ck;
        for (uint8_t n = 0u; n < 16u; ++n) {
            acc += in[n] * lc3_cos32_lut(((2u * (uint32_t)n) + 1u) * (uint32_t)k);
        }
        out[k] = scale * acc;
    }
}

void phon_lc3_dct16_inv(const float in[16], float out[16])
{
    const float c0 = 0.25f;
    const float ck = 0.35355339f; /* sqrt(2)/4 */
    for (uint8_t n = 0u; n < 16u; ++n) {
        float acc = c0 * in[0];
        const uint32_t base = (2u * (uint32_t)n) + 1u;
        for (uint8_t k = 1u; k < 16u; ++k) {
            acc += ck * in[k] * lc3_cos32_lut(base * (uint32_t)k);
        }
        out[n] = acc;
    }
}

/* ---------------- MPVQ Combinatorial Indexing / De-Indexing ---------------- */

void phon_lc3_mpvq_deindex(uint8_t dim, uint8_t k_pulses, uint8_t ls_ind,
                           uint32_t idx, int16_t *out_vec)
{
    memset(out_vec, 0, (size_t)dim * sizeof(int16_t));
    int16_t leading_sign = (ls_ind != 0u) ? -1 : 1;
    uint8_t k_rem = k_pulses;

    for (uint8_t pos = 0u; pos < dim; ++pos) {
        const uint32_t *row = phon_lc3_mpvq_offsets[(uint8_t)(dim - 1u - pos)];
        if (idx == 0u) {
            out_vec[pos] = (leading_sign < 0) ? (int16_t)(-(int16_t)k_rem) : (int16_t)k_rem;
            break;
        }
        uint8_t k_acc = k_rem;
        while (k_acc > 0u && idx < row[k_acc]) {
            --k_acc;
        }
        idx -= row[k_acc];
        const uint8_t k_delta = (uint8_t)(k_rem - k_acc);
        if (k_delta != 0u) {
            out_vec[pos] = (leading_sign < 0) ? (int16_t)(-(int16_t)k_delta) : (int16_t)k_delta;
            leading_sign = ((idx & 1u) != 0u) ? -1 : 1;
            idx >>= 1u;
            k_rem = k_acc;
        }
    }
}

uint32_t phon_lc3_mpvq_index(const int16_t *vec, uint8_t dim, uint8_t *out_ls_ind)
{
    uint32_t next_sign = 0x80000000u;
    uint32_t index = 0u;
    uint8_t k_acc = 0u;
    uint8_t n = 0u;
    uint32_t tmp_h = phon_lc3_mpvq_offsets[0][0];

    for (int pos = (int)dim - 1; pos >= 0; --pos) {
        const int16_t v = vec[pos];
        if ((next_sign & 0x80000000u) == 0u && v != 0) {
            index = (index << 1u) + next_sign;
        }
        if (v < 0) {
            next_sign = 1u;
        } else if (v > 0) {
            next_sign = 0u;
        }
        index += tmp_h;
        k_acc = (uint8_t)(k_acc + (uint8_t)((v < 0) ? -v : v));
        if (pos != 0) {
            ++n;
        }
        tmp_h = phon_lc3_mpvq_offsets[n][k_acc];
    }

    *out_ls_ind = (uint8_t)(next_sign & 1u);
    return index;
}

/* ---------------- SNS Reconstruction & Interpolation ---------------- */

void phon_lc3_sns_reconstruct_16(uint8_t ind_lf, uint8_t ind_hf,
                                 uint8_t shape_j, uint8_t gain_i,
                                 uint8_t ls_a, uint32_t idx_a,
                                 uint8_t ls_b, int32_t idx_b,
                                 float out_scf16[16])
{
    int16_t y[16];
    memset(y, 0, sizeof(y));

    if (shape_j == PHON_LC3_SNS_SUBMODE_REG) {
        phon_lc3_mpvq_deindex(10u, 10u, ls_a, idx_a, y);
        phon_lc3_mpvq_deindex(6u, 1u, ls_b, (uint32_t)idx_b, y + 10);
    } else if (shape_j == PHON_LC3_SNS_SUBMODE_REG_LF) {
        phon_lc3_mpvq_deindex(10u, 10u, ls_a, idx_a, y);
    } else if (shape_j == PHON_LC3_SNS_SUBMODE_OUT_NEAR) {
        phon_lc3_mpvq_deindex(16u, 8u, ls_a, idx_a, y);
    } else {
        phon_lc3_mpvq_deindex(16u, 6u, ls_a, idx_a, y);
    }

    float energy = 0.0f;
    for (uint8_t i = 0u; i < 16u; ++i) {
        const float yf = (float)y[i];
        energy += yf * yf;
    }
    const float inv_norm = (energy > 0.0f) ? phon_dsp_rsqrtf_pos(energy) : 0.0f;

    float xq[16];
    for (uint8_t i = 0u; i < 16u; ++i) {
        xq[i] = (float)y[i] * inv_norm;
    }

    float rot[16];
    phon_lc3_dct16_inv(xq, rot);

    const float g = phon_lc3_sns_gains[shape_j & 3u][gain_i & 7u];
    const float *lf = phon_lc3_sns_lfcb[ind_lf & 31u];
    const float *hf = phon_lc3_sns_hfcb[ind_hf & 31u];
    for (uint8_t i = 0u; i < 8u; ++i) {
        out_scf16[i]      = lf[i] + (g * rot[i]);
        out_scf16[8u + i] = hf[i] + (g * rot[8u + i]);
    }
}

void phon_lc3_sns_interpolate_scf(const float scf16[16], uint16_t n_bands,
                                  bool invert, float *out_lin_scf)
{
    float g_int[64];
    g_int[0] = scf16[0];
    g_int[1] = scf16[0];
    for (uint8_t n = 0u; n < 15u; ++n) {
        const float a = scf16[n];
        const float d = (scf16[n + 1u] - a) * 0.125f;
        g_int[(4u * n) + 2u] = a + d;
        g_int[(4u * n) + 3u] = a + (3.0f * d);
        g_int[(4u * n) + 4u] = a + (5.0f * d);
        g_int[(4u * n) + 5u] = a + (7.0f * d);
    }
    const float d_end = (scf16[15] - scf16[14]) * 0.125f;
    g_int[62] = scf16[15] + d_end;
    g_int[63] = scf16[15] + (3.0f * d_end);

    if (n_bands < 64u) {
        const uint16_t d = (uint16_t)(64u - n_bands); /* 4 for 7.5 ms 8 kHz */
        float head[8];
        for (uint16_t i = 0u; i < d && i < 8u; ++i) {
            head[i] = 0.5f * (g_int[2u * i] + g_int[(2u * i) + 1u]);
        }
        for (uint16_t n = (uint16_t)(2u * d); n < 64u; ++n) {
            g_int[n - d] = g_int[n];
        }
        for (uint16_t i = 0u; i < d && i < 8u; ++i) {
            g_int[i] = head[i];
        }
    }

    for (uint16_t b = 0u; b < n_bands; ++b) {
        const float expo = invert ? -g_int[b] : g_int[b];
        out_lin_scf[b] = phon_lc3_exp2f(expo);
    }
}
