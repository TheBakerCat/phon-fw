#ifndef PHON_DSP_MATH_H
#define PHON_DSP_MATH_H

/*
 * Freestanding Pure C11 IEEE-754 Math Primitives (Zero <math.h> / Zero libm)
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define PHON_DSP_PI_D            3.14159265358979323846
#define PHON_DSP_PI_F            3.14159265358979323846f
#define PHON_DSP_TWO_OVER_PI_D   0.63661977236758134308
#define PHON_DSP_HALF_PI_HI_D    1.57079632679489655800
#define PHON_DSP_HALF_PI_LO_D    6.12323399573676603587e-17
#define PHON_DSP_LN2_D           0.69314718055994530942
#define PHON_DSP_INV_LN2_D       1.44269504088896340736
#define PHON_DSP_LN10_D          2.30258509299404568402

#if defined(__GNUC__) || defined(__clang__)
#define PHON_DSP_ALWAYS_INLINE static inline __attribute__((always_inline))
#else
#define PHON_DSP_ALWAYS_INLINE static inline
#endif

PHON_DSP_ALWAYS_INLINE float phon_dsp_fabsf(float x)
{
    return (x < 0.0f) ? -x : x;
}

PHON_DSP_ALWAYS_INLINE float phon_dsp_fmaxf(float a, float b)
{
    return (a > b) ? a : b;
}

PHON_DSP_ALWAYS_INLINE float phon_dsp_fminf(float a, float b)
{
    return (a < b) ? a : b;
}

PHON_DSP_ALWAYS_INLINE float phon_dsp_flush_subnormal_f32(float x)
{
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    const uint32_t abs_b = bits & 0x7FFFFFFFu;
    return (abs_b <= 0x1F800000u || abs_b >= 0x7F800000u) ? 0.0f : x;
}

/* Division-free IEEE-754 reciprocal for strictly positive x > 0 (2-step NR, ~1e-6 rel err) */
PHON_DSP_ALWAYS_INLINE float phon_dsp_rcpf_pos(float x)
{
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    bits = 0x7EF311C3u - bits;
    float r = 0.0f;
    memcpy(&r, &bits, sizeof(r));
    r = r * (2.0f - (x * r));
    r = r * (2.0f - (x * r));
    return r;
}

PHON_DSP_ALWAYS_INLINE float phon_dsp_sos_eval_df2t(const float c[5], float st[2], float x)
{
    const float u = c[0] * x;
    const float y = u + st[0];
    st[0] = (c[4] * u) + (c[3] * y) + st[1];
    st[1] = (c[2] * u) + (c[1] * y);
    return y;
}

static inline double phon_dsp_sos_mag2_d(const float sos[5], double cos_w, double cos_2w)
{
    const double c0 = (double)sos[0];
    const double c1 = (double)sos[1];
    const double c2 = (double)sos[2];
    const double c3 = (double)sos[3];
    const double c4 = (double)sos[4];
    double num = 1.0 + (c4 * c4) + (c2 * c2) +
                 (2.0 * c4 * (1.0 + c2) * cos_w) + (2.0 * c2 * cos_2w);
    double den = 1.0 + (c3 * c3) + (c1 * c1) -
                 (2.0 * c3 * (1.0 - c1) * cos_w) - (2.0 * c1 * cos_2w);
    if (num < 0.0) { num = 0.0; }
    if (den < 1.0e-30) { den = 1.0e-30; }
    return (c0 * c0) * (num / den);
}

static inline bool phon_dsp_isfinite_f32(float x)
{
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u;
}

static inline bool phon_dsp_isfinite_f64(double x)
{
    uint64_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7FF0000000000000ULL) != 0x7FF0000000000000ULL;
}

static inline double phon_dsp_sqrt(double x)
{
    if (x <= 0.0) {
        return 0.0;
    }
    uint64_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    bits = (bits >> 1) + (0x3FFULL << 51);
    double y = 0.0;
    memcpy(&y, &bits, sizeof(y));
    for (int i = 0; i < 6; i++) {
        y = 0.5 * (y + (x / y));
    }
    return y;
}

static inline void phon_dsp_sin_cos(double x, double *out_sin, double *out_cos)
{
    const double qf = x * PHON_DSP_TWO_OVER_PI_D;
    const int64_t k = (qf >= 0.0) ? (int64_t)(qf + 0.5) : (int64_t)(qf - 0.5);
    const double r  = (x - ((double)k * PHON_DSP_HALF_PI_HI_D)) -
                      ((double)k * PHON_DSP_HALF_PI_LO_D);
    const double r2 = r * r;

    const double s = r * (1.0 - r2 * ((1.0 / 6.0) - r2 * ((1.0 / 120.0) -
                     r2 * ((1.0 / 5040.0) - r2 * ((1.0 / 362880.0) -
                     r2 * (1.0 / 39916800.0))))));
    const double c = 1.0 - r2 * (0.5 - r2 * ((1.0 / 24.0) - r2 * ((1.0 / 720.0) -
                     r2 * ((1.0 / 40320.0) - r2 * (1.0 / 3628800.0)))));

    const int quad = (int)((uint64_t)k & 3u);
    double rs = s;
    double rc = c;
    if (quad == 1) {
        rs = c;
        rc = -s;
    } else if (quad == 2) {
        rs = -s;
        rc = -c;
    } else if (quad == 3) {
        rs = -c;
        rc = s;
    }
    if (out_sin != NULL) {
        *out_sin = rs;
    }
    if (out_cos != NULL) {
        *out_cos = rc;
    }
}

static inline double phon_dsp_exp(double x)
{
    if (x < -700.0) {
        return 0.0;
    }
    if (x > 700.0) {
        x = 700.0;
    }
    const double kf = x * PHON_DSP_INV_LN2_D;
    const int k     = (kf >= 0.0) ? (int)(kf + 0.5) : (int)(kf - 0.5);
    const double r  = x - ((double)k * PHON_DSP_LN2_D);

    const double poly = 1.0 + r * (1.0 + r * (0.5 + r * ((1.0 / 6.0) +
                        r * ((1.0 / 24.0) + r * ((1.0 / 120.0) +
                        r * ((1.0 / 720.0) + r * ((1.0 / 5040.0) +
                        r * (1.0 / 40320.0))))))));

    const uint64_t scale_bits = (uint64_t)(k + 1023) << 52;
    double scale = 1.0;
    memcpy(&scale, &scale_bits, sizeof(scale));
    return poly * scale;
}

static inline double phon_dsp_pow10(double x)
{
    return phon_dsp_exp(x * PHON_DSP_LN10_D);
}

static inline double phon_dsp_log10(double x)
{
    if (x <= 0.0 || !phon_dsp_isfinite_f64(x)) {
        return -300.0;
    }
    uint64_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    int exp2 = (int)((bits >> 52) & 0x7FFu) - 1023;
    bits = (bits & 0x000FFFFFFFFFFFFFULL) | (0x3FFULL << 52);
    double m = 1.0;
    memcpy(&m, &bits, sizeof(m));
    if (m >= 1.4142135623730951) {
        m *= 0.5;
        exp2 += 1;
    }
    const double u  = (m - 1.0) / (m + 1.0);
    const double u2 = u * u;
    const double ln_m = 2.0 * u * (1.0 + u2 * ((1.0 / 3.0) + u2 * ((1.0 / 5.0) +
                        u2 * ((1.0 / 7.0) + u2 * (1.0 / 9.0)))));
    return (((double)exp2 * PHON_DSP_LN2_D) + ln_m) / PHON_DSP_LN10_D;
}

PHON_DSP_ALWAYS_INLINE float phon_dsp_clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Division-free IEEE-754 inverse sqrt for strictly positive x > 0 (2-step NR, ~2e-6 rel err) */
PHON_DSP_ALWAYS_INLINE float phon_dsp_rsqrtf_pos(float x)
{
    const float half_x = 0.5f * x;
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    bits = 0x5f3759dfu - (bits >> 1u);
    float y = 0.0f;
    memcpy(&y, &bits, sizeof(y));
    y = y * (1.5f - (half_x * y * y));
    y = y * (1.5f - (half_x * y * y));
    return y;
}

static inline float phon_dsp_sqrtf(float x)
{
    if (x <= 0.0f) { return 0.0f; }
    return x * phon_dsp_rsqrtf_pos(x);
}

static inline void phon_dsp_sin_cosf(float x, float *out_sin, float *out_cos)
{
    const float qf = x * 0.63661977f;
    const int32_t k = (qf >= 0.0f) ? (int32_t)(qf + 0.5f) : (int32_t)(qf - 0.5f);
    const float r = (x - ((float)k * 1.57079625f)) - ((float)k * 7.5497894e-8f);
    const float r2 = r * r;
    const float s = r * (1.0f - r2 * (0.16666667f - r2 * (0.008333334f - r2 * 0.0001984127f)));
    const float c = 1.0f - r2 * (0.5f - r2 * (0.041666668f - r2 * 0.0013888889f));
    const int quad = (int)((uint32_t)k & 3u);
    float rs = s, rc = c;
    if (quad == 1)      { rs = c;  rc = -s; }
    else if (quad == 2) { rs = -s; rc = -c; }
    else if (quad == 3) { rs = -c; rc = s;  }
    if (out_sin != NULL) { *out_sin = rs; }
    if (out_cos != NULL) { *out_cos = rc; }
}

static inline float phon_dsp_log10f(float x)
{
    if (x <= 0.0f || !phon_dsp_isfinite_f32(x)) { return -300.0f; }
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    int exp2 = (int)((bits >> 23u) & 0xFFu) - 127;
    bits = (bits & 0x007FFFFFu) | (127u << 23u);
    float m = 1.0f;
    memcpy(&m, &bits, sizeof(m));
    if (m >= 1.41421356f) { m *= 0.5f; exp2 += 1; }
    const float u = (m - 1.0f) * phon_dsp_rcpf_pos(m + 1.0f);
    const float u2 = u * u;
    const float ln_m = 2.0f * u * (1.0f + u2 * (0.33333334f + u2 * (0.2f + u2 * 0.14285715f)));
    return (((float)exp2 * 0.69314718f) + ln_m) * 0.43429448f;
}

#endif /* PHON_DSP_MATH_H */
