/*
 * Stage 3 Open C11 Replacements for lib_icsd_common_v2.a
 * Matches anc_dma_isr decimation & audio_anc_biquad2ab_double positive-denom RBJ ABI.
 */

#include "phon/util/icsd_compat.h"

#include <math.h>
#include <stddef.h>

#define PHON_PI 3.14159265358979323846

void phon_icsd_ancdma_4ch_cic8(const int32_t *r_ptr,
                                int16_t *w1_h, int16_t *w1_l,
                                int16_t *w2_h, int16_t *w2_l,
                                uint16_t inpoints)
{
    if (r_ptr == NULL || w1_h == NULL || w1_l == NULL ||
        w2_h == NULL || w2_l == NULL) {
        return;
    }
    const uint16_t out_n = (uint16_t)(inpoints >> 3);
    for (uint16_t out = 0u; out < out_n; out++) {
        int32_t s1h = 0, s1l = 0, s2h = 0, s2l = 0;
        const uint32_t base = (uint32_t)out * 16u;
        for (uint32_t k = 0u; k < 8u; k++) {
            const int32_t v1 = r_ptr[base + 2u * k];
            const int32_t v2 = r_ptr[base + 2u * k + 1u];
            s1h += (int16_t)(v1 >> 16);
            s1l += (int16_t)(v1 & 0xFFFF);
            s2h += (int16_t)(v2 >> 16);
            s2l += (int16_t)(v2 & 0xFFFF);
        }
        w1_h[out] = (int16_t)(s1h >> 3);
        w1_l[out] = (int16_t)(s1l >> 3);
        w2_h[out] = (int16_t)(s2h >> 3);
        w2_l[out] = (int16_t)(s2l >> 3);
    }
}

float phon_icsd_abs_float(float x)
{
    return (x < 0.0f) ? -x : x;
}

double phon_icsd_sin_hq(double x)
{
    return sin(x);
}

void phon_icsd_biquad2ab(float gain, float f, float fs, float q,
                        double *a0, double *a1, double *a2,
                        double *b0, double *b1, double *b2,
                        uint8_t type)
{
    if (a0 == NULL || a1 == NULL || a2 == NULL ||
        b0 == NULL || b1 == NULL || b2 == NULL) {
        return;
    }
    *b0 = 1.0; *b1 = 0.0; *b2 = 0.0;
    *a0 = 1.0; *a1 = 0.0; *a2 = 0.0;
    if (type > 4u || !(fs > 0.0f) || !(f > 0.0f) || f >= fs * 0.5f || !(q > 0.0f)) {
        return;
    }

    const double w0 = (2.0 * PHON_PI * (double)f) / (double)fs;
    const double s = sin(w0);
    const double c = cos(w0);
    const double alpha = s / (2.0 * (double)q);

    switch (type) {
    case 0: /* ANC_IIR_HIGH_PASS */
        *b0 = (1.0 + c) * 0.5;
        *b1 = -(1.0 + c);
        *b2 = (1.0 + c) * 0.5;
        *a0 = 1.0 + alpha;
        *a1 = -2.0 * c;
        *a2 = 1.0 - alpha;
        break;
    case 1: /* ANC_IIR_LOW_PASS */
        *b0 = (1.0 - c) * 0.5;
        *b1 = 1.0 - c;
        *b2 = (1.0 - c) * 0.5;
        *a0 = 1.0 + alpha;
        *a1 = -2.0 * c;
        *a2 = 1.0 - alpha;
        break;
    case 2: { /* ANC_IIR_BAND_PASS -> Peaking EQ */
        const double A = pow(10.0, (double)gain / 40.0);
        *b0 = 1.0 + alpha * A;
        *b1 = -2.0 * c;
        *b2 = 1.0 - alpha * A;
        *a0 = 1.0 + alpha / A;
        *a1 = -2.0 * c;
        *a2 = 1.0 - alpha / A;
        break;
    }
    case 3: /* ANC_IIR_HIGH_SHELF (slope S = q) */
    case 4: { /* ANC_IIR_LOW_SHELF (slope S = q) */
        const double A = pow(10.0, (double)gain / 40.0);
        const double invA = 1.0 / A;
        const double rad = (A + invA) * (1.0 / (double)q - 1.0) + 2.0;
        if (!(rad >= 0.0)) {
            return; /* unity */
        }
        const double beta = s * sqrt(rad);
        const double Ap1 = A + 1.0;
        const double Am1 = A - 1.0;
        if (type == 3) {
            *b0 = A * (Ap1 + Am1 * c + beta);
            *b1 = -2.0 * A * (Am1 + Ap1 * c);
            *b2 = A * (Ap1 + Am1 * c - beta);
            *a0 = Ap1 - Am1 * c + beta;
            *a1 = 2.0 * (Am1 - Ap1 * c);
            *a2 = Ap1 - Am1 * c - beta;
        } else {
            *b0 = A * (Ap1 - Am1 * c + beta);
            *b1 = 2.0 * A * (Am1 - Ap1 * c);
            *b2 = A * (Ap1 - Am1 * c - beta);
            *a0 = Ap1 + Am1 * c + beta;
            *a1 = -2.0 * (Am1 + Ap1 * c);
            *a2 = Ap1 + Am1 * c - beta;
        }
        break;
    }
    default:
        break;
    }
}
