/*
 * platform/br50/open_icsd_bridge.c
 *
 * R5c Open C11 ABI drop-in replacements superseding closed lib_icsd_common_v2.a.
 * Verified against anc_dma_isr (375 kHz -> 46.875 kHz CIC-8 boxcar) and
 * audio_anc_biquad2ab_double (positive-denominator RBJ coefficients).
 */

#include "phon/util/icsd_compat.h"

#include <stdint.h>

void icsd_common_ancdma_4ch_cic8(int *r_ptr,
                                 short *__wptr_dma1_h, short *__wptr_dma1_l,
                                 short *__wptr_dma2_h, short *__wptr_dma2_l,
                                 uint16_t inpoints)
{
    phon_icsd_ancdma_4ch_cic8((const int32_t *)r_ptr,
                             (int16_t *)__wptr_dma1_h, (int16_t *)__wptr_dma1_l,
                             (int16_t *)__wptr_dma2_h, (int16_t *)__wptr_dma2_l,
                             inpoints);
}

float icsd_abs_float(float x)
{
    return phon_icsd_abs_float(x);
}

double icsd_sin_hq_v3(double x)
{
    return phon_icsd_sin_hq(x);
}

void icsd_biquad2ab_out_v2(float gain, float f, float fs, float q,
                           double *a0, double *a1, double *a2,
                           double *b0, double *b1, double *b2,
                           uint8_t type)
{
    phon_icsd_biquad2ab(gain, f, fs, q, a0, a1, a2, b0, b1, b2, type);
}
