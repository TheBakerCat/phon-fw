#ifndef S40_UTIL_ICSD_COMPAT_H
#define S40_UTIL_ICSD_COMPAT_H

/*
 * Stage 3 Open C11 Replacements for lib_icsd_common_v2.a
 *   - 4-ch 375 kHz -> 46.875 kHz CIC-8 DMA decimation (boxcar >> 3)
 *   - Standalone double sin() / trig + RBJ biquad2ab designer (cold ANC config path)
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void   s40_icsd_ancdma_4ch_cic8(const int32_t *r_ptr,
                                int16_t *w1_h, int16_t *w1_l,
                                int16_t *w2_h, int16_t *w2_l,
                                uint16_t inpoints);
float  s40_icsd_abs_float(float x);
double s40_icsd_sin_hq(double x);
void   s40_icsd_biquad2ab(float gain, float f, float fs, float q,
                          double *a0, double *a1, double *a2,
                          double *b0, double *b1, double *b2,
                          uint8_t type);

#ifdef __cplusplus
}
#endif

#endif /* S40_UTIL_ICSD_COMPAT_H */
