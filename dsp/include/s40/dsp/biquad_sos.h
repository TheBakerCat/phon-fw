#ifndef S40_DSP_BIQUAD_SOS_H
#define S40_DSP_BIQUAD_SOS_H

/*
 * Freestanding IEEE-754 RBJ 8-Filter Biquad Designer -> JieLi Factored SOS
 *
 * Emits exact JL_EQ factored 5-float SOS layout:
 *   sos[0] =  b0 / a0
 *   sos[1] = -a2 / a0
 *   sos[2] =  b2 / b0   (0.0f when b0 == 0.0f)
 *   sos[3] = -a1 / a0
 *   sos[4] =  b1 / b0   (0.0f when b0 == 0.0f)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_SOS_FLOATS                  5u
#define S40_PEQ_NYQUIST_GUARD_RATIO     0.45f

typedef enum {
    S40_BIQUAD_PEAKING    = 0,
    S40_BIQUAD_LOW_SHELF  = 1,
    S40_BIQUAD_HIGH_SHELF = 2,
    S40_BIQUAD_LPF        = 3,
    S40_BIQUAD_HPF        = 4,
    S40_BIQUAD_NOTCH      = 5,
    S40_BIQUAD_BANDPASS   = 6,
    S40_BIQUAD_ALLPASS    = 7
} s40_biquad_type_t;

typedef struct {
    uint8_t enabled;
    uint8_t type;
    float   freq_hz;
    float   q;
    float   gain_db;
} s40_peq_band_t;

float s40_dsp_db2mag(float db);
void  s40_biquad_set_unity(float sos_out[5]);
bool  s40_biquad_sos_is_stable(const float sos[5]);

int   s40_biquad_raw_to_jl_sos(float b0, float b1, float b2,
                               float a0, float a1, float a2,
                               float sos_out[5]);

int   s40_biquad_design_sos(const s40_peq_band_t *band,
                            uint32_t sample_rate_hz,
                            float sos_out[5]);

/* Slope-parameterized shelf helper (used by S40 factory curve S=2.0) */
int   s40_biquad_design_low_shelf_slope(float freq_hz, uint32_t sample_rate_hz,
                                        float gain_db, float slope,
                                        float sos_out[5]);

/* Drop-in C ABI symbols replacing closed-source lib_eq_design_coeff.a */
float eq_db2mag(float x);
int   eq_stable_check(float *coeff);
void  design_lp(int fc, int fs, float quality_factor, float *coeff);
void  design_hp(int fc, int fs, float quality_factor, float *coeff);
void  design_pe(int fc, int fs, float gain, float quality_factor, float *coeff);
void  design_ls(int fc, int fs, float gain, float slope, float *coeff);
void  design_hs(int fc, int fs, float gain, float slope, float *coeff);
void  design_ls_Q(int fc, int fs, float gain, float quality_factor, float *coeff);
void  design_hs_Q(int fc, int fs, float gain, float quality_factor, float *coeff);
void  butterworth_lp_design(int fc, int fs, int order, float *coeff);
void  butterworth_hp_design(int fc, int fs, int order, float *coeff);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_BIQUAD_SOS_H */
