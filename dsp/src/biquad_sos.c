/*
 * Freestanding IEEE-754 RBJ 8-Filter Biquad Designer -> JieLi Factored SOS
 */

#include "s40/dsp/biquad_sos.h"
#include "dsp_math.h"

#define S40_DSP_ERR_ARG (-22)
#define S40_DSP_ERR_DOM (-33)

void s40_biquad_set_unity(float sos_out[5])
{
    if (sos_out != NULL) {
        sos_out[0] = 1.0f;
        sos_out[1] = 0.0f;
        sos_out[2] = 0.0f;
        sos_out[3] = 0.0f;
        sos_out[4] = 0.0f;
    }
}

float s40_dsp_db2mag(float db)
{
    return (float)s40_dsp_pow10((double)db / 20.0);
}

float eq_db2mag(float x)
{
    return s40_dsp_db2mag(x);
}

bool s40_biquad_sos_is_stable(const float sos[5])
{
    if (sos == NULL) {
        return false;
    }
    for (size_t i = 0u; i < 5u; i++) {
        if (!s40_dsp_isfinite_f32(sos[i])) {
            return false;
        }
    }
    const float c1    = sos[1];
    const float c3    = sos[3];
    const float delta = (c3 * c3) + (4.0f * c1);
    if (delta < 0.0f) {
        return (c1 > -1.0f) && (s40_dsp_fabsf(c3) < 2.0f);
    }
    const float root = (float)s40_dsp_sqrt((double)delta);
    const float p1   = 0.5f * (c3 + root);
    const float p2   = 0.5f * (c3 - root);
    return (s40_dsp_fabsf(p1) < 1.0f) && (s40_dsp_fabsf(p2) < 1.0f);
}

int eq_stable_check(float *coeff)
{
    return s40_biquad_sos_is_stable(coeff) ? 0 : -1;
}

int s40_biquad_raw_to_jl_sos(float b0, float b1, float b2,
                             float a0, float a1, float a2,
                             float sos_out[5])
{
    if (sos_out == NULL) {
        return S40_DSP_ERR_ARG;
    }
    if (!s40_dsp_isfinite_f32(a0) || !s40_dsp_isfinite_f32(a1) || !s40_dsp_isfinite_f32(a2) ||
        !s40_dsp_isfinite_f32(b0) || !s40_dsp_isfinite_f32(b1) || !s40_dsp_isfinite_f32(b2) ||
        s40_dsp_fabsf(a0) < 1.0e-20f) {
        s40_biquad_set_unity(sos_out);
        return S40_DSP_ERR_DOM;
    }

    const double inv_a0 = 1.0 / (double)a0;
    sos_out[0] = (float)((double)b0 * inv_a0);
    sos_out[1] = (float)(-(double)a2 * inv_a0);
    if (b0 != 0.0f) {
        const double inv_b0 = 1.0 / (double)b0;
        sos_out[2] = (float)((double)b2 * inv_b0);
        sos_out[4] = (float)((double)b1 * inv_b0);
    } else {
        sos_out[2] = 0.0f;
        sos_out[4] = 0.0f;
    }
    sos_out[3] = (float)(-(double)a1 * inv_a0);

    for (size_t i = 0u; i < 5u; i++) {
        if (!s40_dsp_isfinite_f32(sos_out[i])) {
            s40_biquad_set_unity(sos_out);
            return S40_DSP_ERR_DOM;
        }
    }
    return 0;
}

static void design_shelf_core(double fc, double fs, float gain_db, float param,
                              bool is_high, bool use_slope, float sos_out[5])
{
    if (fc <= 0.0 || fs <= 0.0 || !s40_dsp_isfinite_f32(param) || param <= 0.0f ||
        fc > ((double)S40_PEQ_NYQUIST_GUARD_RATIO * fs) ||
        !s40_dsp_isfinite_f32(gain_db) || s40_dsp_fabsf(gain_db) < 1.0e-6f) {
        s40_biquad_set_unity(sos_out);
        return;
    }
    double s = 0.0, c = 1.0;
    s40_dsp_sin_cos((2.0 * S40_DSP_PI_D * fc) / fs, &s, &c);
    const double A = s40_dsp_pow10((double)gain_db / 40.0);
    double alpha = s / (2.0 * (double)param);
    if (use_slope) {
        double rad = ((A + (1.0 / A)) * ((1.0 / (double)param) - 1.0)) + 2.0;
        alpha = 0.5 * s * s40_dsp_sqrt((rad > 0.0) ? rad : 0.0);
    }
    const double beta = 2.0 * s40_dsp_sqrt(A) * alpha;
    const double sg   = is_high ? -1.0 : 1.0;

    const double b0 = A * ((A + 1.0) - sg * (A - 1.0) * c + beta);
    const double b1 = 2.0 * sg * A * ((A - 1.0) - sg * (A + 1.0) * c);
    const double b2 = A * ((A + 1.0) - sg * (A - 1.0) * c - beta);
    const double a0 = (A + 1.0) + sg * (A - 1.0) * c + beta;
    const double a1 = -2.0 * sg * ((A - 1.0) + sg * (A + 1.0) * c);
    const double a2 = (A + 1.0) + sg * (A - 1.0) * c - beta;
    (void)s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                   (float)a0, (float)a1, (float)a2, sos_out);
}

int s40_biquad_design_low_shelf_slope(float freq_hz, uint32_t sample_rate_hz,
                                      float gain_db, float slope, float sos_out[5])
{
    if (sos_out == NULL || sample_rate_hz == 0u) {
        return S40_DSP_ERR_ARG;
    }
    design_shelf_core((double)freq_hz, (double)sample_rate_hz, gain_db, slope, false, true, sos_out);
    return 0;
}

int s40_biquad_design_sos(const s40_peq_band_t *band, uint32_t sample_rate_hz, float sos_out[5])
{
    if (band == NULL || sos_out == NULL || band->type > (uint8_t)S40_BIQUAD_ALLPASS ||
        sample_rate_hz == 0u || !s40_dsp_isfinite_f32(band->freq_hz) ||
        !s40_dsp_isfinite_f32(band->q) || !s40_dsp_isfinite_f32(band->gain_db)) {
        s40_biquad_set_unity(sos_out);
        return S40_DSP_ERR_ARG;
    }
    const float nyq_lim = S40_PEQ_NYQUIST_GUARD_RATIO * (float)sample_rate_hz;
    if (band->enabled == 0u || band->freq_hz <= 0.0f || band->q <= 0.0f || band->freq_hz > nyq_lim) {
        s40_biquad_set_unity(sos_out);
        return 0;
    }
    if (band->type == (uint8_t)S40_BIQUAD_LOW_SHELF || band->type == (uint8_t)S40_BIQUAD_HIGH_SHELF) {
        design_shelf_core((double)band->freq_hz, (double)sample_rate_hz, band->gain_db, band->q,
                          band->type == (uint8_t)S40_BIQUAD_HIGH_SHELF, false, sos_out);
        return s40_biquad_sos_is_stable(sos_out) ? 0 : S40_DSP_ERR_DOM;
    }

    double s = 0.0, c = 1.0;
    s40_dsp_sin_cos((2.0 * S40_DSP_PI_D * (double)band->freq_hz) / (double)sample_rate_hz, &s, &c);
    const double alpha = s / (2.0 * (double)band->q);
    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a0 = 1.0 + alpha, a1 = -2.0 * c, a2 = 1.0 - alpha;

    switch ((s40_biquad_type_t)band->type) {
    case S40_BIQUAD_PEAKING:
        if (s40_dsp_fabsf(band->gain_db) < 1.0e-6f) {
            s40_biquad_set_unity(sos_out);
            return 0;
        }
        {
            const double A = s40_dsp_pow10((double)band->gain_db / 40.0);
            b0 = 1.0 + (alpha * A);
            b1 = -2.0 * c;
            b2 = 1.0 - (alpha * A);
            a0 = 1.0 + (alpha / A);
            a2 = 1.0 - (alpha / A);
        }
        break;
    case S40_BIQUAD_LPF:      b0 = 0.5 * (1.0 - c); b1 = 1.0 - c;    b2 = b0;     break;
    case S40_BIQUAD_HPF:      b0 = 0.5 * (1.0 + c); b1 = -(1.0 + c); b2 = b0;     break;
    case S40_BIQUAD_NOTCH:    b0 = 1.0;             b1 = -2.0 * c;   b2 = 1.0;    break;
    case S40_BIQUAD_BANDPASS: b0 = alpha;           b1 = 0.0;        b2 = -alpha; break;
    case S40_BIQUAD_ALLPASS:  b0 = 1.0 - alpha;     b1 = -2.0 * c;   b2 = 1.0 + alpha; break;
    default:                  s40_biquad_set_unity(sos_out); return S40_DSP_ERR_ARG;
    }

    if (s40_biquad_raw_to_jl_sos((float)b0, (float)b1, (float)b2,
                                 (float)a0, (float)a1, (float)a2, sos_out) != 0 ||
        !s40_biquad_sos_is_stable(sos_out)) {
        s40_biquad_set_unity(sos_out);
        return S40_DSP_ERR_DOM;
    }
    return 0;
}

void design_lp(int fc, int fs, float q, float *c) {
    s40_peq_band_t b = {1u, S40_BIQUAD_LPF, (float)fc, q, 0.0f};
    if (fc > 0 && fs > 0) (void)s40_biquad_design_sos(&b, (uint32_t)fs, c); else s40_biquad_set_unity(c);
}
void design_hp(int fc, int fs, float q, float *c) {
    s40_peq_band_t b = {1u, S40_BIQUAD_HPF, (float)fc, q, 0.0f};
    if (fc > 0 && fs > 0) (void)s40_biquad_design_sos(&b, (uint32_t)fs, c); else s40_biquad_set_unity(c);
}
void design_pe(int fc, int fs, float g, float q, float *c) {
    s40_peq_band_t b = {1u, S40_BIQUAD_PEAKING, (float)fc, q, g};
    if (fc > 0 && fs > 0) (void)s40_biquad_design_sos(&b, (uint32_t)fs, c); else s40_biquad_set_unity(c);
}
void design_ls(int fc, int fs, float g, float s, float *c) {
    if (c != NULL) design_shelf_core((double)fc, (double)fs, g, s, false, true, c);
}
void design_hs(int fc, int fs, float g, float s, float *c) {
    if (c != NULL) design_shelf_core((double)fc, (double)fs, g, s, true, true, c);
}
void design_ls_Q(int fc, int fs, float g, float q, float *c) {
    if (c != NULL) design_shelf_core((double)fc, (double)fs, g, q, false, false, c);
}
void design_hs_Q(int fc, int fs, float g, float q, float *c) {
    if (c != NULL) design_shelf_core((double)fc, (double)fs, g, q, true, false, c);
}

static void design_bw_core(int fc, int fs, int order, bool is_hp, float *coeff)
{
    if (coeff == NULL || order <= 0) {
        return;
    }
    if (order > 7) {
        order = 7;
    }
    const int odd   = order & 1;
    const int pairs = (order - odd) >> 1;
    if (fc <= 0 || fs <= 0 || (float)fc > (S40_PEQ_NYQUIST_GUARD_RATIO * (float)fs)) {
        for (int i = 0; i < (pairs + odd); i++) {
            s40_biquad_set_unity(&coeff[i * 5]);
        }
        return;
    }
    for (int k = 0; k < pairs; k++) {
        double sp = 0.0;
        s40_dsp_sin_cos(((double)(2 * k + 1) * S40_DSP_PI_D) / (double)(2 * order), &sp, NULL);
        const float qk = (float)(1.0 / (2.0 * sp));
        if (is_hp) design_hp(fc, fs, qk, &coeff[k * 5]); else design_lp(fc, fs, qk, &coeff[k * 5]);
    }
    if (odd != 0) {
        double sw = 0.0, cw = 1.0;
        s40_dsp_sin_cos((S40_DSP_PI_D * (double)fc) / (double)fs, &sw, &cw);
        const double t = sw / cw;
        (void)s40_biquad_raw_to_jl_sos(is_hp ? 1.0f : (float)t, is_hp ? -1.0f : (float)t, 0.0f,
                                       (float)(1.0 + t), (float)(t - 1.0), 0.0f, &coeff[pairs * 5]);
    }
}

void butterworth_lp_design(int fc, int fs, int order, float *c) { design_bw_core(fc, fs, order, false, c); }
void butterworth_hp_design(int fc, int fs, int order, float *c) { design_bw_core(fc, fs, order, true, c); }
