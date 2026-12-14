/*
 * Haylou S40 Stage-1 12-Band Factory Acoustic Driver Compensation Curve
 *
 * Extracted verbatim from stock S40 v1.0.3.0 stream.bin (MusicEq, uuid=0x737B,
 * subid=48, mode=5 'Custom EQ' base @ +0x12c1, global_gain = 0.00 dB).
 */

#include "s40/dsp/peq_engine.h"

typedef enum {
    S40_STAGE1_HP     = 0,
    S40_STAGE1_PEQ    = 2,
    S40_STAGE1_LS_S   = 4,
    S40_STAGE1_BYPASS = 99
} s40_stage1_kind_t;

typedef struct {
    uint8_t kind;
    float   freq_hz;
    float   gain_db;
    float   q_or_slope;
} s40_stage1_seg_t;

static const s40_stage1_seg_t k_s40_driver_curve[S40_DRIVER_COMP_BANDS] = {
    { S40_STAGE1_HP,     30.0f,    0.00f, 0.70f }, /* Subsonic excursion guard */
    { S40_STAGE1_LS_S,  130.0f,   +2.00f, 1.50f }, /* Sub-bass warmth shelf (S=1.5) */
    { S40_STAGE1_PEQ,   130.0f,   -5.50f, 0.45f }, /* Upper-bass bloat cut */
    { S40_STAGE1_PEQ,   265.0f,   -5.50f, 0.70f }, /* Lower-mid mud cut */
    { S40_STAGE1_PEQ,   700.0f,   -2.00f, 1.00f }, /* Cup boxiness trim */
    { S40_STAGE1_PEQ,  1100.0f,   -2.50f, 1.10f }, /* Cup resonance trim */
    { S40_STAGE1_PEQ,  2500.0f,   -2.00f, 2.20f }, /* Pinna glare trim */
    { S40_STAGE1_PEQ,  6200.0f,   -8.00f, 3.00f }, /* 40 mm driver breakup notch */
    { S40_STAGE1_PEQ,  8000.0f,   -1.50f, 4.00f }, /* Sibilance trim */
    { S40_STAGE1_PEQ, 10000.0f,   -5.00f, 4.00f }, /* Upper-treble peak trim */
    { S40_STAGE1_BYPASS, 40.0f,    0.00f, 0.70f }, /* Reserved HP_ADV order=0 */
    { S40_STAGE1_BYPASS, 18000.0f, 0.00f, 0.70f }  /* Reserved LP_ADV order=0 */
};

size_t s40_driver_curve_get_bands(s40_driver_band_desc_t *out, size_t max_count)
{
    size_t written = 0u;
    for (uint32_t i = 0u; i < S40_DRIVER_COMP_BANDS; i++) {
        const s40_stage1_seg_t *seg = &k_s40_driver_curve[i];
        if (seg->kind == S40_STAGE1_BYPASS) {
            continue;
        }
        if (out != NULL && written < max_count) {
            s40_driver_band_desc_t *d = &out[written];
            d->is_slope   = 0u;
            d->freq_hz    = seg->freq_hz;
            d->q_or_slope = seg->q_or_slope;
            d->gain_db    = seg->gain_db;
            if (seg->kind == S40_STAGE1_HP) {
                d->type    = (uint8_t)S40_BIQUAD_HPF;
                d->gain_db = 0.0f;
            } else if (seg->kind == S40_STAGE1_LS_S) {
                d->type     = (uint8_t)S40_BIQUAD_LOW_SHELF;
                d->is_slope = 1u;
            } else {
                d->type = (uint8_t)S40_BIQUAD_PEAKING;
            }
        }
        written++;
    }
    return written;
}

void s40_driver_curve_compile(uint32_t sample_rate_hz, bool enabled,
                              float out_sos[S40_DRIVER_COMP_BANDS][5])
{
    if (out_sos == NULL) {
        return;
    }

    for (uint32_t i = 0u; i < S40_DRIVER_COMP_BANDS; i++) {
        float *sos = out_sos[i];
        if (!enabled || sample_rate_hz == 0u) {
            s40_biquad_set_unity(sos);
            continue;
        }

        const s40_stage1_seg_t *seg = &k_s40_driver_curve[i];
        if (seg->kind == S40_STAGE1_HP) {
            const s40_peq_band_t hp = {1u, S40_BIQUAD_HPF, seg->freq_hz, seg->q_or_slope, 0.0f};
            (void)s40_biquad_design_sos(&hp, sample_rate_hz, sos);
        } else if (seg->kind == S40_STAGE1_LS_S) {
            (void)s40_biquad_design_low_shelf_slope(seg->freq_hz, sample_rate_hz,
                                                    seg->gain_db, seg->q_or_slope, sos);
        } else if (seg->kind == S40_STAGE1_PEQ) {
            const s40_peq_band_t pe = {1u, S40_BIQUAD_PEAKING, seg->freq_hz,
                                       seg->q_or_slope, seg->gain_db};
            (void)s40_biquad_design_sos(&pe, sample_rate_hz, sos);
        } else {
            s40_biquad_set_unity(sos);
        }

        if (!s40_biquad_sos_is_stable(sos)) {
            s40_biquad_set_unity(sos);
        }

        if (i == 0u) {
            sos[0] *= s40_dsp_db2mag(S40_DRIVER_COMP_GLOBAL_GAIN_DB);
        }
    }
}

void s40_driver_curve_set_fit_slots(uint32_t sample_rate_hz, float boost_db,
                                    bool enabled,
                                    float out_sos[S40_DRIVER_COMP_BANDS][5])
{
    if (out_sos == NULL) {
        return;
    }
    if (!enabled || sample_rate_hz == 0u || boost_db <= 0.05f) {
        s40_biquad_set_unity(out_sos[10]);
        s40_biquad_set_unity(out_sos[11]);
        return;
    }
    const float clamped = (boost_db > 8.0f) ? 8.0f : boost_db;
    const s40_peq_band_t ls = {1u, S40_BIQUAD_LOW_SHELF, 95.0f, 0.70710678f, clamped};
    const s40_peq_band_t hp = {1u, S40_BIQUAD_HPF, 28.0f, 0.70710678f, 0.0f};
    if (s40_biquad_design_sos(&ls, sample_rate_hz, out_sos[10]) != 0 ||
        !s40_biquad_sos_is_stable(out_sos[10])) {
        s40_biquad_set_unity(out_sos[10]);
    }
    if (s40_biquad_design_sos(&hp, sample_rate_hz, out_sos[11]) != 0 ||
        !s40_biquad_sos_is_stable(out_sos[11])) {
        s40_biquad_set_unity(out_sos[11]);
    }
}
