/*
 * Board-Driven Stage-1 Acoustic Driver Compensation Curve Compiler
 *
 * Reads the active board's Stage-1 curve descriptor from phon_board_descriptor()
 * without embedding any board-specific acoustic coefficients inside dsp/.
 */

#include "phon/dsp/peq_engine.h"
#include "phon/board/descriptor.h"

float phon_driver_curve_global_gain_db(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    return (bd != NULL) ? bd->driver_curve_global_gain_db : 0.0f;
}

size_t phon_driver_curve_get_bands(phon_driver_band_desc_t *out, size_t max_count)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd == NULL || bd->driver_curve_bands == NULL || bd->driver_curve_count == 0u) {
        return 0u;
    }

    size_t written = 0u;
    const size_t limit = (bd->driver_curve_count < PHON_DRIVER_COMP_BANDS)
                             ? bd->driver_curve_count
                             : PHON_DRIVER_COMP_BANDS;
    for (size_t i = 0u; i < limit; i++) {
        const phon_driver_curve_band_t *seg = &bd->driver_curve_bands[i];
        if (seg->type == PHON_DRIVER_BAND_BYPASS) {
            continue;
        }
        if (out != NULL && written < max_count) {
            phon_driver_band_desc_t *d = &out[written];
            d->is_slope   = seg->is_slope;
            d->freq_hz    = seg->freq_hz;
            d->q_or_slope = seg->q;
            d->gain_db    = seg->gain_db;
            if (seg->type == PHON_DRIVER_BAND_HPF) {
                d->type    = (uint8_t)PHON_BIQUAD_HPF;
                d->gain_db = 0.0f;
            } else if (seg->type == PHON_DRIVER_BAND_LOW_SHELF) {
                d->type = (uint8_t)PHON_BIQUAD_LOW_SHELF;
            } else {
                d->type = (uint8_t)PHON_BIQUAD_PEAKING;
            }
        }
        written++;
    }
    return written;
}

void phon_driver_curve_compile(uint32_t sample_rate_hz, bool enabled,
                              float out_sos[PHON_DRIVER_COMP_BANDS][5])
{
    if (out_sos == NULL) {
        return;
    }

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const phon_driver_curve_band_t *bands = (bd != NULL) ? bd->driver_curve_bands : NULL;
    const size_t band_count = (bd != NULL && bands != NULL) ? bd->driver_curve_count : 0u;
    const float global_gain_db = (bd != NULL) ? bd->driver_curve_global_gain_db : 0.0f;

    for (uint32_t i = 0u; i < PHON_DRIVER_COMP_BANDS; i++) {
        float *sos = out_sos[i];
        if (!enabled || sample_rate_hz == 0u || i >= band_count) {
            phon_biquad_set_unity(sos);
            continue;
        }

        const phon_driver_curve_band_t *seg = &bands[i];
        if (seg->type == PHON_DRIVER_BAND_HPF) {
            const phon_peq_band_t hp = {1u, PHON_BIQUAD_HPF, seg->freq_hz, seg->q, 0.0f};
            (void)phon_biquad_design_sos(&hp, sample_rate_hz, sos);
        } else if (seg->type == PHON_DRIVER_BAND_LOW_SHELF && seg->is_slope != 0u) {
            (void)phon_biquad_design_low_shelf_slope(seg->freq_hz, sample_rate_hz,
                                                    seg->gain_db, seg->q, sos);
        } else if (seg->type == PHON_DRIVER_BAND_LOW_SHELF) {
            const phon_peq_band_t ls = {1u, PHON_BIQUAD_LOW_SHELF, seg->freq_hz, seg->q, seg->gain_db};
            (void)phon_biquad_design_sos(&ls, sample_rate_hz, sos);
        } else if (seg->type == PHON_DRIVER_BAND_PEQ) {
            const phon_peq_band_t pe = {1u, PHON_BIQUAD_PEAKING, seg->freq_hz, seg->q, seg->gain_db};
            (void)phon_biquad_design_sos(&pe, sample_rate_hz, sos);
        } else {
            phon_biquad_set_unity(sos);
        }

        if (!phon_biquad_sos_is_stable(sos)) {
            phon_biquad_set_unity(sos);
        }

        if (i == 0u && global_gain_db != 0.0f) {
            sos[0] *= phon_dsp_db2mag(global_gain_db);
        }
    }
}

void phon_driver_curve_set_fit_slots(uint32_t sample_rate_hz, float boost_db,
                                    bool enabled,
                                    float out_sos[PHON_DRIVER_COMP_BANDS][5])
{
    if (out_sos == NULL) {
        return;
    }
    if (!enabled || sample_rate_hz == 0u || boost_db <= 0.05f) {
        phon_biquad_set_unity(out_sos[10]);
        phon_biquad_set_unity(out_sos[11]);
        return;
    }
    const float clamped = (boost_db > 8.0f) ? 8.0f : boost_db;
    const phon_peq_band_t ls = {1u, PHON_BIQUAD_LOW_SHELF, 95.0f, 0.70710678f, clamped};
    const phon_peq_band_t hp = {1u, PHON_BIQUAD_HPF, 28.0f, 0.70710678f, 0.0f};
    if (phon_biquad_design_sos(&ls, sample_rate_hz, out_sos[10]) != 0 ||
        !phon_biquad_sos_is_stable(out_sos[10])) {
        phon_biquad_set_unity(out_sos[10]);
    }
    if (phon_biquad_design_sos(&hp, sample_rate_hz, out_sos[11]) != 0 ||
        !phon_biquad_sos_is_stable(out_sos[11])) {
        phon_biquad_set_unity(out_sos[11]);
    }
}
