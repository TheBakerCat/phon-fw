/*
 * Phon S40 Stage-1 12-Band Factory Acoustic Driver Compensation Curve
 *
 * Extracted verbatim from stock S40 v1.0.3.0 stream.bin (MusicEq, uuid=0x737B,
 * subid=48, mode=5 'Custom EQ' base @ +0x12c1, global_gain = +4.00 dB).
 */

#include "phon/boards/phon_s40.h"

const phon_driver_curve_band_t k_phon_s40_driver_curve[PHON_S40_DRIVER_CURVE_SLOTS] = {
    { PHON_DRIVER_BAND_HPF,       0u,    30.0f, 0.70f,  0.00f }, /* Subsonic excursion guard */
    { PHON_DRIVER_BAND_LOW_SHELF, 1u,   130.0f, 1.50f, +2.00f }, /* Sub-bass warmth shelf (S=1.5) */
    { PHON_DRIVER_BAND_PEQ,       0u,   130.0f, 0.45f, -5.50f }, /* Upper-bass bloat cut */
    { PHON_DRIVER_BAND_PEQ,       0u,   265.0f, 0.70f, -5.50f }, /* Lower-mid mud cut */
    { PHON_DRIVER_BAND_PEQ,       0u,   700.0f, 1.00f, -2.00f }, /* Cup boxiness trim */
    { PHON_DRIVER_BAND_PEQ,       0u,  1100.0f, 1.10f, -2.50f }, /* Cup resonance trim */
    { PHON_DRIVER_BAND_PEQ,       0u,  2500.0f, 2.20f, -2.00f }, /* Pinna glare trim */
    { PHON_DRIVER_BAND_PEQ,       0u,  6200.0f, 3.00f, -8.00f }, /* 40 mm driver breakup notch */
    { PHON_DRIVER_BAND_PEQ,       0u,  8000.0f, 4.00f, -1.50f }, /* Sibilance trim */
    { PHON_DRIVER_BAND_PEQ,       0u, 10000.0f, 4.00f, -5.00f }, /* Upper-treble peak trim */
    { PHON_DRIVER_BAND_BYPASS,    0u,    40.0f, 0.70f,  0.00f }, /* Reserved HP_ADV order=0 */
    { PHON_DRIVER_BAND_BYPASS,    0u, 18000.0f, 0.70f,  0.00f }  /* Reserved LP_ADV order=0 */
};

const size_t k_phon_s40_driver_curve_count =
    sizeof(k_phon_s40_driver_curve) / sizeof(k_phon_s40_driver_curve[0]);
