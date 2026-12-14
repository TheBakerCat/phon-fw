#ifndef PHON_HAL_TOUCH_H
#define PHON_HAL_TOUCH_H

/*
 * Capacitive Touch HAL (P11 LPCTM0 oscillator readout).
 * Confirmed on Phon S40 (HW-1): PB00 = LPCTM0 channel 0 (idle ~1221 kHz,
 * palm cover ~808 kHz, delta ~413 kHz).
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Reads current LPCTM0 oscillator frequency in kHz for the given channel.
 * Returns true on valid reading (*out_khz updated), false if unavailable.
 */
bool phon_hal_touch_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_TOUCH_H */
