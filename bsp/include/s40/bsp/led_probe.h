#ifndef S40_BSP_LED_PROBE_H
#define S40_BSP_LED_PROBE_H

/*
 * Haylou S40 Safe Interactive LED Pin Discovery Probe
 *
 * Strictly restricts 2.4 mA current-limited test pulses to verified unmapped
 * candidate GPIOs (PC02 first, then PA00, PB00, PB04, PC00, PC05, PC06, PD00,
 * PD01, PD05, PD06) and always restores S40_GPIO_HIGHZ immediately.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_LED_PROBE_CANDIDATE_COUNT   11u
#define S40_LED_PROBE_PULSE_MS          60u

void           s40_led_probe_reset(void);
bool           s40_led_probe_is_pin_safe(int pin);
const uint8_t *s40_led_probe_candidates(size_t *out_count);

/*
 * Pulses the requested safe candidate pin (or advances through the 11 safe
 * candidates starting with PC02 when pin_or_neg1_for_next == -1) via
 * S40_GPIO_OUT_HIGH_2MA4 -> S40_GPIO_OUT_LOW_2MA4 -> S40_GPIO_HIGHZ.
 *
 * Returns the pulsed GPIO number (>= 0) on success, or S40_ERR_ARG (-22) if
 * the requested pin is forbidden/mapped (PC07, PC03, PC01, PB01..03, ADC0..4).
 */
int s40_led_probe_step(int pin_or_neg1_for_next, char *report_out, size_t max_len);

#ifdef __cplusplus
}
#endif

#endif /* S40_BSP_LED_PROBE_H */
