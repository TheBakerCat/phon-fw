#ifndef PHON_HAL_LED_H
#define PHON_HAL_LED_H

/*
 * Dual-Color Status LED HAL (Red = PC02, White = PB04 on Phon S40).
 *
 * Invariant: OFF state MUST place the pin in High-Z so neither channel bleeds
 * background glow or mixes red+white into pink.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_HAL_LED_PWM_MAX 10000u /* 100.00% duty (0..10000) */

/* Set raw Red and White LED states; false = strictly High-Z OFF. */
void phon_hal_led_set_raw(bool red_on, bool white_on);

/*
 * Set smooth hardware PWM intensity (0..10000) for Red and White LED channels.
 * Invariant: duty == 0 MUST disable PWM and place the pin in High-Z (zero bleed,
 * zero sleep lock); duty >= 10000 drives steady 2.4 mA HIGH without timer overhead.
 */
void phon_hal_led_set_pwm(uint16_t red_q10k, uint16_t white_q10k);

static inline void phon_hal_led_all_off(void)
{
    phon_hal_led_set_pwm(0u, 0u);
}

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_LED_H */
