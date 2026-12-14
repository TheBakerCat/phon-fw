#ifndef PHON_BSP_BOARD_H
#define PHON_BSP_BOARD_H

/*
 * Phon S40 Board Initialization & Pre-OS Anti-Brick Escape Check
 */

#include "phon/bsp/adkey.h"
#include "phon/bsp/board_pins.h"
#include "phon/bsp/led_probe.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Arms non-maskable 8s P11 hardware watchdog reset, samples PB01 ADKEY + VBUS,
 * and jumps straight to MaskROM USB ISP DFU if [ANC] + VBUS is held.
 * Returns the sampled early PB01 key mask (e.g. PHON_CHORD_ANC_PLUS_VOLDOWN).
 */
uint32_t phon_bsp_early_rescue_check(void);

/*
 * Latches PC03 power hold HIGH, places PA05/PA06 and all 11 unmapped pins in
 * High-Z (leaving PC07 untouched), enables PB01 ADKEY + PC04 wake + PC01 IMU
 * rail + PB03/PB02 I2C0, and initializes dual-buck DCDC (mode 6) + <= 20 mA charger.
 */
int phon_bsp_init(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_BSP_BOARD_H */
