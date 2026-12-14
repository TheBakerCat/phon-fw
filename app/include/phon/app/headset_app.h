/*
 * Phon S40 Firmware — Top-Level Headset Application
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_APP_HEADSET_APP_H
#define PHON_APP_HEADSET_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Pre-RTOS early boot check: WDT arming, rescue chords, tentative boot guard */
void phon_early_boot(void);

/* Full headset subsystem initialization + PHON_CUE_POWER_ON chime */
int phon_app_init(void);

/* Non-blocking periodic headset loop tick (reads phon_hal_uptime_ms()) */
void phon_app_tick(void);

/* Explicit timestamp step helper for deterministic time-warp testing */
void phon_app_tick_at(uint32_t now_ms);

/* Safe MaskROM DFU transition (plays blocking PHON_CUE_DFU_OR_OTA then reboots) */
void phon_app_enter_maskrom_dfu(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_APP_HEADSET_APP_H */
