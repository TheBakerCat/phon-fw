/*
 * Haylou S40 Clean-Slate Open Firmware — Top-Level Headset Application
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_APP_HEADSET_APP_H
#define S40_APP_HEADSET_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Pre-RTOS early boot check: WDT arming, rescue chords, tentative boot guard */
void s40_early_boot(void);

/* Full headset subsystem initialization + S40_CUE_POWER_ON chime */
int s40_app_init(void);

/* Non-blocking periodic headset loop tick (reads s40_hal_uptime_ms()) */
void s40_app_tick(void);

/* Explicit timestamp step helper for deterministic time-warp testing */
void s40_app_tick_at(uint32_t now_ms);

/* Safe MaskROM DFU transition (plays blocking S40_CUE_DFU_OR_OTA then reboots) */
void s40_app_enter_maskrom_dfu(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_APP_HEADSET_APP_H */
