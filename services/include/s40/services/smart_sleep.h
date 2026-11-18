/*
 * Haylou S40 Clean-Slate Open Firmware — 4-Tier Lay-Flat Smart Sleep FSM
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_SMART_SLEEP_H
#define S40_SERVICES_SMART_SLEEP_H

#include "s40/dsp/head_gestures.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC   60u
#define S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC   1800u
#define S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG      62u

typedef enum {
    S40_PWR_ACTIVE          = 0,
    S40_PWR_LIGHT_IDLE      = 1,
    S40_PWR_LAYFLAT_STANDBY = 2,
    S40_PWR_P11_DEEP_SLEEP  = 3
} s40_power_tier_t;

typedef void (*s40_gesture_cb_t)(s40_gesture_t gesture);

int s40_smart_sleep_init(s40_gesture_cb_t cb);
void s40_smart_sleep_tick(uint32_t now_ms);
void s40_smart_sleep_notify_activity(uint32_t now_ms, bool audio_streaming, bool call_active);
int s40_smart_sleep_set_config(uint16_t idle_to_standby_sec,
                               uint16_t layflat_to_deep_sec,
                               uint8_t wom_threshold_mg,
                               uint8_t gestures_mask);

s40_power_tier_t s40_smart_sleep_get_tier(void);
uint8_t s40_smart_sleep_get_gestures_mask(void);
uint8_t s40_smart_sleep_get_imu_status_byte(void);
int s40_smart_sleep_get_detected_int_pin(void);

/* Releases PC03 power hold and cuts PC01 IMU rail via HAL (0.0 uA off-state) */
void s40_smart_sleep_hard_poweroff(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_SMART_SLEEP_H */
