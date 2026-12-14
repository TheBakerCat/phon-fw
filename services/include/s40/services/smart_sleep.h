/*
 * Haylou S40 Clean-Slate Open Firmware — 4-Tier Lay-Flat Smart Sleep & IMU Wear FSM (E3)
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
/* 0 = stay in Tier 2 LAYFLAT_STANDBY; Tier 3 P11_DEEP_SLEEP is opt-in via GATT 0x20 once PB01/PC04 wake is verified */
#define S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC   0u
#define S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG      62u

/* IMU feature flags matching GATT 0x20 byte [12] */
#define S40_IMU_FLAG_WEAR_EN            (1u << 0)
#define S40_IMU_FLAG_WEAR_PAUSE         (1u << 1)
#define S40_IMU_FLAG_WEAR_ANC           (1u << 2)
#define S40_IMU_FLAG_SHAKE_SPEAK_GATE   (1u << 3)
#define S40_IMU_FLAGS_MASK              0x0Fu
#define S40_IMU_FLAGS_DEFAULT           (S40_IMU_FLAG_WEAR_EN | S40_IMU_FLAG_SHAKE_SPEAK_GATE)

typedef enum {
    S40_PWR_ACTIVE          = 0,
    S40_PWR_LIGHT_IDLE      = 1,
    S40_PWR_LAYFLAT_STANDBY = 2,
    S40_PWR_P11_DEEP_SLEEP  = 3
} s40_power_tier_t;

typedef enum {
    S40_WEAR_UNKNOWN = 0,
    S40_WEAR_ON_HEAD = 1,
    S40_WEAR_ON_NECK = 2,
    S40_WEAR_ON_DESK = 3
} s40_wear_state_t;

typedef void (*s40_gesture_cb_t)(s40_gesture_t gesture);

int s40_smart_sleep_init(s40_gesture_cb_t cb);
void s40_smart_sleep_tick(uint32_t now_ms);
void s40_smart_sleep_notify_activity(uint32_t now_ms, bool audio_streaming, bool call_active);
void s40_smart_sleep_set_vbus_present(bool vbus_present);
int s40_smart_sleep_set_config(uint16_t idle_to_standby_sec,
                               uint16_t layflat_to_deep_sec,
                               uint8_t wom_threshold_mg,
                               uint8_t gestures_mask);
void s40_smart_sleep_get_config(uint16_t *out_idle_s, uint16_t *out_deep_s,
                                uint8_t *out_wom_mg, uint8_t *out_gestures_mask);

/* E3: Wear/posture, head-shake Speak-to-Chat gate, auto-off & PC01 power gating */
int s40_smart_sleep_set_imu_flags(uint8_t imu_flags, uint8_t auto_off_min);
uint8_t s40_smart_sleep_get_imu_flags(void);
uint8_t s40_smart_sleep_get_auto_off_min(void);
s40_wear_state_t s40_smart_sleep_get_wear_state(void);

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
