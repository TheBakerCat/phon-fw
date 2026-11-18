/*
 * Haylou S40 Clean-Slate Open Firmware — 1% Battery Filter & Low-Bat Detector
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_BATTERY_H
#define S40_SERVICES_BATTERY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_BAT_LOW_WARN_15PCT  15u
#define S40_BAT_CRIT_WARN_5PCT   5u

typedef enum {
    S40_BAT_ALERT_NONE       = 0,
    S40_BAT_ALERT_LOW_15PCT  = 1,
    S40_BAT_ALERT_CRIT_5PCT  = 2
} s40_battery_alert_t;

void s40_battery_init(void);
s40_battery_alert_t s40_battery_feed_adc_sample(uint16_t vbat_raw, uint16_t vbg_raw,
                                                bool vbus_present, bool audio_active);
bool s40_battery_consume_low_alert(s40_battery_alert_t *out_alert);

uint8_t s40_battery_get_percent_1pct(uint16_t *out_mv, bool *out_charging);
uint8_t s40_battery_get_charging_flags(void);
uint16_t s40_battery_get_vocv_mv(void);
uint8_t s40_battery_curve_lookup_1pct(uint16_t vocv_mv);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_BATTERY_H */
