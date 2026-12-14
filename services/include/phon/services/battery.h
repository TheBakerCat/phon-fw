/*
 * Phon S40 Firmware — 12-Point LiPo Telemetry & Low-Bat Detector (E4)
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_BATTERY_H
#define PHON_SERVICES_BATTERY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_BAT_LOW_WARN_15PCT          15u
#define PHON_BAT_CRIT_WARN_5PCT           5u

/* Charging flags byte (bits 3..4 reserved for Wave 1 crash flags in 0x01) */
#define PHON_BAT_FLAG_CHARGING           (1u << 0) /* 0x01: VBUS && !full */
#define PHON_BAT_FLAG_VBUS_PRESENT       (1u << 1) /* 0x02: USB-C VBUS detected */
#define PHON_BAT_FLAG_FULL_LATCHED       (1u << 2) /* 0x04: Charge termination reached */
#define PHON_BAT_FLAG_CHARGING_PLAYING   (1u << 5) /* 0x20: Charging while playing audio */

typedef enum {
    PHON_BAT_ALERT_NONE       = 0,
    PHON_BAT_ALERT_LOW_15PCT  = 1,
    PHON_BAT_ALERT_CRIT_5PCT  = 2
} phon_battery_alert_t;

typedef struct {
    uint8_t  percent_1pct;
    uint16_t terminal_mv;
    uint16_t vocv_mv;
    uint16_t est_load_ma;
    uint16_t remaining_min; /* Runtime min when discharging; time-to-full min when charging */
    uint8_t  charging_flags;
} phon_battery_telemetry_t;

void phon_battery_init(void);
phon_battery_alert_t phon_battery_feed_adc_sample(uint16_t vbat_raw, uint16_t vbg_raw,
                                                bool vbus_present, bool audio_active);
bool phon_battery_consume_low_alert(phon_battery_alert_t *out_alert);

uint8_t  phon_battery_get_percent_1pct(uint16_t *out_mv, bool *out_charging);
uint8_t  phon_battery_get_charging_flags(void);
uint16_t phon_battery_get_vocv_mv(void);
uint8_t  phon_battery_curve_lookup_1pct(uint16_t vocv_mv);

/* E4: Load-compensated remaining runtime / charge time & charging-while-playing */
uint16_t phon_battery_get_remaining_min(void);
uint16_t phon_battery_get_load_ma(void);
bool     phon_battery_is_charging_while_playing(void);
void     phon_battery_get_telemetry(phon_battery_telemetry_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_BATTERY_H */
