/*
 * Phon S40 Firmware — Bi-Color Red/White LED Manager (F2)
 *
 * Confirmed stock v1.0.3.0 hardware (board_cfg_hw_data @ 0x040AF815):
 *   Red = PC03 (IO_PORTC_03, BRIGHT_BY_HIGH), White = PB04 (IO_PORTB_04, BRIGHT_BY_HIGH),
 *   TWO_IO_TWO_LED layout.
 *
 * Distinct 4-mode behavior:
 *   - OFF_SILENT (0)    : Strictly OFF (High-Z) always.
 *   - MINIMAL (1)       : Stealth in normal connected use; Pairing, Low-Bat, Find-Me.
 *   - STANDARD (2)      : Subtle 80 ms / 5 s Connected pulse + Pairing, Low-Bat, Charging, Find-Me.
 *   - CHARGING_ONLY (3) : OFF on battery; Red while VBUS charging, White 3 s when full.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_LED_MGR_H
#define PHON_SERVICES_LED_MGR_H

#include <stdbool.h>
#include <stdint.h>

#include "phon/proto/gatt_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_LED_COLOR_BOTH              (PHON_LED_COLOR_RED | PHON_LED_COLOR_WHITE)

typedef enum {
    PHON_LED_PAT_IDLE        = 0,
    PHON_LED_PAT_CHARGING    = 1,
    PHON_LED_PAT_CHARGE_FULL = 2,
    PHON_LED_PAT_LOW_BATTERY = 3,
    PHON_LED_PAT_CRIT_BAT    = 4,
    PHON_LED_PAT_PAIRING     = 5,
    PHON_LED_PAT_FIND_ME     = 6,
    PHON_LED_PAT_CONNECTED   = 7,
    PHON_LED_PAT_PREVIEW     = 8,
    PHON_LED_PAT_FX          = 9
} phon_led_pattern_t;

typedef enum {
    PHON_LED_FX_NONE         = 0,
    PHON_LED_FX_POWER_ON     = 1, /* 720 ms warm dual-LED sunrise -> white dissolve */
    PHON_LED_FX_POWER_OFF    = 2, /* 560 ms calm red exhale to dark */
    PHON_LED_FX_CONNECTED    = 3, /* 540 ms crisp double pearl-white bloom */
    PHON_LED_FX_DISCONNECTED = 4, /* 460 ms gentle single white fade-out */
    PHON_LED_FX_ANC_ON       = 5, /* 420 ms deep calm white swell */
    PHON_LED_FX_ANC_TRANS    = 6, /* 440 ms airy double shimmer white */
    PHON_LED_FX_ANC_OFF      = 7, /* 320 ms soft downward white fade */
    PHON_LED_FX_AUDIO_MODE   = 8, /* 560 ms bi-color White <-> Red crossfade sweep */
    PHON_LED_FX_ACTION_ACK   = 9  /* 220 ms subtle micro-gleam for buttons/gestures */
} phon_led_fx_t;

typedef struct {
    uint8_t mode;           /* phon_led_mode_t (0..3) */
    uint8_t brightness_pct; /* 0..100 */
    uint8_t color_mask;     /* b0=red, b1=white (auto-healed to 0x03 if 0 when mode != OFF) */
} phon_led_cfg_t;

void phon_led_mgr_init(void);
int  phon_led_mgr_set_cfg(const phon_led_cfg_t *cfg);
int  phon_led_mgr_restore_cfg(const phon_led_cfg_t *cfg);
void phon_led_mgr_get_cfg(phon_led_cfg_t *out_cfg);
void phon_led_mgr_preview(void);
void phon_led_mgr_trigger_fx(phon_led_fx_t fx);

void phon_led_mgr_set_connected(bool connected);
void phon_led_mgr_set_pairing(bool active);
void phon_led_mgr_set_charging(bool vbus_present, bool full_latched, uint32_t now_ms);
void phon_led_mgr_set_low_battery(uint8_t level); /* 0=ok, 1=low15, 2=crit5 */
void phon_led_mgr_trigger_find_me(uint32_t now_ms, uint32_t duration_ms);
void phon_led_mgr_stop_find_me(void);
void phon_led_mgr_set_manual(bool active, bool red_on, bool white_on);
bool phon_led_mgr_is_manual(void);
void phon_led_mgr_force_off(void);

void phon_led_mgr_tick(uint32_t now_ms);

phon_led_pattern_t phon_led_mgr_get_active_pattern(void);
bool phon_led_mgr_is_animating(void);
void phon_led_mgr_get_raw_state(bool *out_red, bool *out_white);
void phon_led_mgr_get_pwm_state(uint16_t *out_red_q10k, uint16_t *out_white_q10k);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_LED_MGR_H */
