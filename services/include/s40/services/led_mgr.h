/*
 * Haylou S40 Clean-Slate Open Firmware — Bi-Color Red/White LED Manager (F2)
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
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_LED_MGR_H
#define S40_SERVICES_LED_MGR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_LED_COLOR_RED               (1u << 0)
#define S40_LED_COLOR_WHITE             (1u << 1)
#define S40_LED_COLOR_BOTH              (S40_LED_COLOR_RED | S40_LED_COLOR_WHITE)

/* LED mode enum matching GATT 0x20 byte [9] */
typedef enum {
    S40_LED_MODE_OFF_SILENT    = 0, /* Full silent: strictly OFF always */
    S40_LED_MODE_MINIMAL       = 1, /* Stealth in use; pairing, low-bat, find-me */
    S40_LED_MODE_STANDARD      = 2, /* 5s connected pulse + alerts + charging/full */
    S40_LED_MODE_CHARGING_ONLY = 3  /* OFF on battery; VBUS charging/full only */
} s40_led_mode_t;

typedef enum {
    S40_LED_PAT_IDLE        = 0,
    S40_LED_PAT_CHARGING    = 1,
    S40_LED_PAT_CHARGE_FULL = 2,
    S40_LED_PAT_LOW_BATTERY = 3,
    S40_LED_PAT_CRIT_BAT    = 4,
    S40_LED_PAT_PAIRING     = 5,
    S40_LED_PAT_FIND_ME     = 6,
    S40_LED_PAT_CONNECTED   = 7,
    S40_LED_PAT_PREVIEW     = 8,
    S40_LED_PAT_FX          = 9
} s40_led_pattern_t;

typedef enum {
    S40_LED_FX_NONE         = 0,
    S40_LED_FX_POWER_ON     = 1, /* 720 ms warm dual-LED sunrise -> white dissolve */
    S40_LED_FX_POWER_OFF    = 2, /* 560 ms calm red exhale to dark */
    S40_LED_FX_CONNECTED    = 3, /* 540 ms crisp double pearl-white bloom */
    S40_LED_FX_DISCONNECTED = 4, /* 460 ms gentle single white fade-out */
    S40_LED_FX_ANC_ON       = 5, /* 420 ms deep calm white swell */
    S40_LED_FX_ANC_TRANS    = 6, /* 440 ms airy double shimmer white */
    S40_LED_FX_ANC_OFF      = 7, /* 320 ms soft downward white fade */
    S40_LED_FX_AUDIO_MODE   = 8, /* 560 ms bi-color White <-> Red crossfade sweep */
    S40_LED_FX_ACTION_ACK   = 9  /* 220 ms subtle micro-gleam for buttons/gestures */
} s40_led_fx_t;

typedef struct {
    uint8_t mode;           /* s40_led_mode_t (0..3) */
    uint8_t brightness_pct; /* 0..100 */
    uint8_t color_mask;     /* b0=red, b1=white (auto-healed to 0x03 if 0 when mode != OFF) */
} s40_led_cfg_t;

void s40_led_mgr_init(void);
int  s40_led_mgr_set_cfg(const s40_led_cfg_t *cfg);
int  s40_led_mgr_restore_cfg(const s40_led_cfg_t *cfg);
void s40_led_mgr_get_cfg(s40_led_cfg_t *out_cfg);
void s40_led_mgr_preview(void);
void s40_led_mgr_trigger_fx(s40_led_fx_t fx);

void s40_led_mgr_set_connected(bool connected);
void s40_led_mgr_set_pairing(bool active);
void s40_led_mgr_set_charging(bool vbus_present, bool full_latched, uint32_t now_ms);
void s40_led_mgr_set_low_battery(uint8_t level); /* 0=ok, 1=low15, 2=crit5 */
void s40_led_mgr_trigger_find_me(uint32_t now_ms, uint32_t duration_ms);
void s40_led_mgr_stop_find_me(void);
void s40_led_mgr_set_manual(bool active, bool red_on, bool white_on);
bool s40_led_mgr_is_manual(void);
void s40_led_mgr_force_off(void);

void s40_led_mgr_tick(uint32_t now_ms);

s40_led_pattern_t s40_led_mgr_get_active_pattern(void);
bool s40_led_mgr_is_animating(void);
void s40_led_mgr_get_raw_state(bool *out_red, bool *out_white);
void s40_led_mgr_get_pwm_state(uint16_t *out_red_q10k, uint16_t *out_white_q10k);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_LED_MGR_H */
