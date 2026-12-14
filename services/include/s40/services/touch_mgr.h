/*
 * Haylou S40 Clean-Slate Open Firmware — Right-Cup Capacitive Touch Manager (E2)
 *
 * Polls confirmed right-cup touch channel PB00 (P11_LPCTM0 ch 0), maintains
 * adaptive drift/moisture baseline with hysteresis, detects short tap / hold,
 * and drives seamless Palm-to-Transparency with media ducking and restore.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_TOUCH_MGR_H
#define S40_SERVICES_TOUCH_MGR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_TOUCH_LPCTMU_CH_RIGHT_CUP   0u    /* PB00 -> P11_LPCTM0 ch 0 */
#define S40_TOUCH_DEFAULT_PALM_HOLD_MS  300u
#define S40_TOUCH_DEFAULT_PALM_DUCK_PCT 80u

/* Touch flags matching GATT 0x20 byte [6] */
#define S40_TOUCH_FLAG_ENABLED          (1u << 0)
#define S40_TOUCH_FLAG_PALM_TRANS       (1u << 1)
#define S40_TOUCH_FLAG_TAP              (1u << 2)
#define S40_TOUCH_FLAG_PALM_DUCK_MEDIA  (1u << 3)
#define S40_TOUCH_FLAGS_DEFAULT         0x0Fu

typedef enum {
    S40_TOUCH_EVT_NONE       = 0,
    S40_TOUCH_EVT_SHORT_TAP  = 1,
    S40_TOUCH_EVT_LONG_HOLD  = 2,
    S40_TOUCH_EVT_PALM_START = 3,
    S40_TOUCH_EVT_PALM_END   = 4
} s40_touch_evt_t;

typedef struct {
    bool     enabled;
    bool     palm_trans_en;
    bool     tap_en;
    bool     palm_duck_media;
    uint8_t  palm_duck_pct; /* 0..100 */
    uint16_t palm_hold_ms;  /* 100..2000 */
} s40_touch_cfg_t;

typedef struct {
    uint16_t baseline_khz;
    uint16_t last_khz;
    int16_t  last_delta_khz;
    uint16_t press_thr_khz;
    bool     seeded;
    bool     touched;
    bool     palm_active;
    bool     moisture_recal;
    uint16_t recal_count;
} s40_touch_diag_t;

typedef void (*s40_touch_evt_cb_t)(s40_touch_evt_t evt);

void s40_touch_mgr_init(s40_touch_evt_cb_t cb);
int  s40_touch_mgr_set_cfg(const s40_touch_cfg_t *cfg);
void s40_touch_mgr_get_cfg(s40_touch_cfg_t *out_cfg);
uint8_t s40_touch_mgr_get_flags_byte(void);
void s40_touch_mgr_set_flags_byte(uint8_t flags, uint16_t palm_hold_ms, uint8_t palm_duck_pct);

/* Poll HAL PB00 LPCTM0 ch 0 and advance touch / palm FSM. */
s40_touch_evt_t s40_touch_mgr_tick(uint32_t now_ms);

/* Direct sample feed for deterministic host tests / simulation. */
s40_touch_evt_t s40_touch_mgr_feed_khz(uint16_t sample_khz, uint32_t now_ms);

bool s40_touch_mgr_is_palm_active(void);
void s40_touch_mgr_cancel_palm(bool restore_mode);
void s40_touch_mgr_get_diag(s40_touch_diag_t *out_diag);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_TOUCH_MGR_H */
