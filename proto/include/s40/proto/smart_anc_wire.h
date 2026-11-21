/*
 * Haylou S40 Clean-Slate Open Firmware — Smart ANC & Fit Calibration Wire Spec
 * Pure C11 / C++20 header (zero firmware-internal dependencies).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_PROTO_SMART_ANC_WIRE_H
#define S40_PROTO_SMART_ANC_WIRE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_SMART_ANC_CFG_WIRE_BYTES    24U
#define S40_SMART_ANC_TELEM_WIRE_BYTES  24U
#define S40_FIT_CALIB_CMD_WIRE_BYTES    4U
#define S40_FIT_CALIB_RSP_WIRE_BYTES    12U

typedef enum {
    S40_QUIET_MODE_MANUAL_GEEK = 0,
    S40_QUIET_MODE_DEEP        = 1,
    S40_QUIET_MODE_BALANCED    = 2,
    S40_QUIET_MODE_QUIET_ROOM  = 3,
    S40_QUIET_MODE_AUTO        = 4
} s40_quiet_room_mode_t;

typedef enum {
    S40_WIND_MODE_OFF        = 0,
    S40_WIND_MODE_AUTO       = 1,
    S40_WIND_MODE_MANUAL_CUT = 2
} s40_wind_mode_t;

typedef enum {
    S40_HOOD_MODE_OFF  = 0,
    S40_HOOD_MODE_AUTO = 1,
    S40_HOOD_MODE_ON   = 2
} s40_hood_mode_t;

typedef enum {
    S40_TRANS_PROFILE_NATURAL     = 0,
    S40_TRANS_PROFILE_VOICE_BOOST = 1,
    S40_TRANS_PROFILE_CUSTOM_GAIN = 2
} s40_trans_profile_t;

typedef enum {
    S40_FIT_ACT_GET_STATUS   = 0,
    S40_FIT_ACT_CAPTURE_REF  = 1,
    S40_FIT_ACT_RUN_CHECK    = 2,
    S40_FIT_ACT_SET_COMP_CFG = 3,
    S40_FIT_ACT_RESET_REF    = 4
} s40_fit_action_t;

typedef enum {
    S40_FIT_STATE_IDLE          = 0,
    S40_FIT_STATE_CAPTURING_REF = 1,
    S40_FIT_STATE_CHECKING      = 2,
    S40_FIT_STATE_READY         = 3,
    S40_FIT_STATE_NOISY_ENV     = 4,
    S40_FIT_STATE_ANC_REQUIRED  = 5,
    S40_FIT_STATE_REF_MISSING   = 6,
    S40_FIT_STATE_ERROR         = 7
} s40_fit_state_t;

#define S40_SMART_ANC_FLAG_QUIET_ACTIVE   (1U << 0)
#define S40_SMART_ANC_FLAG_WIND_ACTIVE    (1U << 1)
#define S40_SMART_ANC_FLAG_HOOD_ACTIVE    (1U << 2)
#define S40_SMART_ANC_FLAG_HUM_ACTIVE     (1U << 3)
#define S40_SMART_ANC_FLAG_SPEAK_ACTIVE   (1U << 4)
#define S40_SMART_ANC_FLAG_FIT_COMP       (1U << 5)
#define S40_SMART_ANC_FLAG_FIT_REF_VALID  (1U << 6)
#define S40_SMART_ANC_FLAG_SHOCK_ACTIVE   (1U << 7)

#define S40_FIT_RSP_FLAG_REF_VALID        (1U << 0)
#define S40_FIT_RSP_FLAG_COMP_ENABLED     (1U << 1)

typedef struct {
    uint8_t  quiet_room_mode;
    uint16_t manual_ff_q14;
    uint16_t manual_fb_q14;
    uint8_t  quiet_min_fb_pct;
    uint8_t  wind_mode;
    uint8_t  wind_sens;
    uint8_t  hood_mode;
    uint8_t  hood_sens;
    uint8_t  anti_shock_en;
    uint8_t  anti_shock_sens;
    uint8_t  hum_en;
    uint16_t hum_interval_ms;
    uint8_t  hum_max_boost_db_x10;
    uint8_t  hum_q_x10;
    uint8_t  trans_profile;
    uint16_t trans_gain_q14;
    uint8_t  speak_to_chat_en;
    uint8_t  speak_sens;
    uint8_t  speak_hold_s;
    uint8_t  speak_duck_pct;
} s40_smart_anc_wire_cfg_t;

typedef struct {
    uint16_t eff_ff_q14;
    uint16_t eff_fb_q14;
    int8_t   ambient_lf_db;
    int8_t   ambient_hf_db;
    uint8_t  wind_level_pct;
    uint8_t  hood_level_pct;
    uint16_t hum_freq_hz;
    uint8_t  hum_prominence_db_x10;
    uint8_t  state_flags;
    uint8_t  seal_l_pct;
    uint8_t  seal_r_pct;
    int16_t  leak_l_db_x10;
    int16_t  leak_r_db_x10;
    uint8_t  fit_comp_l_db_x10;
    uint8_t  fit_comp_r_db_x10;
    uint32_t dma_frames;
} s40_smart_anc_wire_telem_t;

typedef struct {
    uint8_t fit_state;
    uint8_t flags;
    uint8_t max_boost_db_x10;
    uint8_t seal_l_pct;
    uint8_t seal_r_pct;
    uint8_t reserved;
    int16_t leak_l_db_x10;
    int16_t leak_r_db_x10;
    uint8_t comp_l_db_x10;
    uint8_t comp_r_db_x10;
} s40_fit_calib_wire_rsp_t;

#ifdef __cplusplus
}
#endif

#endif /* S40_PROTO_SMART_ANC_WIRE_H */
