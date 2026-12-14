/*
 * Phon S40 Firmware — Smart ANC v2 & Fit Calibration Service
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_SMART_ANC_H
#define PHON_SERVICES_SMART_ANC_H

#include "phon/dsp/smart_anc_dsp.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHON_FIT_IDLE          = 0,
    PHON_FIT_CAPTURING_REF = 1,
    PHON_FIT_CHECKING      = 2,
    PHON_FIT_READY         = 3,
    PHON_FIT_NOISY_ENV     = 4,
    PHON_FIT_ANC_REQUIRED  = 5,
    PHON_FIT_REF_MISSING   = 6,
    PHON_FIT_ERROR         = 7
} phon_fit_status_state_t;

typedef enum {
    PHON_FIT_CMD_GET_STATUS   = 0,
    PHON_FIT_CMD_CAPTURE_REF  = 1,
    PHON_FIT_CMD_RUN_CHECK    = 2,
    PHON_FIT_CMD_SET_COMP_CFG = 3,
    PHON_FIT_CMD_RESET_REF    = 4
} phon_fit_cmd_action_t;

#define PHON_SMART_FLAG_QUIET_ACTIVE   (1u << 0)
#define PHON_SMART_FLAG_WIND_ACTIVE    (1u << 1)
#define PHON_SMART_FLAG_HOOD_ACTIVE    (1u << 2)
#define PHON_SMART_FLAG_HUM_ACTIVE     (1u << 3)
#define PHON_SMART_FLAG_SPEAK_ACTIVE   (1u << 4)
#define PHON_SMART_FLAG_FIT_COMP       (1u << 5)
#define PHON_SMART_FLAG_FIT_REF_VALID  (1u << 6)
#define PHON_SMART_FLAG_SHOCK_ACTIVE   (1u << 7)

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
} phon_smart_anc_telem_t;

typedef struct {
    uint8_t fit_state;
    bool    ref_valid;
    bool    comp_enabled;
    uint8_t max_boost_db_x10;
    uint8_t seal_l_pct;
    uint8_t seal_r_pct;
    int16_t leak_l_db_x10;
    int16_t leak_r_db_x10;
    uint8_t comp_l_db_x10;
    uint8_t comp_r_db_x10;
} phon_fit_calib_status_t;

int  phon_smart_anc_init(void);
bool phon_smart_anc_tick(uint32_t now_ms);
int  phon_smart_anc_set_cfg(const phon_smart_anc_cfg_t *cfg);
void phon_smart_anc_get_cfg(phon_smart_anc_cfg_t *out_cfg);
void phon_smart_anc_get_telem(phon_smart_anc_telem_t *out_telem);
void phon_smart_anc_on_anc_mode_changed(uint8_t anc_mode, bool wind_noise_cancel);
void phon_smart_anc_notify_head_shake(uint32_t now_ms, uint16_t holdoff_ms);
bool phon_smart_anc_is_head_shake_gated(uint32_t now_ms);

void phon_fit_calib_init(void);
int  phon_fit_calib_cmd(uint8_t action, bool comp_enabled, uint8_t max_boost_db_x10,
                       phon_fit_calib_status_t *out_status);
void phon_fit_calib_get_status(phon_fit_calib_status_t *out_status);
bool phon_fit_calib_is_running(void);
void phon_fit_calib_tick(uint32_t now_ms);
void phon_fit_calib_feed_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                const int16_t *rff, const int16_t *rfb, size_t frames);

bool phon_usb_smart_anc_cmd(const char *cmd, char *resp_buf, size_t resp_max, int *out_rc);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_SMART_ANC_H */
