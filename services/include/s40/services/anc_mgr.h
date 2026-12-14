/*
 * Haylou S40 Clean-Slate Open Firmware — Factory Hybrid ANC & Transparency Mgr
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_ANC_MGR_H
#define S40_SERVICES_ANC_MGR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "s40/hal/audio_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Safety invariant: never read VM ID 8 as 20-byte mic_cmp struct on S40 */
#ifndef ANC_DUT_MIC_CMP_GAIN_ENABLE
#define ANC_DUT_MIC_CMP_GAIN_ENABLE     0
#endif

#define S40_ANCIF_FLASH_BYTES           256u
#define S40_ANCIF1_FLASH_MAX_BYTES      3840u

#define S40_ANC_GAIN_Q14_OFF            0x0000u
#define S40_ANC_GAIN_Q14_MILD           0x2000u /* 8192 (50%) */
#define S40_ANC_GAIN_Q14_MODERATE       0x3000u /* 12288 (75%) */
#define S40_ANC_GAIN_Q14_DEEP           0x4000u /* 16384 (100%) */

typedef enum {
    S40_ANC_OFF          = 0,
    S40_ANC_ON           = 1,
    S40_ANC_TRANSPARENCY = 2,
    S40_ANC_ADAPTIVE     = 3
} s40_anc_mode_t;

typedef enum {
    S40_ANC_DEPTH_MILD     = 1,
    S40_ANC_DEPTH_MODERATE = 2,
    S40_ANC_DEPTH_DEEP     = 3
} s40_anc_depth_t;

typedef struct {
    int gains_result;
    int coefficients_result;
    bool backend_ready;
    s40_anc_vfs_record_t gains_vfs;
    s40_anc_vfs_record_t coefficients_vfs;
    s40_anc_db_record_t gains_db;
    s40_anc_db_record_t coefficients_db;
    int coeff_layout_result;
    s40_anc_coeff_layout_t coeff_layout;
} s40_anc_diag_t;

int s40_anc_mgr_init(void);
void s40_anc_get_diagnostics(s40_anc_diag_t *diag);
int s40_anc_verify_and_migrate_gains(uint8_t *ancif_256b);
int s40_anc_verify_coeff_partition(const uint8_t *ancif1_buf, size_t len);
int s40_anc_check_coeff_layout(const uint8_t *payload, size_t len, s40_anc_coeff_layout_t *layout);

int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind_noise_cancel);
int s40_anc_set_mode_raw(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind_noise_cancel);
void s40_anc_sync_wind_flag(bool enabled);
s40_anc_mode_t s40_anc_get_mode(void);
s40_anc_depth_t s40_anc_get_depth(void);
bool s40_anc_get_wind_noise_cancel(void);
uint16_t s40_anc_get_fade_gain_q14(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_ANC_MGR_H */
