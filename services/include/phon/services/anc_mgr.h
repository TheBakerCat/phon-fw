/*
 * Phon S40 Firmware — Factory Hybrid ANC & Transparency Mgr
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_ANC_MGR_H
#define PHON_SERVICES_ANC_MGR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "phon/hal/audio_hw.h"
#include "phon/proto/gatt_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Safety invariant: never read VM ID 8 as 20-byte mic_cmp struct on S40 */
#ifndef ANC_DUT_MIC_CMP_GAIN_ENABLE
#define ANC_DUT_MIC_CMP_GAIN_ENABLE     0
#endif

#define PHON_ANCIF_FLASH_BYTES           256u
#define PHON_ANCIF1_FLASH_MAX_BYTES      3840u

typedef struct {
    int gains_result;
    int coefficients_result;
    bool backend_ready;
    phon_anc_vfs_record_t gains_vfs;
    phon_anc_vfs_record_t coefficients_vfs;
    phon_anc_db_record_t gains_db;
    phon_anc_db_record_t coefficients_db;
    int coeff_layout_result;
    phon_anc_coeff_layout_t coeff_layout;
} phon_anc_diag_t;

int phon_anc_mgr_init(void);
void phon_anc_get_diagnostics(phon_anc_diag_t *diag);
int phon_anc_verify_and_migrate_gains(uint8_t *ancif_256b);
int phon_anc_verify_coeff_partition(const uint8_t *ancif1_buf, size_t len);
int phon_anc_check_coeff_layout(const uint8_t *payload, size_t len, phon_anc_coeff_layout_t *layout);

int phon_anc_set_mode(phon_anc_mode_t mode, phon_anc_depth_t depth, bool wind_noise_cancel);
int phon_anc_set_mode_raw(phon_anc_mode_t mode, phon_anc_depth_t depth, bool wind_noise_cancel);
void phon_anc_sync_wind_flag(bool enabled);
phon_anc_mode_t phon_anc_get_mode(void);
phon_anc_depth_t phon_anc_get_depth(void);
bool phon_anc_get_wind_noise_cancel(void);
uint16_t phon_anc_get_fade_gain_q14(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_ANC_MGR_H */
