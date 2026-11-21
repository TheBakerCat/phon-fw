/*
 * Haylou S40 Clean-Slate Open Firmware — Factory Hybrid ANC & Transparency Mgr
 *
 * Verifies factory ANCIF (0x1FE000, v0x7081 -> 0x7082 +2 mic gain RAM migration,
 * mic_cmp_en = 0 VM ID 8 guard) and ANCIF1 (0x1FE100, v0x00A4), and drives
 * s40_hal_anc_apply across OFF, ON [MILD/MOD/DEEP], TRANSPARENCY, and ADAPTIVE.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/anc_mgr.h"
#include "s40/services/ota_dualbank.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

_Static_assert(ANC_DUT_MIC_CMP_GAIN_ENABLE == 0,
               "ANC_DUT_MIC_CMP_GAIN_ENABLE must be 0 on S40 to protect VM ID 8");

#define S40_ANC_DB_HEAD_LEN         20u
#define S40_ANCIF_GROUP_TYPE        0x9881u
#define S40_ANCIF1_GROUP_TYPE       0x98C1u
#define S40_ANC_GAINS_VER_S40_STOCK 0x7081u
#define S40_ANC_GAINS_VER_SDK       0x7082u
#define S40_ANC_COEFF_VER_SDK       0x00A4u

#define S40_ANCIF_OFF_VERSION       20u
#define S40_ANCIF_OFF_L_FFMIC_GAIN  23u
#define S40_ANCIF_OFF_L_FBMIC_GAIN  24u
#define S40_ANCIF_OFF_R_FFMIC_GAIN  25u
#define S40_ANCIF_OFF_R_FBMIC_GAIN  26u
#define S40_ANCIF_OFF_MIC_CMP_EN    (20u + 146u)

#define S40_SDK_ANC_OFF             1u
#define S40_SDK_ANC_ON              2u
#define S40_SDK_ANC_TRANSPARENCY    3u

typedef struct {
    bool            initialized;
    s40_anc_mode_t  mode;
    s40_anc_depth_t depth;
    bool            wind_noise_cancel;
    uint16_t        fade_gain_q14;
    int             gains_result;
    uint8_t         migrated_ancif[S40_ANCIF_FLASH_BYTES];
} s40_anc_state_t;

static s40_anc_state_t g_anc = {
    .initialized       = false,
    .mode              = S40_ANC_OFF,
    .depth             = S40_ANC_DEPTH_DEEP,
    .wind_noise_cancel = false,
    .fade_gain_q14     = S40_ANC_GAIN_Q14_OFF
};

static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int s40_anc_verify_and_migrate_gains(uint8_t *ancif_256b)
{
    if (ancif_256b == NULL) {
        return S40_ERR_ARG;
    }

    uint32_t total_len    = rd_le32(&ancif_256b[0]);
    uint16_t expected_crc = rd_le16(&ancif_256b[4]);
    uint16_t group_type   = rd_le16(&ancif_256b[6]);
    uint16_t group_len    = rd_le16(&ancif_256b[8]);

    if (total_len != (S40_ANCIF_FLASH_BYTES - 4u) ||
        group_type != S40_ANCIF_GROUP_TYPE ||
        group_len != (total_len - 6u) ||
        memcmp(&ancif_256b[10], "ANCGAIN01\0", 10u) != 0) {
        return S40_ERR_ARG;
    }
    if (s40_crc16_xmodem(&ancif_256b[6], total_len - 2u) != expected_crc) {
        return S40_ERR_CRC;
    }

    uint16_t ver = rd_le16(&ancif_256b[S40_ANCIF_OFF_VERSION]);
    if (ver != S40_ANC_GAINS_VER_S40_STOCK && ver != S40_ANC_GAINS_VER_SDK) {
        return S40_ERR_NOSUP;
    }

    if (ver == S40_ANC_GAINS_VER_S40_STOCK) {
        /* SDK 0x7081 microphone indices 0–6 migrate to 2–8. */
        for (size_t offset = S40_ANCIF_OFF_L_FFMIC_GAIN; offset <= S40_ANCIF_OFF_R_FBMIC_GAIN; ++offset) {
            if (ancif_256b[offset] > 6u) { return S40_ERR_ARG; }
        }
        ancif_256b[S40_ANCIF_OFF_L_FFMIC_GAIN] = (uint8_t)(ancif_256b[S40_ANCIF_OFF_L_FFMIC_GAIN] + 2u);
        ancif_256b[S40_ANCIF_OFF_L_FBMIC_GAIN] = (uint8_t)(ancif_256b[S40_ANCIF_OFF_L_FBMIC_GAIN] + 2u);
        ancif_256b[S40_ANCIF_OFF_R_FFMIC_GAIN] = (uint8_t)(ancif_256b[S40_ANCIF_OFF_R_FFMIC_GAIN] + 2u);
        ancif_256b[S40_ANCIF_OFF_R_FBMIC_GAIN] = (uint8_t)(ancif_256b[S40_ANCIF_OFF_R_FBMIC_GAIN] + 2u);
        ancif_256b[S40_ANCIF_OFF_VERSION]      = (uint8_t)(S40_ANC_GAINS_VER_SDK & 0xFFu);
        ancif_256b[S40_ANCIF_OFF_VERSION + 1u] = (uint8_t)(S40_ANC_GAINS_VER_SDK >> 8u);
    }

    ancif_256b[S40_ANCIF_OFF_MIC_CMP_EN] = 0u;
    return S40_OK;
}

int s40_anc_verify_coeff_partition(const uint8_t *ancif1_buf, size_t len)
{
    if (ancif1_buf == NULL || len < (S40_ANC_DB_HEAD_LEN + 4u)) {
        return S40_ERR_ARG;
    }
    uint32_t total_len = rd_le32(&ancif1_buf[0]);
    if (total_len < 20u || total_len > S40_ANCIF1_FLASH_MAX_BYTES - 4u ||
        (size_t)total_len > len - 4u) {
        return S40_ERR_ARG;
    }

    uint16_t expected_crc = rd_le16(&ancif1_buf[4]);
    uint16_t group_type   = rd_le16(&ancif1_buf[6]);
    uint16_t group_len    = rd_le16(&ancif1_buf[8]);
    if (group_type != S40_ANCIF1_GROUP_TYPE || group_len != (total_len - 6u) ||
        memcmp(&ancif1_buf[10], "ANCCOEF01\0", 10u) != 0) {
        return S40_ERR_ARG;
    }
    if (s40_crc16_xmodem(&ancif1_buf[6], total_len - 2u) != expected_crc) {
        return S40_ERR_CRC;
    }

    uint16_t coeff_ver = rd_le16(&ancif1_buf[20]);
    uint16_t scene_cnt = rd_le16(&ancif1_buf[22]);
    if (coeff_ver != S40_ANC_COEFF_VER_SDK || scene_cnt == 0u) {
        return S40_ERR_NOSUP;
    }
    return S40_OK;
}

int s40_anc_mgr_init(void)
{
    g_anc.mode              = S40_ANC_OFF;
    g_anc.depth             = S40_ANC_DEPTH_DEEP;
    g_anc.wind_noise_cancel = false;
    g_anc.fade_gain_q14     = S40_ANC_GAIN_Q14_OFF;

    g_anc.initialized = true;
    s40_anc_diag_t diag;
    s40_anc_get_diagnostics(&diag);
    if (diag.gains_db.result == S40_OK && diag.coeff_layout_result == S40_OK) {
        (void)s40_hal_anc_load_factory(g_anc.migrated_ancif + S40_ANC_DB_HEAD_LEN,
                                     diag.gains_db.payload_size, &diag.coeff_layout);
    }
    return S40_OK;
}

static int s40_anc_check_factory_coefficients(void)
{
    uint8_t chunk[128];
    if (s40_hal_flash_read(S40_FLASH_ANCIF1_ADDR, chunk, 24u) != S40_OK) {
        return S40_ERR_IO;
    }
    const uint32_t total_len = rd_le32(chunk);
    if (total_len < 20u || total_len > S40_ANCIF1_FLASH_MAX_BYTES - 4u ||
        rd_le16(&chunk[6]) != S40_ANCIF1_GROUP_TYPE ||
        rd_le16(&chunk[8]) != total_len - 6u ||
        memcmp(&chunk[10], "ANCCOEF01\0", 10u) != 0) {
        return S40_ERR_ARG;
    }

    const uint16_t expected_crc = rd_le16(&chunk[4]);
    const uint16_t version = rd_le16(&chunk[20]);
    const uint16_t scene_count = rd_le16(&chunk[22]);
    uint16_t crc = 0u;
    uint32_t offset = 6u;
    const uint32_t end = total_len + 4u;
    while (offset < end) {
        const uint32_t remaining = end - offset;
        const uint32_t take = remaining < sizeof(chunk) ? remaining : sizeof(chunk);
        s40_hal_wdt_kick();
        if (s40_hal_flash_read(S40_FLASH_ANCIF1_ADDR + offset, chunk, take) != S40_OK) {
            return S40_ERR_IO;
        }
        crc = s40_crc16_xmodem_update(crc, chunk, take);
        offset += take;
        if (offset < end) {
            s40_hal_delay_ms(10u);
        }
    }
    if (crc != expected_crc) { return S40_ERR_CRC; }
    return version == S40_ANC_COEFF_VER_SDK && scene_count != 0u ? S40_OK : S40_ERR_NOSUP;
}

void s40_anc_get_diagnostics(s40_anc_diag_t *diag)
{
    if (diag == NULL) { return; }
    /* Recheck flash immediately before passing the record to the SDK DB reader. */
    g_anc.gains_result = s40_hal_flash_read(S40_FLASH_ANCIF_ADDR, g_anc.migrated_ancif,
                                            S40_ANCIF_FLASH_BYTES);
    if (g_anc.gains_result == S40_OK) {
        g_anc.gains_result = s40_anc_verify_and_migrate_gains(g_anc.migrated_ancif);
    }
    diag->gains_result = g_anc.gains_result;
    diag->coefficients_result = s40_anc_check_factory_coefficients();
    diag->backend_ready = s40_hal_anc_backend_ready();
    s40_hal_anc_vfs_probe(false, &diag->gains_vfs);
    s40_hal_anc_vfs_probe(true, &diag->coefficients_vfs);
    diag->gains_db = (s40_anc_db_record_t){ .result = diag->gains_result };
    diag->coefficients_db = (s40_anc_db_record_t){ .result = diag->coefficients_result };
    if (diag->gains_result == S40_OK) {
        s40_hal_anc_db_probe(false, &diag->gains_vfs, &diag->gains_db);
    }
    const uint8_t *coefficients = NULL;
    if (diag->coefficients_result == S40_OK) {
        coefficients = s40_hal_anc_db_probe(true, &diag->coefficients_vfs, &diag->coefficients_db);
    }
    diag->coeff_layout = (s40_anc_coeff_layout_t){ .scene = 0u };
    diag->coeff_layout_result = coefficients == NULL ? diag->coefficients_db.result :
        s40_anc_check_coeff_layout(coefficients, diag->coefficients_db.payload_size,
                                  &diag->coeff_layout);
}

int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind_noise_cancel)
{
    if (!g_anc.initialized) {
        (void)s40_anc_mgr_init();
    }
    if ((int)mode < (int)S40_ANC_OFF || (int)mode > (int)S40_ANC_ADAPTIVE ||
        (int)depth < (int)S40_ANC_DEPTH_MILD || (int)depth > (int)S40_ANC_DEPTH_DEEP) {
        return S40_ERR_ARG;
    }

    uint8_t  sdk_mode   = S40_SDK_ANC_OFF;
    uint16_t target_q14 = S40_ANC_GAIN_Q14_OFF;
    bool     adaptive   = false;

    if (mode == S40_ANC_ON) {
        sdk_mode = S40_SDK_ANC_ON;
        target_q14 = (depth == S40_ANC_DEPTH_MILD)
                         ? S40_ANC_GAIN_Q14_MILD
                         : ((depth == S40_ANC_DEPTH_MODERATE) ? S40_ANC_GAIN_Q14_MODERATE
                                                              : S40_ANC_GAIN_Q14_DEEP);
    } else if (mode == S40_ANC_TRANSPARENCY) {
        sdk_mode   = S40_SDK_ANC_TRANSPARENCY;
        target_q14 = S40_ANC_GAIN_Q14_DEEP;
    } else if (mode == S40_ANC_ADAPTIVE) {
        sdk_mode   = S40_SDK_ANC_ON;
        target_q14 = S40_ANC_GAIN_Q14_DEEP;
        adaptive   = true;
    }

    uint16_t wind_q14 = (mode != S40_ANC_OFF && wind_noise_cancel)
                            ? S40_ANC_GAIN_Q14_MODERATE
                            : S40_ANC_GAIN_Q14_DEEP;
    int rc = s40_hal_anc_apply(sdk_mode, target_q14, wind_q14, adaptive);
    if (rc != S40_OK && rc != S40_ERR_NOSUP) {
        return rc;
    }

    g_anc.mode              = mode;
    g_anc.depth             = depth;
    g_anc.wind_noise_cancel = (mode != S40_ANC_OFF) ? wind_noise_cancel : false;
    g_anc.fade_gain_q14     = target_q14;
    return S40_OK;
}

s40_anc_mode_t s40_anc_get_mode(void) { return g_anc.mode; }
s40_anc_depth_t s40_anc_get_depth(void) { return g_anc.depth; }
bool s40_anc_get_wind_noise_cancel(void) { return g_anc.wind_noise_cancel; }
uint16_t s40_anc_get_fade_gain_q14(void) { return g_anc.fade_gain_q14; }
