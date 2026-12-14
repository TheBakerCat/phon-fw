/*
 * ICM-42607-P / ICM-42670-P 16-Byte FIFO Reader & S40 Earcup Frame Transform
 */

#include "icm42607p_priv.h"
#include "phon/hal/types.h"

void phon_icm_transform_raw(const int16_t acc_raw[3], const int16_t gyro_raw[3],
                           bool has_gyro, uint32_t timestamp_ms,
                           phon_icm_sample_t *out_sample)
{
    if (out_sample == NULL || acc_raw == NULL) {
        return;
    }
    const float k_acc_scale  = 1.0f / 2048.0f;     /* +-16g */
    const float k_gyro_scale = 2000.0f / 32768.0f; /* +-2000 dps */

    /* S40 earcup mounting matrix: -X=Up, -Y=Forward, -Z=Right */
    out_sample->acc_up_g     = -(float)acc_raw[0] * k_acc_scale;
    out_sample->acc_fwd_g    = -(float)acc_raw[1] * k_acc_scale;
    out_sample->acc_right_g  = -(float)acc_raw[2] * k_acc_scale;
    out_sample->timestamp_ms = timestamp_ms;

    if (has_gyro && gyro_raw != NULL) {
        out_sample->gyro_yaw_dps   = -(float)gyro_raw[0] * k_gyro_scale;
        out_sample->gyro_roll_dps  = -(float)gyro_raw[1] * k_gyro_scale;
        out_sample->gyro_pitch_dps = -(float)gyro_raw[2] * k_gyro_scale;
        out_sample->has_gyro       = true;
    } else {
        out_sample->gyro_yaw_dps   = 0.0f;
        out_sample->gyro_roll_dps  = 0.0f;
        out_sample->gyro_pitch_dps = 0.0f;
        out_sample->has_gyro       = false;
    }
}

int phon_icm_read_fifo(phon_icm_sample_t *out_samples, size_t max_samples,
                      uint32_t now_ms, size_t *out_count)
{
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (!g_phon_icm.online || out_samples == NULL || max_samples == 0u) {
        return PHON_ERR_ARG;
    }

    uint8_t prev_pwr = 0u;
    if (phon_icm_mclk_acquire(&prev_pwr) != PHON_OK) {
        return PHON_ERR_IO;
    }

    uint8_t cnt_le[2] = {0u, 0u};
    if (phon_icm_reg_read_burst(PHON_ICM_REG_FIFO_COUNTH, cnt_le, 2u) != PHON_OK) {
        (void)phon_icm_mclk_release(prev_pwr);
        return PHON_ERR_IO;
    }

    uint16_t orig_cnt = (uint16_t)((uint16_t)cnt_le[0] | ((uint16_t)cnt_le[1] << 8));
    uint16_t pkt_cnt  = (orig_cnt > max_samples) ? (uint16_t)max_samples : orig_cnt;

    uint32_t step_us = 10000u;
    if (g_phon_icm.rate_mode == PHON_ICM_RATE_400HZ) {
        step_us = 2500u;
    } else if (g_phon_icm.rate_mode == PHON_ICM_RATE_12P5HZ) {
        step_us = 80000u;
    }

    size_t valid = 0u;
    for (uint16_t i = 0u; i < pkt_cnt; i++) {
        uint8_t pkt[16];
        if (phon_icm_reg_read_burst(PHON_ICM_REG_FIFO_DATA, pkt, 16u) != PHON_OK) {
            (void)phon_icm_reg_write_u8(PHON_ICM_REG_SIGNAL_PATH_RESET, 0x04u);
            (void)phon_icm_mclk_release(prev_pwr);
            return PHON_ERR_IO;
        }
        if ((pkt[0] & 0x80u) != 0u || (pkt[0] & 0x40u) == 0u) {
            continue;
        }
        const int16_t acc[3] = {
            (int16_t)((uint16_t)pkt[1] | ((uint16_t)pkt[2] << 8)),
            (int16_t)((uint16_t)pkt[3] | ((uint16_t)pkt[4] << 8)),
            (int16_t)((uint16_t)pkt[5] | ((uint16_t)pkt[6] << 8))
        };
        const bool has_gyro = (pkt[0] & 0x20u) != 0u;
        const int16_t gyro[3] = {
            (int16_t)((uint16_t)pkt[7]  | ((uint16_t)pkt[8]  << 8)),
            (int16_t)((uint16_t)pkt[9]  | ((uint16_t)pkt[10] << 8)),
            (int16_t)((uint16_t)pkt[11] | ((uint16_t)pkt[12] << 8))
        };
        const uint32_t off_ms = ((uint32_t)(orig_cnt - 1u - i) * step_us) / 1000u;
        const uint32_t ts_ms  = (now_ms >= off_ms) ? (now_ms - off_ms) : 0u;
        phon_icm_transform_raw(acc, gyro, has_gyro, ts_ms, &out_samples[valid++]);
    }

    (void)phon_icm_mclk_release(prev_pwr);
    if (out_count != NULL) {
        *out_count = valid;
    }
    return PHON_OK;
}
