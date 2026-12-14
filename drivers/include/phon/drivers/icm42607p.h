#ifndef PHON_DRIVERS_ICM42607P_H
#define PHON_DRIVERS_ICM42607P_H

/*
 * TDK InvenSense ICM-42607-P (0x60) / ICM-42670-P (0x67) 6-Axis IMU Driver
 *
 * Pure C11 HAL-backed driver:
 *   - PC01 rail reset + 10 ms POR + WHO_AM_I verification
 *   - MREG1 indirect register access (0x79..0x7B / 0x7C..0x7E) + 10 us delays
 *   - <2 ms non-destructive 0b101010 (0x2A) INT1/INT2 push-pull GPIO auto-probe
 *   - 100 Hz / 400 Hz 16-byte FIFO streaming in S40 earcup frame
 *   - 12.5 Hz LP Accel differential Wake-on-Motion (WOM) & zero-uA power-down
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PHON_IMU_WHOAMI_ICM42607P
#define PHON_IMU_WHOAMI_ICM42607P        0x60u
#endif
#ifndef PHON_IMU_WHOAMI_ICM42670P
#define PHON_IMU_WHOAMI_ICM42670P        0x67u
#endif

/* Bank 0 Direct Registers */
#define PHON_ICM_REG_MCLK_RDY            0x00u
#define PHON_ICM_REG_SIGNAL_PATH_RESET   0x02u
#define PHON_ICM_REG_INT_CONFIG          0x06u
#define PHON_ICM_REG_PWR_MGMT0           0x1Fu
#define PHON_ICM_REG_GYRO_CONFIG0        0x20u
#define PHON_ICM_REG_ACCEL_CONFIG0       0x21u
#define PHON_ICM_REG_ACCEL_CONFIG1       0x24u
#define PHON_ICM_REG_WOM_CONFIG          0x27u
#define PHON_ICM_REG_FIFO_CONFIG1        0x28u
#define PHON_ICM_REG_INT_SOURCE0         0x2Bu
#define PHON_ICM_REG_INT_SOURCE1         0x2Cu
#define PHON_ICM_REG_INT_SOURCE3         0x2Eu
#define PHON_ICM_REG_INT_SOURCE4         0x2Fu
#define PHON_ICM_REG_INTF_CONFIG0        0x35u
#define PHON_ICM_REG_INT_STATUS          0x3Au
#define PHON_ICM_REG_INT_STATUS2         0x3Bu
#define PHON_ICM_REG_FIFO_COUNTH         0x3Du
#define PHON_ICM_REG_FIFO_COUNTL         0x3Eu
#define PHON_ICM_REG_FIFO_DATA           0x3Fu
#define PHON_ICM_REG_WHO_AM_I            0x75u
#define PHON_ICM_REG_BLK_SEL_W           0x79u
#define PHON_ICM_REG_MADDR_W             0x7Au
#define PHON_ICM_REG_M_W                 0x7Bu
#define PHON_ICM_REG_BLK_SEL_R           0x7Cu
#define PHON_ICM_REG_MADDR_R             0x7Du
#define PHON_ICM_REG_M_R                 0x7Eu

/* MREG1 Indirect Registers (BLK_SEL = 0x00) */
#define PHON_ICM_MREG1_BLK_SEL           0x00u
#define PHON_ICM_MREG1_TMST_CONFIG1      0x00u
#define PHON_ICM_MREG1_FIFO_CONFIG5      0x01u
#define PHON_ICM_MREG1_ACCEL_WOM_X_THR   0x4Bu
#define PHON_ICM_MREG1_ACCEL_WOM_Y_THR   0x4Cu
#define PHON_ICM_MREG1_ACCEL_WOM_Z_THR   0x4Du

/* Sample in S40 earcup head frame (-X=Up, -Y=Forward, -Z=Right) */
typedef struct {
    float    acc_up_g;
    float    acc_fwd_g;
    float    acc_right_g;
    float    gyro_pitch_dps;
    float    gyro_roll_dps;
    float    gyro_yaw_dps;
    uint32_t timestamp_ms;
    bool     has_gyro;
} phon_icm_sample_t;

int     phon_icm_init(void);
int     phon_icm_probe_int_pin(int *out_int_line);
int     phon_icm_set_fifo_rate(bool high_rate_400hz);
int     phon_icm_enable_lp_accel_12p5hz(void);
int     phon_icm_read_fifo(phon_icm_sample_t *out_samples, size_t max_samples,
                          uint32_t now_ms, size_t *out_count);
int     phon_icm_enable_wom_lp(uint8_t wom_threshold_mg);
int     phon_icm_clear_wom_status(uint8_t *out_int_status2);
int     phon_icm_sleep_reg(void);
int     phon_icm_power_down(void);

/* Indirect register & telemetry helpers */
int     phon_icm_write_mreg1(uint8_t mreg_addr, uint8_t val);
int     phon_icm_read_mreg1(uint8_t mreg_addr, uint8_t *out_val);
void    phon_icm_transform_raw(const int16_t acc_raw[3], const int16_t gyro_raw[3],
                              bool has_gyro, uint32_t timestamp_ms,
                              phon_icm_sample_t *out_sample);

bool    phon_icm_is_online(void);
uint8_t phon_icm_get_whoami(void);
int     phon_icm_get_detected_int_pin(void);
int     phon_icm_get_detected_int_line(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DRIVERS_ICM42607P_H */
