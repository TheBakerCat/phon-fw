/*
 * ICM-42607-P / ICM-42670-P Core Driver: PC01 POR, WHO_AM_I, MREG1 & Rate Setup
 */

#include "icm42607p_priv.h"
#include "phon/board/descriptor.h"
#include "phon/hal/gpio.h"
#include "phon/hal/i2c.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

phon_icm_state_t g_phon_icm = {
    .online            = false,
    .whoami            = 0u,
    .detected_int_pin  = -1,
    .detected_int_line = 0,
    .rate_mode         = PHON_ICM_RATE_OFF
};

int phon_icm_reg_write_u8(uint8_t reg, uint8_t val)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    return (phon_hal_i2c_write_reg(bd->imu_i2c_addr_7bit, reg, &val, 1u) == 0)
               ? PHON_OK
               : PHON_ERR_IO;
}

int phon_icm_reg_read_u8(uint8_t reg, uint8_t *out_val)
{
    if (out_val == NULL) {
        return PHON_ERR_ARG;
    }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    return (phon_hal_i2c_read_reg(bd->imu_i2c_addr_7bit, reg, out_val, 1u) == 0)
               ? PHON_OK
               : PHON_ERR_IO;
}

int phon_icm_reg_read_burst(uint8_t reg, uint8_t *out_buf, size_t len)
{
    if (out_buf == NULL || len == 0u) {
        return PHON_ERR_ARG;
    }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    return (phon_hal_i2c_read_reg(bd->imu_i2c_addr_7bit, reg, out_buf, len) == 0)
               ? PHON_OK
               : PHON_ERR_IO;
}

int phon_icm_mclk_acquire(uint8_t *out_prev_pwr)
{
    uint8_t pwr = 0u;
    if (phon_icm_reg_read_u8(PHON_ICM_REG_PWR_MGMT0, &pwr) != PHON_OK) {
        return PHON_ERR_IO;
    }
    *out_prev_pwr = pwr;
    if ((pwr & 0x10u) == 0u) {
        if (phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, (uint8_t)(pwr | 0x10u)) != PHON_OK) {
            return PHON_ERR_IO;
        }
    }
    for (uint32_t tries = 0u; tries < 50u; tries++) {
        uint8_t rdy = 0u;
        if (phon_icm_reg_read_u8(PHON_ICM_REG_MCLK_RDY, &rdy) == PHON_OK &&
            (rdy & 0x08u) != 0u) {
            return PHON_OK;
        }
        phon_hal_delay_us(10u);
    }
    return PHON_ERR_IO;
}

int phon_icm_mclk_release(uint8_t prev_pwr)
{
    if ((prev_pwr & 0x10u) == 0u) {
        uint8_t cur = 0u;
        if (phon_icm_reg_read_u8(PHON_ICM_REG_PWR_MGMT0, &cur) != PHON_OK) {
            return PHON_ERR_IO;
        }
        return phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, (uint8_t)(cur & ~0x10u));
    }
    return PHON_OK;
}

int phon_icm_write_mreg1(uint8_t mreg_addr, uint8_t val)
{
    uint8_t prev_pwr = 0u;
    if (phon_icm_mclk_acquire(&prev_pwr) != PHON_OK) {
        return PHON_ERR_IO;
    }
    int rc = PHON_OK;
    if (phon_icm_reg_write_u8(PHON_ICM_REG_BLK_SEL_W, PHON_ICM_MREG1_BLK_SEL) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_MADDR_W, mreg_addr) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_M_W, val) != PHON_OK) {
        rc = PHON_ERR_IO;
    }
    phon_hal_delay_us(10u);
    if (phon_icm_mclk_release(prev_pwr) != PHON_OK) {
        rc = PHON_ERR_IO;
    }
    return rc;
}

int phon_icm_read_mreg1(uint8_t mreg_addr, uint8_t *out_val)
{
    if (out_val == NULL) {
        return PHON_ERR_ARG;
    }
    uint8_t prev_pwr = 0u;
    if (phon_icm_mclk_acquire(&prev_pwr) != PHON_OK) {
        return PHON_ERR_IO;
    }
    int rc = PHON_OK;
    if (phon_icm_reg_write_u8(PHON_ICM_REG_BLK_SEL_R, PHON_ICM_MREG1_BLK_SEL) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_MADDR_R, mreg_addr) != PHON_OK) {
        rc = PHON_ERR_IO;
    }
    phon_hal_delay_us(10u);
    if (rc == PHON_OK && phon_icm_reg_read_u8(PHON_ICM_REG_M_R, out_val) != PHON_OK) {
        rc = PHON_ERR_IO;
    }
    phon_hal_delay_us(10u);
    if (phon_icm_mclk_release(prev_pwr) != PHON_OK) {
        rc = PHON_ERR_IO;
    }
    return rc;
}

int phon_icm_set_fifo_rate(bool high_rate_400hz)
{
    if (!g_phon_icm.online) {
        return PHON_ERR_STATE;
    }
    const uint8_t odr = high_rate_400hz ? 0x07u : 0x09u;
    if (phon_icm_reg_write_u8(PHON_ICM_REG_WOM_CONFIG, 0x00u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_INTF_CONFIG0, 0x40u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_GYRO_CONFIG0, odr) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_ACCEL_CONFIG0, odr) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_ACCEL_CONFIG1, 0x01u) != PHON_OK ||
        phon_icm_write_mreg1(PHON_ICM_MREG1_TMST_CONFIG1, 0x01u) != PHON_OK ||
        phon_icm_write_mreg1(PHON_ICM_MREG1_FIFO_CONFIG5, 0x07u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_FIFO_CONFIG1, 0x00u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_SIGNAL_PATH_RESET, 0x04u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, 0x0Fu) != PHON_OK) {
        return PHON_ERR_IO;
    }
    phon_hal_delay_us(200u);
    g_phon_icm.rate_mode = high_rate_400hz ? PHON_ICM_RATE_400HZ : PHON_ICM_RATE_100HZ;
    return PHON_OK;
}

int phon_icm_enable_lp_accel_12p5hz(void)
{
    if (!g_phon_icm.online) {
        return PHON_ERR_STATE;
    }
    if (phon_icm_reg_write_u8(PHON_ICM_REG_WOM_CONFIG, 0x00u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_INTF_CONFIG0, 0x40u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_ACCEL_CONFIG0, 0x0Cu) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_ACCEL_CONFIG1, 0x01u) != PHON_OK ||
        phon_icm_write_mreg1(PHON_ICM_MREG1_FIFO_CONFIG5, 0x05u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_FIFO_CONFIG1, 0x00u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_SIGNAL_PATH_RESET, 0x04u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, 0x02u) != PHON_OK) {
        return PHON_ERR_IO;
    }
    phon_hal_delay_us(200u);
    g_phon_icm.rate_mode = PHON_ICM_RATE_12P5HZ;
    return PHON_OK;
}

int phon_icm_init(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_hal_gpio_configure(bd->pin_imu_vdd_en, PHON_GPIO_OUT_LOW);
    phon_hal_delay_ms(1u);
    phon_hal_gpio_configure(bd->pin_imu_vdd_en, PHON_GPIO_OUT_HIGH);
    phon_hal_delay_ms(10u);

    (void)phon_hal_i2c_init(bd->pin_i2c0_scl, bd->pin_i2c0_sda);

    uint8_t whoami = 0u;
    if (phon_icm_reg_read_u8(PHON_ICM_REG_WHO_AM_I, &whoami) != PHON_OK ||
        (whoami != PHON_IMU_WHOAMI_ICM42607P && whoami != PHON_IMU_WHOAMI_ICM42670P)) {
        (void)phon_icm_power_down();
        g_phon_icm.whoami = 0u;
        return PHON_ERR_IO;
    }

    g_phon_icm.online    = true;
    g_phon_icm.whoami    = whoami;
    g_phon_icm.rate_mode = PHON_ICM_RATE_SLEEP;

    (void)phon_icm_probe_int_pin(&g_phon_icm.detected_int_line);
    return phon_icm_set_fifo_rate(true);
}
