/*
 * ICM-42607-P / ICM-42670-P Core Driver: PC01 POR, WHO_AM_I, MREG1 & Rate Setup
 */

#include "icm42607p_priv.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/gpio.h"
#include "s40/hal/i2c.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

s40_icm_state_t g_s40_icm = {
    .online            = false,
    .whoami            = 0u,
    .detected_int_pin  = -1,
    .detected_int_line = 0,
    .rate_mode         = S40_ICM_RATE_OFF
};

int s40_icm_reg_write_u8(uint8_t reg, uint8_t val)
{
    return (s40_hal_i2c_write_reg(S40_IMU_I2C_ADDR_7BIT, reg, &val, 1u) == 0)
               ? S40_OK
               : S40_ERR_IO;
}

int s40_icm_reg_read_u8(uint8_t reg, uint8_t *out_val)
{
    if (out_val == NULL) {
        return S40_ERR_ARG;
    }
    return (s40_hal_i2c_read_reg(S40_IMU_I2C_ADDR_7BIT, reg, out_val, 1u) == 0)
               ? S40_OK
               : S40_ERR_IO;
}

int s40_icm_reg_read_burst(uint8_t reg, uint8_t *out_buf, size_t len)
{
    if (out_buf == NULL || len == 0u) {
        return S40_ERR_ARG;
    }
    return (s40_hal_i2c_read_reg(S40_IMU_I2C_ADDR_7BIT, reg, out_buf, len) == 0)
               ? S40_OK
               : S40_ERR_IO;
}

int s40_icm_mclk_acquire(uint8_t *out_prev_pwr)
{
    uint8_t pwr = 0u;
    if (s40_icm_reg_read_u8(S40_ICM_REG_PWR_MGMT0, &pwr) != S40_OK) {
        return S40_ERR_IO;
    }
    *out_prev_pwr = pwr;
    if ((pwr & 0x10u) == 0u) {
        if (s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, (uint8_t)(pwr | 0x10u)) != S40_OK) {
            return S40_ERR_IO;
        }
    }
    for (uint32_t tries = 0u; tries < 50u; tries++) {
        uint8_t rdy = 0u;
        if (s40_icm_reg_read_u8(S40_ICM_REG_MCLK_RDY, &rdy) == S40_OK &&
            (rdy & 0x08u) != 0u) {
            return S40_OK;
        }
        s40_hal_delay_us(10u);
    }
    return S40_ERR_IO;
}

int s40_icm_mclk_release(uint8_t prev_pwr)
{
    if ((prev_pwr & 0x10u) == 0u) {
        uint8_t cur = 0u;
        if (s40_icm_reg_read_u8(S40_ICM_REG_PWR_MGMT0, &cur) != S40_OK) {
            return S40_ERR_IO;
        }
        return s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, (uint8_t)(cur & ~0x10u));
    }
    return S40_OK;
}

int s40_icm_write_mreg1(uint8_t mreg_addr, uint8_t val)
{
    uint8_t prev_pwr = 0u;
    if (s40_icm_mclk_acquire(&prev_pwr) != S40_OK) {
        return S40_ERR_IO;
    }
    int rc = S40_OK;
    if (s40_icm_reg_write_u8(S40_ICM_REG_BLK_SEL_W, S40_ICM_MREG1_BLK_SEL) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_MADDR_W, mreg_addr) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_M_W, val) != S40_OK) {
        rc = S40_ERR_IO;
    }
    s40_hal_delay_us(10u);
    if (s40_icm_mclk_release(prev_pwr) != S40_OK) {
        rc = S40_ERR_IO;
    }
    return rc;
}

int s40_icm_read_mreg1(uint8_t mreg_addr, uint8_t *out_val)
{
    if (out_val == NULL) {
        return S40_ERR_ARG;
    }
    uint8_t prev_pwr = 0u;
    if (s40_icm_mclk_acquire(&prev_pwr) != S40_OK) {
        return S40_ERR_IO;
    }
    int rc = S40_OK;
    if (s40_icm_reg_write_u8(S40_ICM_REG_BLK_SEL_R, S40_ICM_MREG1_BLK_SEL) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_MADDR_R, mreg_addr) != S40_OK) {
        rc = S40_ERR_IO;
    }
    s40_hal_delay_us(10u);
    if (rc == S40_OK && s40_icm_reg_read_u8(S40_ICM_REG_M_R, out_val) != S40_OK) {
        rc = S40_ERR_IO;
    }
    s40_hal_delay_us(10u);
    if (s40_icm_mclk_release(prev_pwr) != S40_OK) {
        rc = S40_ERR_IO;
    }
    return rc;
}

int s40_icm_set_fifo_rate(bool high_rate_400hz)
{
    if (!g_s40_icm.online) {
        return S40_ERR_STATE;
    }
    const uint8_t odr = high_rate_400hz ? 0x07u : 0x09u;
    if (s40_icm_reg_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_INTF_CONFIG0, 0x40u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_GYRO_CONFIG0, odr) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_ACCEL_CONFIG0, odr) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_ACCEL_CONFIG1, 0x01u) != S40_OK ||
        s40_icm_write_mreg1(S40_ICM_MREG1_TMST_CONFIG1, 0x01u) != S40_OK ||
        s40_icm_write_mreg1(S40_ICM_MREG1_FIFO_CONFIG5, 0x07u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_FIFO_CONFIG1, 0x00u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_SIGNAL_PATH_RESET, 0x04u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, 0x0Fu) != S40_OK) {
        return S40_ERR_IO;
    }
    s40_hal_delay_us(200u);
    g_s40_icm.rate_mode = high_rate_400hz ? S40_ICM_RATE_400HZ : S40_ICM_RATE_100HZ;
    return S40_OK;
}

int s40_icm_enable_lp_accel_12p5hz(void)
{
    if (!g_s40_icm.online) {
        return S40_ERR_STATE;
    }
    if (s40_icm_reg_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_INTF_CONFIG0, 0x40u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_ACCEL_CONFIG0, 0x0Cu) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_ACCEL_CONFIG1, 0x01u) != S40_OK ||
        s40_icm_write_mreg1(S40_ICM_MREG1_FIFO_CONFIG5, 0x05u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_FIFO_CONFIG1, 0x00u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_SIGNAL_PATH_RESET, 0x04u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, 0x02u) != S40_OK) {
        return S40_ERR_IO;
    }
    s40_hal_delay_us(200u);
    g_s40_icm.rate_mode = S40_ICM_RATE_12P5HZ;
    return S40_OK;
}

int s40_icm_init(void)
{
    s40_hal_gpio_configure(S40_PIN_IMU_VDD_EN, S40_GPIO_OUT_LOW);
    s40_hal_delay_ms(1u);
    s40_hal_gpio_configure(S40_PIN_IMU_VDD_EN, S40_GPIO_OUT_HIGH);
    s40_hal_delay_ms(10u);

    (void)s40_hal_i2c_init(S40_PIN_I2C0_SCL, S40_PIN_I2C0_SDA);

    uint8_t whoami = 0u;
    if (s40_icm_reg_read_u8(S40_ICM_REG_WHO_AM_I, &whoami) != S40_OK ||
        (whoami != S40_IMU_WHOAMI_ICM42607P && whoami != S40_IMU_WHOAMI_ICM42670P)) {
        (void)s40_icm_power_down();
        g_s40_icm.whoami = 0u;
        return S40_ERR_IO;
    }

    g_s40_icm.online    = true;
    g_s40_icm.whoami    = whoami;
    g_s40_icm.rate_mode = S40_ICM_RATE_SLEEP;

    (void)s40_icm_probe_int_pin(&g_s40_icm.detected_int_line);
    return s40_icm_set_fifo_rate(true);
}
