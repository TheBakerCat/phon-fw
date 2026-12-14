/*
 * ICM-42607-P / ICM-42670-P <2 ms INT1/INT2 Auto-Probe, 12.5 Hz Differential WOM & Power-Down
 */

#include "icm42607p_priv.h"
#include "phon/board/descriptor.h"
#include "phon/bsp/led_probe.h"
#include "phon/hal/gpio.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

#define PHON_ICM_MAX_PROBE_CANDS 64u

static bool pin_is_reserved_periph(const phon_board_descriptor_t *bd, uint8_t pin)
{
    return (pin == bd->pin_led_red) || (pin == bd->pin_led_white) ||
           (pin == bd->pin_touch_right);
}

int phon_icm_probe_int_pin(int *out_int_line)
{
    if (!g_phon_icm.online) {
        if (out_int_line != NULL) {
            *out_int_line = 0;
        }
        return -1;
    }

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    size_t cand_cnt = 0u;
    const uint8_t *cands = phon_led_probe_candidates(&cand_cnt);
    if (cand_cnt > PHON_ICM_MAX_PROBE_CANDS) {
        cand_cnt = PHON_ICM_MAX_PROBE_CANDS;
    }

    /* 1. Temporarily set ONLY truly free unmapped candidates (skip LED/Touch) */
    for (size_t i = 0u; i < cand_cnt; i++) {
        if (!pin_is_reserved_periph(bd, cands[i])) {
            phon_hal_gpio_configure(cands[i], PHON_GPIO_IN_PU10K);
        }
    }

    /* 2. Mask all interrupt sources so INT1/INT2 outputs reflect idle polarity */
    (void)phon_icm_reg_write_u8(PHON_ICM_REG_INT_SOURCE0, 0x00u);
    (void)phon_icm_reg_write_u8(PHON_ICM_REG_INT_SOURCE1, 0x00u);
    (void)phon_icm_reg_write_u8(PHON_ICM_REG_INT_SOURCE3, 0x00u);
    (void)phon_icm_reg_write_u8(PHON_ICM_REG_INT_SOURCE4, 0x00u);

    int found_pin  = -1;
    int found_line = 0;

    /* 3. Probe INT1 (line=1) then INT2 (line=2) with 6-step 0b101010 (0x2A) signature */
    for (int line = 1; line <= 2 && found_pin < 0; line++) {
        uint8_t sig[PHON_ICM_MAX_PROBE_CANDS];
        memset(sig, 0, sizeof(sig));

        const uint8_t cfg_idle_hi = (line == 1) ? 0x02u : 0x10u; /* PP Active-Low -> 1 */
        const uint8_t cfg_idle_lo = (line == 1) ? 0x03u : 0x18u; /* PP Active-High -> 0 */

        for (uint8_t step = 0u; step < 6u; step++) {
            const uint8_t cfg = ((step & 1u) == 0u) ? cfg_idle_hi : cfg_idle_lo;
            if (phon_icm_reg_write_u8(PHON_ICM_REG_INT_CONFIG, cfg) != PHON_OK) {
                break;
            }
            phon_hal_delay_us(40u); /* 6 * 40 us = 240 us (< 2 ms total probe budget) */

            uint32_t port_in[4];
            for (uint8_t p = 0u; p < 4u; p++) {
                port_in[p] = phon_hal_gpio_read_port(p);
            }
            for (size_t i = 0u; i < cand_cnt; i++) {
                const uint8_t pin = cands[i];
                const uint8_t prt = (uint8_t)(pin / PHON_IO_GROUP_STRIDE);
                const uint8_t bit = (uint8_t)(pin % PHON_IO_GROUP_STRIDE);
                const uint8_t lvl = ((port_in[prt] >> bit) & 1u) ? 1u : 0u;
                sig[i] = (uint8_t)((sig[i] << 1) | lvl);
            }
        }

        for (size_t i = 0u; i < cand_cnt; i++) {
            if (!pin_is_reserved_periph(bd, cands[i]) && sig[i] == 0x2Au) {
                found_pin  = (int)cands[i];
                found_line = line;
                break;
            }
        }
    }

    /* 4. Restore INT_CONFIG to open-drain idle and restore probed pins to High-Z */
    (void)phon_icm_reg_write_u8(PHON_ICM_REG_INT_CONFIG, 0x00u);
    for (size_t i = 0u; i < cand_cnt; i++) {
        if (pin_is_reserved_periph(bd, cands[i])) {
            continue;
        }
        if ((int)cands[i] == found_pin) {
            phon_hal_gpio_configure(cands[i], PHON_GPIO_IN_PD10K);
        } else {
            phon_hal_gpio_configure(cands[i], PHON_GPIO_HIGHZ);
        }
    }

    g_phon_icm.detected_int_pin  = found_pin;
    g_phon_icm.detected_int_line = found_line;
    if (out_int_line != NULL) {
        *out_int_line = found_line;
    }
    return found_pin;
}

int phon_icm_enable_wom_lp(uint8_t wom_threshold_mg)
{
    if (!g_phon_icm.online) {
        return PHON_ERR_STATE;
    }

    uint32_t thr_calc = ((uint32_t)wom_threshold_mg * 256u + 500u) / 1000u;
    if (thr_calc < 1u) {
        thr_calc = 1u;
    } else if (thr_calc > 255u) {
        thr_calc = 255u;
    }
    const uint8_t thr_lsb = (uint8_t)thr_calc;

    if (phon_icm_reg_write_u8(PHON_ICM_REG_WOM_CONFIG, 0x00u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, 0x12u) != PHON_OK) {
        return PHON_ERR_IO;
    }
    phon_hal_delay_us(200u);

    if (phon_icm_reg_write_u8(PHON_ICM_REG_ACCEL_CONFIG0, 0x0Cu) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_ACCEL_CONFIG1, 0x01u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_FIFO_CONFIG1, 0x01u) != PHON_OK ||
        phon_icm_write_mreg1(PHON_ICM_MREG1_ACCEL_WOM_X_THR, thr_lsb) != PHON_OK ||
        phon_icm_write_mreg1(PHON_ICM_MREG1_ACCEL_WOM_Y_THR, thr_lsb) != PHON_OK ||
        phon_icm_write_mreg1(PHON_ICM_MREG1_ACCEL_WOM_Z_THR, thr_lsb) != PHON_OK) {
        return PHON_ERR_IO;
    }

    uint8_t st2 = 0u;
    (void)phon_icm_reg_read_u8(PHON_ICM_REG_INT_STATUS2, &st2);

    if (g_phon_icm.detected_int_line == 2) {
        if (phon_icm_reg_write_u8(PHON_ICM_REG_INT_CONFIG, 0x38u) != PHON_OK ||
            phon_icm_reg_write_u8(PHON_ICM_REG_INT_SOURCE4, 0x07u) != PHON_OK) {
            return PHON_ERR_IO;
        }
    } else {
        if (phon_icm_reg_write_u8(PHON_ICM_REG_INT_CONFIG, 0x07u) != PHON_OK ||
            phon_icm_reg_write_u8(PHON_ICM_REG_INT_SOURCE1, 0x07u) != PHON_OK) {
            return PHON_ERR_IO;
        }
    }

    /* Differential compare-to-previous (0x02), OR-ed X/Y/Z, 2-sample dur (0x08), EN (0x01) */
    if (phon_icm_reg_write_u8(PHON_ICM_REG_WOM_CONFIG, 0x0Bu) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, 0x02u) != PHON_OK) {
        return PHON_ERR_IO;
    }

    g_phon_icm.rate_mode = PHON_ICM_RATE_WOM;
    return PHON_OK;
}

int phon_icm_clear_wom_status(uint8_t *out_int_status2)
{
    uint8_t st2 = 0u;
    if (phon_icm_reg_read_u8(PHON_ICM_REG_INT_STATUS2, &st2) != PHON_OK) {
        return PHON_ERR_IO;
    }
    if (out_int_status2 != NULL) {
        *out_int_status2 = st2;
    }
    return PHON_OK;
}

int phon_icm_sleep_reg(void)
{
    if (!g_phon_icm.online) {
        return PHON_ERR_STATE;
    }
    if (phon_icm_reg_write_u8(PHON_ICM_REG_WOM_CONFIG, 0x00u) != PHON_OK ||
        phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, 0x00u) != PHON_OK) {
        return PHON_ERR_IO;
    }
    g_phon_icm.rate_mode = PHON_ICM_RATE_SLEEP;
    return PHON_OK;
}

int phon_icm_power_down(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (g_phon_icm.online) {
        (void)phon_icm_reg_write_u8(PHON_ICM_REG_PWR_MGMT0, 0x00u);
    }
    /* High-Z I2C pins before cutting IMU VDD so zero back-power leaks into IMU VDDIO */
    phon_hal_gpio_configure(bd->pin_i2c0_scl, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_i2c0_sda, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_imu_vdd_en, PHON_GPIO_OUT_LOW);

    g_phon_icm.online    = false;
    g_phon_icm.rate_mode = PHON_ICM_RATE_OFF;
    return PHON_OK;
}

bool phon_icm_is_online(void)
{
    return g_phon_icm.online;
}

uint8_t phon_icm_get_whoami(void)
{
    return g_phon_icm.whoami;
}

int phon_icm_get_detected_int_pin(void)
{
    return g_phon_icm.detected_int_pin;
}

int phon_icm_get_detected_int_line(void)
{
    return g_phon_icm.detected_int_line;
}
