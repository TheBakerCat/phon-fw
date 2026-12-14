/*
 * ICM-42607-P / ICM-42670-P <2 ms INT1/INT2 Auto-Probe, 12.5 Hz Differential WOM & Power-Down
 */

#include "icm42607p_priv.h"
#include "s40/bsp/board_pins.h"
#include "s40/bsp/led_probe.h"
#include "s40/hal/gpio.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

static bool pin_is_reserved_periph(uint8_t pin)
{
    return (pin == S40_PIN_LED_RED) || (pin == S40_PIN_LED_WHITE) ||
           (pin == S40_PIN_TOUCH_RIGHT);
}

int s40_icm_probe_int_pin(int *out_int_line)
{
    if (!g_s40_icm.online) {
        if (out_int_line != NULL) {
            *out_int_line = 0;
        }
        return -1;
    }

    size_t cand_cnt = 0u;
    const uint8_t *cands = s40_led_probe_candidates(&cand_cnt);

    /* 1. Temporarily set ONLY truly free unmapped candidates (skip LED/Touch) */
    for (size_t i = 0u; i < cand_cnt; i++) {
        if (!pin_is_reserved_periph(cands[i])) {
            s40_hal_gpio_configure(cands[i], S40_GPIO_IN_PU10K);
        }
    }

    /* 2. Mask all interrupt sources so INT1/INT2 outputs reflect idle polarity */
    (void)s40_icm_reg_write_u8(S40_ICM_REG_INT_SOURCE0, 0x00u);
    (void)s40_icm_reg_write_u8(S40_ICM_REG_INT_SOURCE1, 0x00u);
    (void)s40_icm_reg_write_u8(S40_ICM_REG_INT_SOURCE3, 0x00u);
    (void)s40_icm_reg_write_u8(S40_ICM_REG_INT_SOURCE4, 0x00u);

    int found_pin  = -1;
    int found_line = 0;

    /* 3. Probe INT1 (line=1) then INT2 (line=2) with 6-step 0b101010 (0x2A) signature */
    for (int line = 1; line <= 2 && found_pin < 0; line++) {
        uint8_t sig[S40_LED_PROBE_CANDIDATE_COUNT];
        memset(sig, 0, sizeof(sig));

        const uint8_t cfg_idle_hi = (line == 1) ? 0x02u : 0x10u; /* PP Active-Low -> 1 */
        const uint8_t cfg_idle_lo = (line == 1) ? 0x03u : 0x18u; /* PP Active-High -> 0 */

        for (uint8_t step = 0u; step < 6u; step++) {
            const uint8_t cfg = ((step & 1u) == 0u) ? cfg_idle_hi : cfg_idle_lo;
            if (s40_icm_reg_write_u8(S40_ICM_REG_INT_CONFIG, cfg) != S40_OK) {
                break;
            }
            s40_hal_delay_us(40u); /* 6 * 40 us = 240 us (< 2 ms total probe budget) */

            uint32_t port_in[4];
            for (uint8_t p = 0u; p < 4u; p++) {
                port_in[p] = s40_hal_gpio_read_port(p);
            }
            for (size_t i = 0u; i < cand_cnt && i < S40_LED_PROBE_CANDIDATE_COUNT; i++) {
                const uint8_t pin = cands[i];
                const uint8_t prt = (uint8_t)(pin / S40_IO_GROUP_STRIDE);
                const uint8_t bit = (uint8_t)(pin % S40_IO_GROUP_STRIDE);
                const uint8_t lvl = ((port_in[prt] >> bit) & 1u) ? 1u : 0u;
                sig[i] = (uint8_t)((sig[i] << 1) | lvl);
            }
        }

        for (size_t i = 0u; i < cand_cnt && i < S40_LED_PROBE_CANDIDATE_COUNT; i++) {
            if (!pin_is_reserved_periph(cands[i]) && sig[i] == 0x2Au) {
                found_pin  = (int)cands[i];
                found_line = line;
                break;
            }
        }
    }

    /* 4. Restore INT_CONFIG to open-drain idle and restore probed pins to High-Z */
    (void)s40_icm_reg_write_u8(S40_ICM_REG_INT_CONFIG, 0x00u);
    for (size_t i = 0u; i < cand_cnt; i++) {
        if (pin_is_reserved_periph(cands[i])) {
            continue;
        }
        if ((int)cands[i] == found_pin) {
            s40_hal_gpio_configure(cands[i], S40_GPIO_IN_PD10K);
        } else {
            s40_hal_gpio_configure(cands[i], S40_GPIO_HIGHZ);
        }
    }

    g_s40_icm.detected_int_pin  = found_pin;
    g_s40_icm.detected_int_line = found_line;
    if (out_int_line != NULL) {
        *out_int_line = found_line;
    }
    return found_pin;
}

int s40_icm_enable_wom_lp(uint8_t wom_threshold_mg)
{
    if (!g_s40_icm.online) {
        return S40_ERR_STATE;
    }

    uint32_t thr_calc = ((uint32_t)wom_threshold_mg * 256u + 500u) / 1000u;
    if (thr_calc < 1u) {
        thr_calc = 1u;
    } else if (thr_calc > 255u) {
        thr_calc = 255u;
    }
    const uint8_t thr_lsb = (uint8_t)thr_calc;

    if (s40_icm_reg_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, 0x12u) != S40_OK) {
        return S40_ERR_IO;
    }
    s40_hal_delay_us(200u);

    if (s40_icm_reg_write_u8(S40_ICM_REG_ACCEL_CONFIG0, 0x0Cu) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_ACCEL_CONFIG1, 0x01u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_FIFO_CONFIG1, 0x01u) != S40_OK ||
        s40_icm_write_mreg1(S40_ICM_MREG1_ACCEL_WOM_X_THR, thr_lsb) != S40_OK ||
        s40_icm_write_mreg1(S40_ICM_MREG1_ACCEL_WOM_Y_THR, thr_lsb) != S40_OK ||
        s40_icm_write_mreg1(S40_ICM_MREG1_ACCEL_WOM_Z_THR, thr_lsb) != S40_OK) {
        return S40_ERR_IO;
    }

    uint8_t st2 = 0u;
    (void)s40_icm_reg_read_u8(S40_ICM_REG_INT_STATUS2, &st2);

    if (g_s40_icm.detected_int_line == 2) {
        if (s40_icm_reg_write_u8(S40_ICM_REG_INT_CONFIG, 0x38u) != S40_OK ||
            s40_icm_reg_write_u8(S40_ICM_REG_INT_SOURCE4, 0x07u) != S40_OK) {
            return S40_ERR_IO;
        }
    } else {
        if (s40_icm_reg_write_u8(S40_ICM_REG_INT_CONFIG, 0x07u) != S40_OK ||
            s40_icm_reg_write_u8(S40_ICM_REG_INT_SOURCE1, 0x07u) != S40_OK) {
            return S40_ERR_IO;
        }
    }

    /* Differential compare-to-previous (0x02), OR-ed X/Y/Z, 2-sample dur (0x08), EN (0x01) */
    if (s40_icm_reg_write_u8(S40_ICM_REG_WOM_CONFIG, 0x0Bu) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, 0x02u) != S40_OK) {
        return S40_ERR_IO;
    }

    g_s40_icm.rate_mode = S40_ICM_RATE_WOM;
    return S40_OK;
}

int s40_icm_clear_wom_status(uint8_t *out_int_status2)
{
    uint8_t st2 = 0u;
    if (s40_icm_reg_read_u8(S40_ICM_REG_INT_STATUS2, &st2) != S40_OK) {
        return S40_ERR_IO;
    }
    if (out_int_status2 != NULL) {
        *out_int_status2 = st2;
    }
    return S40_OK;
}

int s40_icm_sleep_reg(void)
{
    if (!g_s40_icm.online) {
        return S40_ERR_STATE;
    }
    if (s40_icm_reg_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u) != S40_OK ||
        s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, 0x00u) != S40_OK) {
        return S40_ERR_IO;
    }
    g_s40_icm.rate_mode = S40_ICM_RATE_SLEEP;
    return S40_OK;
}

int s40_icm_power_down(void)
{
    if (g_s40_icm.online) {
        (void)s40_icm_reg_write_u8(S40_ICM_REG_PWR_MGMT0, 0x00u);
    }
    /* High-Z I2C pins before cutting PC01 so zero back-power leaks into IMU VDDIO */
    s40_hal_gpio_configure(S40_PIN_I2C0_SCL, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_PIN_I2C0_SDA, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_PIN_IMU_VDD_EN, S40_GPIO_OUT_LOW);

    g_s40_icm.online    = false;
    g_s40_icm.rate_mode = S40_ICM_RATE_OFF;
    return S40_OK;
}

bool s40_icm_is_online(void)
{
    return g_s40_icm.online;
}

uint8_t s40_icm_get_whoami(void)
{
    return g_s40_icm.whoami;
}

int s40_icm_get_detected_int_pin(void)
{
    return g_s40_icm.detected_int_pin;
}

int s40_icm_get_detected_int_line(void)
{
    return g_s40_icm.detected_int_line;
}
