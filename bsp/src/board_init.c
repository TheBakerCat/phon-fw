/*
 * Haylou S40 Board Support Package Initialization & Pre-OS Anti-Brick Escape
 */

#include "s40/bsp/board.h"
#include "s40/hal/adc.h"
#include "s40/hal/gpio.h"
#include "s40/hal/i2c.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

/* 12-point calibrated LiPo curve (v1.0.3.0 @ 0x040AD800: 3100..4120 mV) */
const uint16_t k_s40_battery_curve_mv[S40_BATTERY_CURVE_POINTS] = {
    3100u, 3200u, 3400u, 3460u, 3540u, 3630u,
    3710u, 3770u, 3830u, 3890u, 3940u, 4120u
};

const uint8_t k_s40_battery_curve_pct[S40_BATTERY_CURVE_POINTS] = {
    0u, 5u, 10u, 20u, 30u, 40u, 50u, 60u, 70u, 80u, 90u, 100u
};

const uint16_t *s40_bsp_get_battery_curve_mv(size_t *out_points)
{
    if (out_points != NULL) {
        *out_points = S40_BATTERY_CURVE_POINTS;
    }
    return k_s40_battery_curve_mv;
}

uint32_t s40_bsp_early_rescue_check(void)
{
    /* 1. Latch PC03 board power hold active-HIGH & arm non-maskable 8s P11 HW WDT */
    s40_hal_gpio_configure(S40_PIN_POWER_HOLD, S40_GPIO_OUT_HIGH);
    s40_hal_wdt_arm_hw_reset_8s();

    /* 2. Enable PB01 ADKEY 10k pull-up + SARADC channel and settle RC filter */
    s40_hal_gpio_configure(S40_PIN_ADKEY, S40_GPIO_IN_PU10K);
    s40_hal_adc_enable_pin(S40_PIN_ADKEY);
    s40_hal_delay_us(5000u);

    const uint32_t k1   = s40_adkey_decode_raw(s40_hal_adc_read_adkey_raw(true));
    s40_hal_delay_us(2000u);
    const uint32_t k2   = s40_adkey_decode_raw(s40_hal_adc_read_adkey_raw(true));
    const uint32_t keys = (k1 == k2) ? k1 : S40_KEY_NONE;
    const bool vbus     = s40_hal_pm_is_vbus_present();

    /*
     * Single [ANC] + USB-C VBUS -> jump directly to MaskROM USB ISP DFU.
     * Note: [ANC]+[Vol-] chord (keys == S40_CHORD_ANC_PLUS_VOLDOWN) is returned
     * to the caller so Dual-Bank NOR rollback takes precedence when both held.
     */
    if (keys == S40_KEY_ANC && vbus) {
        s40_hal_pm_reboot_maskrom_dfu();
    }
    return keys;
}

int s40_bsp_init(void)
{
    if (S40_CHARGER_MAX_MA > 20u ||
        S40_CHARGER_FULL_V_ENUM > 8u ||
        S40_DAC_VCM_CAP_EN != 0u) {
        return S40_ERR_ARG;
    }

    /* 1. Latch PC03 board power hold active-HIGH immediately */
    s40_hal_gpio_configure(S40_PIN_POWER_HOLD, S40_GPIO_OUT_HIGH);

    /* 2. Protect ADC0 Left FF ANC differential mic (PA05/PA06) from UART TX */
    s40_hal_gpio_configure(S40_PIN_ADC0_ANCL_FF_P, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_PIN_ADC0_ANCL_FF_N, S40_GPIO_HIGHZ);

    /* 3. Place all 11 unmapped GPIOs in High-Z; strictly never touch PC07 */
    size_t unmapped_cnt = 0u;
    const uint8_t *unmapped = s40_led_probe_candidates(&unmapped_cnt);
    for (size_t i = 0u; i < unmapped_cnt; i++) {
        if (unmapped[i] != S40_PIN_RF_CURRENT_BOND) {
            s40_hal_gpio_configure(unmapped[i], S40_GPIO_HIGHZ);
        }
    }

    /* 4. Configure PB01 ADKEY (10k pull-up + ADC) and PC04 external wakeup */
    s40_hal_gpio_configure(S40_PIN_ADKEY, S40_GPIO_IN_PU10K);
    s40_hal_adc_enable_pin(S40_PIN_ADKEY);
    s40_adkey_reset();
    s40_led_probe_reset();

    s40_hal_gpio_configure(S40_PIN_EXT_WAKEUP, S40_GPIO_IN_PD10K);

    /* 5. Enable PC01 IMU VDD rail (2.8V) and initialize PB03/PB02 SW I2C0 */
    s40_hal_gpio_configure(S40_PIN_IMU_VDD_EN, S40_GPIO_OUT_HIGH);
    (void)s40_hal_i2c_init(S40_PIN_I2C0_SCL, S40_PIN_I2C0_SDA);

    /* 6. Initialize dual-buck DCDC (mode 6: DCDC18+DCDC12) and <= 20 mA VPWR sense charger */
    return s40_hal_pm_init_rails_and_charger(S40_PMU_DCDC_TYPE,
                                             S40_CHARGER_MAX_MA,
                                             S40_CHARGER_FULL_V_ENUM);
}
