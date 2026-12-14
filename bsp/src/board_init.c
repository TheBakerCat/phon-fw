/*
 * Board Support Package Initialization & Pre-OS Anti-Brick Escape
 * Driven by the active board descriptor (boards/<board>/).
 */

#include "s40/bsp/board.h"
#include "s40/board/descriptor.h"
#include "s40/hal/adc.h"
#include "s40/hal/gpio.h"
#include "s40/hal/i2c.h"
#include "s40/hal/led.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

const uint16_t *s40_bsp_get_battery_curve_mv(size_t *out_points)
{
    const s40_board_descriptor_t *board = s40_board_descriptor();
    if (out_points != NULL) {
        *out_points = board->battery_curve_points;
    }
    return board->battery_curve_mv;
}

uint32_t s40_bsp_early_rescue_check(void)
{
    const s40_board_descriptor_t *board = s40_board_descriptor();

    /* 1. Latch board power hold active-HIGH & arm non-maskable 8s HW WDT */
    s40_hal_gpio_configure(board->pin_power_hold, S40_GPIO_OUT_HIGH);
    s40_hal_wdt_arm_hw_reset_8s();

    /* 2. Enable ADKEY 10k pull-up + external VBUS wakeup (PC04) 10k pull-down and settle RC filter */
    s40_hal_gpio_configure(board->pin_adkey, S40_GPIO_IN_PU10K);
    s40_hal_gpio_configure(board->pin_ext_wakeup, S40_GPIO_IN_PD10K);
    s40_hal_adc_enable_pin(board->pin_adkey);
    s40_hal_delay_us(5000u);

    const uint32_t k1   = s40_adkey_decode_raw(s40_hal_adc_read_adkey_raw(true));
    s40_hal_delay_us(2000u);
    const uint32_t k2   = s40_adkey_decode_raw(s40_hal_adc_read_adkey_raw(true));
    const uint32_t keys = (k1 == k2) ? k1 : S40_KEY_NONE;
    const bool vbus     = s40_hal_pm_is_vbus_present();

    /*
     * Single [ANC] + USB-C VBUS -> jump directly to MaskROM USB ISP DFU.
     * Note: [ANC]+[Vol-] chord is returned to the caller so Dual-Bank NOR
     * rollback takes precedence when both are held.
     */
    if (keys == S40_KEY_ANC && vbus) {
        s40_hal_pm_reboot_maskrom_dfu();
    }
    return keys;
}

int s40_bsp_init(void)
{
    const s40_board_descriptor_t *board = s40_board_descriptor();

    if (board->charger_max_ma > 20u ||
        board->charger_full_v_enum > 8u ||
        board->dac_vcm_cap_en != 0u) {
        return S40_ERR_ARG;
    }

    /* 1. Latch board power hold active-HIGH immediately */
    s40_hal_gpio_configure(board->pin_power_hold, S40_GPIO_OUT_HIGH);

    /* 2. Protect ADC0 Left FF ANC differential mic from UART TX */
    s40_hal_gpio_configure(board->pin_adc0_ff_p, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(board->pin_adc0_ff_n, S40_GPIO_HIGHZ);

    /* 3. Explicitly extinguish both Red (PC02) & White (PB04) LEDs in High-Z
     *    and place remaining unmapped GPIOs in High-Z; strictly never touch PC07. */
    s40_hal_gpio_configure(board->pin_led_red, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(board->pin_led_white, S40_GPIO_HIGHZ);
    s40_hal_led_all_off();

    size_t unmapped_cnt = 0u;
    const uint8_t *unmapped = s40_led_probe_candidates(&unmapped_cnt);
    for (size_t i = 0u; i < unmapped_cnt; i++) {
        if (unmapped[i] != board->pin_rf_bond_untouchable) {
            s40_hal_gpio_configure(unmapped[i], S40_GPIO_HIGHZ);
        }
    }

    /* 4. Configure ADKEY (10k pull-up + ADC) and external wakeup */
    s40_hal_gpio_configure(board->pin_adkey, S40_GPIO_IN_PU10K);
    s40_hal_adc_enable_pin(board->pin_adkey);
    s40_adkey_reset();
    s40_led_probe_reset();

    s40_hal_gpio_configure(board->pin_ext_wakeup, S40_GPIO_IN_PD10K);

    /* 5. Enable IMU VDD rail (2.8V) and initialize SW I2C0 */
    s40_hal_gpio_configure(board->pin_imu_vdd_en, S40_GPIO_OUT_HIGH);
    (void)s40_hal_i2c_init(board->pin_i2c0_scl, board->pin_i2c0_sda);

    /* 6. Initialize dual-buck DCDC and <= 20 mA VPWR sense charger */
    return s40_hal_pm_init_rails_and_charger(board->pmu_dcdc_type,
                                             board->charger_max_ma,
                                             board->charger_full_v_enum);
}
