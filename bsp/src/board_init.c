/*
 * Board Support Package Initialization & Pre-OS Anti-Brick Escape
 * Driven by the active board descriptor (boards/<board>/).
 */

#include "phon/bsp/board.h"
#include "phon/board/descriptor.h"
#include "phon/hal/adc.h"
#include "phon/hal/gpio.h"
#include "phon/hal/i2c.h"
#include "phon/hal/led.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

const uint16_t *phon_bsp_get_battery_curve_mv(size_t *out_points)
{
    const phon_board_descriptor_t *board = phon_board_descriptor();
    if (out_points != NULL) {
        *out_points = board->battery_curve_points;
    }
    return board->battery_curve_mv;
}

uint32_t phon_bsp_early_rescue_check(void)
{
    const phon_board_descriptor_t *board = phon_board_descriptor();

    /* 1. Latch optional board power hold active-HIGH & arm non-maskable 8s HW WDT */
    if (board->pin_power_hold != PHON_PIN_NONE) {
        phon_hal_gpio_configure(board->pin_power_hold, PHON_GPIO_OUT_HIGH);
    }
    phon_hal_wdt_arm_hw_reset_8s();

    /* 2. Enable ADKEY 10k pull-up + external VBUS wakeup (PC04) 10k pull-down and settle RC filter */
    phon_hal_gpio_configure(board->pin_adkey, PHON_GPIO_IN_PU10K);
    phon_hal_gpio_configure(board->pin_ext_wakeup, PHON_GPIO_IN_PD10K);
    phon_hal_adc_enable_pin(board->pin_adkey);
    phon_hal_delay_us(5000u);

    const uint32_t k1   = phon_adkey_decode_raw(phon_hal_adc_read_adkey_raw(true));
    phon_hal_delay_us(2000u);
    const uint32_t k2   = phon_adkey_decode_raw(phon_hal_adc_read_adkey_raw(true));
    const uint32_t keys = (k1 == k2) ? k1 : PHON_KEY_NONE;
    const bool vbus     = phon_hal_pm_is_vbus_present();

    /*
     * Single [ANC] + USB-C VBUS -> jump directly to MaskROM USB ISP DFU.
     * Note: [ANC]+[Vol-] chord is returned to the caller so Dual-Bank NOR
     * rollback takes precedence when both are held.
     */
    if (keys == PHON_KEY_ANC && vbus) {
        phon_hal_pm_reboot_maskrom_dfu();
    }
    return keys;
}

int phon_bsp_init(void)
{
    const phon_board_descriptor_t *board = phon_board_descriptor();

    if (board->charger_max_ma > board->charger_safety_max_ma ||
        board->charger_full_v_enum > board->charger_safety_full_v_enum ||
        (board->require_capless_dac != 0u && board->dac_vcm_cap_en != 0u) ||
        (board->pin_power_hold != PHON_PIN_NONE &&
         (board->pin_power_hold == board->pin_led_red ||
          board->pin_power_hold == board->pin_led_white))) {
        return PHON_ERR_ARG;
    }

    /* 1. Latch optional board power hold active-HIGH immediately */
    if (board->pin_power_hold != PHON_PIN_NONE) {
        phon_hal_gpio_configure(board->pin_power_hold, PHON_GPIO_OUT_HIGH);
    }

    /* 2. Protect ADC0 Left FF ANC differential mic from UART TX */
    phon_hal_gpio_configure(board->pin_adc0_ff_p, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(board->pin_adc0_ff_n, PHON_GPIO_HIGHZ);

    /* 3. Explicitly extinguish both Red & White LEDs in High-Z
     *    and place remaining unmapped GPIOs in High-Z; strictly never touch RF bond. */
    if (board->pin_led_red != PHON_PIN_NONE) {
        phon_hal_gpio_configure(board->pin_led_red, PHON_GPIO_HIGHZ);
    }
    if (board->pin_led_white != PHON_PIN_NONE) {
        phon_hal_gpio_configure(board->pin_led_white, PHON_GPIO_HIGHZ);
    }
    phon_hal_led_all_off();

    size_t unmapped_cnt = 0u;
    const uint8_t *unmapped = phon_led_probe_candidates(&unmapped_cnt);
    for (size_t i = 0u; i < unmapped_cnt; i++) {
        if (unmapped[i] != board->pin_rf_bond_untouchable) {
            phon_hal_gpio_configure(unmapped[i], PHON_GPIO_HIGHZ);
        }
    }

    /* 4. Configure ADKEY (10k pull-up + ADC) and external wakeup */
    phon_hal_gpio_configure(board->pin_adkey, PHON_GPIO_IN_PU10K);
    phon_hal_adc_enable_pin(board->pin_adkey);
    phon_adkey_reset();
    phon_led_probe_reset();

    phon_hal_gpio_configure(board->pin_ext_wakeup, PHON_GPIO_IN_PD10K);

    /* 5. Enable IMU VDD rail (2.8V) and initialize SW I2C0 */
    phon_hal_gpio_configure(board->pin_imu_vdd_en, PHON_GPIO_OUT_HIGH);
    (void)phon_hal_i2c_init(board->pin_i2c0_scl, board->pin_i2c0_sda);

    /* 6. Initialize dual-buck DCDC and <= 20 mA VPWR sense charger */
    return phon_hal_pm_init_rails_and_charger(board->pmu_dcdc_type,
                                             board->charger_max_ma,
                                             board->charger_full_v_enum);
}
