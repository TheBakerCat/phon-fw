#ifndef S40_BOARD_DESCRIPTOR_H
#define S40_BOARD_DESCRIPTOR_H

/*
 * Board Layer Contract (boards/<name>/)
 *
 * Separates board-specific pinout, ADKEY resistor ladder windows, LiPo voltage
 * curve, and PMU/charger safety ceilings from reusable BSP logic and core.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t adc_min;
    uint16_t adc_max;
    uint32_t key_mask;
} s40_adkey_window_t;

typedef struct {
    const char *board_name;
    const char *model_name;
    const char *soc_part_number;
    const char *soc_series;

    /* Core board control pins */
    uint8_t pin_power_hold;
    uint8_t pin_imu_vdd_en;
    uint8_t pin_led_primary; /* legacy alias for pin_led_red */
    uint8_t pin_led_red;
    uint8_t pin_led_white;
    uint8_t pin_touch_right;
    uint8_t touch_lpctm_ch;
    uint8_t pin_ext_wakeup;
    uint8_t pin_rf_bond_untouchable;

    /* ADKEY & I2C bus pins */
    uint8_t pin_adkey;
    uint8_t pin_i2c0_sda;
    uint8_t pin_i2c0_scl;
    uint8_t imu_i2c_addr_7bit;

    /* Analog mic pins that must stay High-Z (protected from UART TX) */
    uint8_t pin_adc0_ff_p;
    uint8_t pin_adc0_ff_n;

    /* PMU, charger, and DAC electrical safety defaults */
    uint8_t  pmu_dcdc_type;
    uint16_t charger_max_ma;
    uint8_t  charger_full_v_enum;
    uint8_t  dac_vcm_cap_en;

    /* ADKEY ladder table and press timing defaults */
    const s40_adkey_window_t *adkey_windows;
    size_t                    adkey_window_count;
    uint32_t                  adkey_power_long_ms;
    uint32_t                  adkey_volume_long_ms;
    uint32_t                  adkey_rescue_chord_mask;

    /* Calibrated LiPo OCV -> SOC lookup table */
    const uint16_t *battery_curve_mv;
    const uint8_t  *battery_curve_pct;
    size_t          battery_curve_points;
    uint16_t        vbat_cutoff_mv;
    uint16_t        vbat_low_warn_mv;
    uint16_t        vbat_full_mv;
} s40_board_descriptor_t;

/* Returns the active board descriptor selected at build time (S40_BOARD). */
const s40_board_descriptor_t *s40_board_descriptor(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_BOARD_DESCRIPTOR_H */
