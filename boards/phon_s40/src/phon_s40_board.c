/*
 * Phon S40 Board Descriptor Data (Pinout, PB01 ADKEY Table, 12-Point LiPo Curve)
 */

#include "s40/boards/phon_s40.h"

/* 12-point calibrated LiPo curve (v1.0.3.0 @ 0x040AD800: 3100..4120 mV) */
const uint16_t k_s40_battery_curve_mv[S40_BATTERY_CURVE_POINTS] = {
    3100u, 3200u, 3400u, 3460u, 3540u, 3630u,
    3710u, 3770u, 3830u, 3890u, 3940u, 4120u
};

const uint8_t k_s40_battery_curve_pct[S40_BATTERY_CURVE_POINTS] = {
    0u, 5u, 10u, 20u, 30u, 40u, 50u, 60u, 70u, 80u, 90u, 100u
};

static const s40_adkey_window_t k_phon_s40_adkey_windows[] = {
    { 0u,                             S40_ADKEY_ADC_KEY0_MAX,          S40_KEY_POWER_PLAY         },
    { S40_ADKEY_ADC_CHORD_ANC_VOLM_LO, S40_ADKEY_ADC_CHORD_ANC_VOLM_HI, S40_CHORD_ANC_PLUS_VOLDOWN },
    { S40_ADKEY_ADC_KEY1_VOLP_LO,      S40_ADKEY_ADC_KEY1_VOLP_HI,      S40_KEY_VOL_UP             },
    { S40_ADKEY_ADC_KEY2_VOLM_LO,      S40_ADKEY_ADC_KEY2_VOLM_HI,      S40_KEY_VOL_DOWN           },
    { S40_ADKEY_ADC_KEY3_ANC_LO,       S40_ADKEY_ADC_KEY3_ANC_HI,       S40_KEY_ANC                },
};

const s40_board_descriptor_t k_s40_board_phon_s40 = {
    .board_name              = S40_BOARD_NAME,
    .model_name              = S40_MODEL_NAME,
    .soc_part_number         = S40_SOC_PART_NUMBER,
    .soc_series              = S40_SOC_SERIES,

    .pin_power_hold          = S40_PIN_POWER_HOLD,
    .pin_imu_vdd_en          = S40_PIN_IMU_VDD_EN,
    .pin_led_primary         = S40_PIN_LED_RED,
    .pin_led_red             = S40_PIN_LED_RED,
    .pin_led_white           = S40_PIN_LED_WHITE,
    .pin_touch_right         = S40_PIN_TOUCH_RIGHT,
    .touch_lpctm_ch          = S40_TOUCH_LPCTM_CH,
    .pin_ext_wakeup          = S40_PIN_EXT_WAKEUP,
    .pin_rf_bond_untouchable = S40_PIN_RF_CURRENT_BOND,

    .pin_adkey               = S40_PIN_ADKEY,
    .pin_i2c0_sda            = S40_PIN_I2C0_SDA,
    .pin_i2c0_scl            = S40_PIN_I2C0_SCL,
    .imu_i2c_addr_7bit       = S40_IMU_I2C_ADDR_7BIT,

    .pin_adc0_ff_p           = S40_PIN_ADC0_ANCL_FF_P,
    .pin_adc0_ff_n           = S40_PIN_ADC0_ANCL_FF_N,

    .pmu_dcdc_type           = S40_PMU_DCDC_TYPE,
    .charger_max_ma          = S40_CHARGER_MAX_MA,
    .charger_full_v_enum     = S40_CHARGER_FULL_V_ENUM,
    .dac_vcm_cap_en          = S40_DAC_VCM_CAP_EN,

    .adkey_windows           = k_phon_s40_adkey_windows,
    .adkey_window_count      = sizeof(k_phon_s40_adkey_windows) / sizeof(k_phon_s40_adkey_windows[0]),
    .adkey_power_long_ms     = S40_ADKEY_POWER_LONG_MS,
    .adkey_volume_long_ms    = S40_ADKEY_VOLUME_LONG_MS,
    .adkey_rescue_chord_mask = S40_CHORD_ANC_PLUS_VOLDOWN,

    .battery_curve_mv        = k_s40_battery_curve_mv,
    .battery_curve_pct       = k_s40_battery_curve_pct,
    .battery_curve_points    = S40_BATTERY_CURVE_POINTS,
    .vbat_cutoff_mv          = S40_VBAT_CUTOFF_MV,
    .vbat_low_warn_mv        = S40_VBAT_LOW_WARN_MV,
    .vbat_full_mv            = S40_VBAT_FULL_CURVE_MV,
};

const s40_board_descriptor_t *s40_board_descriptor(void)
{
    return &k_s40_board_phon_s40;
}
