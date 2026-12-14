/*
 * Phon S40 Board Descriptor Data (Pinout, PB01 ADKEY Table, 12-Point LiPo Curve)
 */

#include "phon/boards/phon_s40.h"
#include "phon/proto/beacon_wire.h"
#include "phon/proto/gatt_wire.h"

/* 12-point calibrated LiPo curve (v1.0.3.0 @ 0x040AD800: 3100..4120 mV) */
const uint16_t k_phon_battery_curve_mv[PHON_BATTERY_CURVE_POINTS] = {
    3100u, 3200u, 3400u, 3460u, 3540u, 3630u,
    3710u, 3770u, 3830u, 3890u, 3940u, 4120u
};

const uint8_t k_phon_battery_curve_pct[PHON_BATTERY_CURVE_POINTS] = {
    0u, 5u, 10u, 20u, 30u, 40u, 50u, 60u, 70u, 80u, 90u, 100u
};

static const phon_adkey_window_t k_phon_s40_adkey_windows[] = {
    { 0u,                             60u,  PHON_KEY_POWER_PLAY         },
    { 240u,                           266u, PHON_CHORD_ANC_PLUS_VOLDOWN },
    { 195u,                           231u, PHON_KEY_VOL_UP             },
    { 311u,                           400u, PHON_KEY_VOL_DOWN           },
    { 417u,                           720u, PHON_KEY_ANC                },
};

const phon_board_descriptor_t k_phon_board_phon_s40 = {
    .board_name                  = PHON_BOARD_NAME,
    .board_slug                  = PHON_BOARD_SLUG,
    .model_name                  = PHON_MODEL_NAME,
    .soc_part_number             = PHON_SOC_PART_NUMBER,
    .soc_series                  = PHON_SOC_SERIES,

    .bt_name_classic             = PHON_BT_NAME_CLASSIC,
    .bt_name_le                  = PHON_BT_NAME_LE,
    .bt_model_id                 = PHON_MODEL_ID_S40,
    .bt_beacon_model_id          = PHON_BEACON_MODEL_S40,
    .bt_supported_codecs         = PHON_S40_SUPPORTED_CODECS,
    .bt_feature_flags            = PHON_S40_FEATURE_FLAGS,
    .bt_fallback_mac_prefix      = { 'S', '4', '0' },

    .usb_vid                     = PHON_USB_VID,
    .usb_pid                     = PHON_USB_PID,
    .usb_manufacturer            = PHON_USB_MANUFACTURER,
    .usb_product                 = PHON_USB_PRODUCT,
    .usb_serial                  = PHON_USB_SERIAL,

    .pin_power_hold              = PHON_PIN_POWER_HOLD,
    .pin_imu_vdd_en              = PHON_PIN_IMU_VDD_EN,
    .pin_led_primary             = PHON_PIN_LED_RED,
    .pin_led_red                 = PHON_PIN_LED_RED,
    .pin_led_white               = PHON_PIN_LED_WHITE,
    .pin_touch_right             = PHON_PIN_TOUCH_RIGHT,
    .touch_lpctm_ch              = PHON_TOUCH_LPCTM_CH,
    .pin_ext_wakeup              = PHON_PIN_EXT_WAKEUP,
    .pin_rf_bond_untouchable     = PHON_PIN_RF_CURRENT_BOND,

    .pin_vbus_ldoin              = PHON_PIN_VBUS_LDOIN,
    .pin_usb_dp                  = PHON_PIN_USB_DP,
    .pin_usb_dm                  = PHON_PIN_USB_DM,

    .pin_adkey                   = PHON_PIN_ADKEY,
    .pin_i2c0_sda                = PHON_PIN_I2C0_SDA,
    .pin_i2c0_scl                = PHON_PIN_I2C0_SCL,
    .imu_i2c_addr_7bit           = PHON_IMU_I2C_ADDR_7BIT,

    .pin_adc0_ff_p               = PHON_PIN_ADC0_ANCL_FF_P,
    .pin_adc0_ff_n               = PHON_PIN_ADC0_ANCL_FF_N,

    .unmapped_porta_mask         = PHON_UNMAPPED_PORTA_MASK,
    .unmapped_portb_mask         = PHON_UNMAPPED_PORTB_MASK,
    .unmapped_portc_mask         = PHON_UNMAPPED_PORTC_MASK,
    .unmapped_portd_mask         = PHON_UNMAPPED_PORTD_MASK,

    .pmu_dcdc_type               = PHON_PMU_DCDC_TYPE,
    .charger_max_ma              = PHON_CHARGER_MAX_MA,
    .charger_full_v_enum         = PHON_CHARGER_FULL_V_ENUM,
    .dac_vcm_cap_en              = PHON_DAC_VCM_CAP_EN,
    .charger_safety_max_ma       = PHON_CHARGER_MAX_MA,
    .charger_safety_full_v_enum  = PHON_CHARGER_FULL_V_ENUM,
    .require_capless_dac         = PHON_REQUIRE_CAPLESS_DAC,

    .adkey_windows               = k_phon_s40_adkey_windows,
    .adkey_window_count          = sizeof(k_phon_s40_adkey_windows) / sizeof(k_phon_s40_adkey_windows[0]),
    .adkey_power_long_ms         = PHON_ADKEY_POWER_LONG_MS,
    .adkey_volume_long_ms        = PHON_ADKEY_VOLUME_LONG_MS,
    .adkey_rescue_chord_mask     = PHON_CHORD_ANC_PLUS_VOLDOWN,

    .battery_capacity_mah        = PHON_BATTERY_CAPACITY_MAH,
    .battery_rint_mohm           = PHON_BATTERY_RINT_MOHM,
    .battery_curve_mv            = k_phon_battery_curve_mv,
    .battery_curve_pct           = k_phon_battery_curve_pct,
    .battery_curve_points        = PHON_BATTERY_CURVE_POINTS,
    .vbat_cutoff_mv              = PHON_VBAT_CUTOFF_MV,
    .vbat_low_warn_mv            = PHON_VBAT_LOW_WARN_MV,
    .vbat_full_mv                = PHON_VBAT_FULL_CURVE_MV,

    .flash_size_bytes            = PHON_FLASH_SIZE_BYTES,
    .bank1_offset                = PHON_FLASH_BANK1_BASE,
    .bank2_offset                = PHON_FLASH_BANK2_BASE,
    .bank_max_bytes              = PHON_FLASH_BANK_MAX_PAYLOAD,
    .anc_factory_offset          = PHON_FLASH_ANCIF_ADDR,
    .kv_offset                   = PHON_FLASH_KV_SECTOR_A_ADDR,
    .crash_offset                = PHON_FLASH_CRASH_SECTOR_ADDR,
    .tentative_offset            = PHON_FLASH_TENTATIVE_META_ADDR,
    .ufw_chip_key                = PHON_CHIP_KEY,

    .driver_curve_bands          = k_phon_s40_driver_curve,
    .driver_curve_count          = PHON_S40_DRIVER_CURVE_SLOTS,
    .driver_curve_global_gain_db = PHON_S40_DRIVER_CURVE_GLOBAL_GAIN_DB,
};

const phon_board_descriptor_t *phon_board_descriptor(void)
{
    return &k_phon_board_phon_s40;
}
