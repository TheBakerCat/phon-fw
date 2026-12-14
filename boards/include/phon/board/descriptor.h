#ifndef PHON_BOARD_DESCRIPTOR_H
#define PHON_BOARD_DESCRIPTOR_H

/*
 * Board Layer Contract (boards/<name>/)
 *
 * Separates board-specific identity, pinout, ADKEY resistor ladder windows,
 * LiPo voltage curve, flash geometry, Stage-1 driver curve, and PMU/charger
 * safety ceilings from reusable BSP, core, and platform layers.
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * Generic JieLi GPIO Port Addressing (Port Stride = 16)
 * ========================================================================== */
#define PHON_IO_GROUP_STRIDE             16u
#define PHON_IO_PORTA(n)                 ((uint8_t)(0u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_IO_PORTB(n)                 ((uint8_t)(1u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_IO_PORTC(n)                 ((uint8_t)(2u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_IO_PORTD(n)                 ((uint8_t)(3u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_IO_PORTF(n)                 ((uint8_t)(5u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_IO_PORTP(n)                 ((uint8_t)(13u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_IO_PORTUSB(n)               ((uint8_t)(14u * PHON_IO_GROUP_STRIDE + (n)))
#define PHON_PIN_NONE                    0xFFu

/* ==========================================================================
 * Generic Logical Key Masks & ADKEY Defaults
 * ========================================================================== */
#define PHON_ADKEY_MAX_ADC               1023u

typedef enum {
    PHON_KEY_NONE       = 0u,
    PHON_KEY_POWER_PLAY = (1u << 0),
    PHON_KEY_ANC        = (1u << 1),
    PHON_KEY_VOL_UP     = (1u << 2),
    PHON_KEY_VOL_DOWN   = (1u << 3)
} phon_key_mask_t;

#define PHON_CHORD_ANC_PLUS_VOLDOWN      (PHON_KEY_ANC | PHON_KEY_VOL_DOWN)

typedef struct {
    uint16_t adc_min;
    uint16_t adc_max;
    uint32_t key_mask;
} phon_adkey_window_t;

/* ==========================================================================
 * Board-Owned Stage-1 Acoustic Driver Curve Band Contract
 * ========================================================================== */
typedef enum {
    PHON_DRIVER_BAND_PEQ       = 0u, /* matches PHON_BIQUAD_PEAKING */
    PHON_DRIVER_BAND_HPF       = 3u, /* matches PHON_BIQUAD_HPF */
    PHON_DRIVER_BAND_LOW_SHELF = 4u, /* matches PHON_BIQUAD_LOW_SHELF */
    PHON_DRIVER_BAND_BYPASS    = 99u
} phon_driver_band_type_t;

typedef struct {
    uint8_t type;       /* phon_driver_band_type_t */
    uint8_t is_slope;   /* 1 if q is shelf slope S (not Q) */
    float   freq_hz;
    float   q;
    float   gain_db;
} phon_driver_curve_band_t;

/* ==========================================================================
 * Complete Board Descriptor Contract
 * ========================================================================== */
typedef struct {
    const char *board_name;
    const char *board_slug;
    const char *model_name;
    const char *soc_part_number;
    const char *soc_series;

    /* Bluetooth & GATT Identity / Capabilities */
    const char *bt_name_classic;
    const char *bt_name_le;
    uint8_t     bt_model_id;
    uint16_t    bt_beacon_model_id;
    uint32_t    bt_supported_codecs;
    uint64_t    bt_feature_flags;
    uint8_t     bt_fallback_mac_prefix[3];

    /* USB Composite Device Identity */
    uint16_t    usb_vid;
    uint16_t    usb_pid;
    const char *usb_manufacturer;
    const char *usb_product;
    const char *usb_serial;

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

    /* USB & VBUS sense pins */
    uint8_t pin_vbus_ldoin;
    uint8_t pin_usb_dp;
    uint8_t pin_usb_dm;

    /* ADKEY & I2C bus pins */
    uint8_t pin_adkey;
    uint8_t pin_i2c0_sda;
    uint8_t pin_i2c0_scl;
    uint8_t imu_i2c_addr_7bit;

    /* Analog mic pins that must stay High-Z (protected from UART TX) */
    uint8_t pin_adc0_ff_p;
    uint8_t pin_adc0_ff_n;

    /* Verified unmapped GPIO masks for safe interactive probing */
    uint16_t unmapped_porta_mask;
    uint16_t unmapped_portb_mask;
    uint16_t unmapped_portc_mask;
    uint16_t unmapped_portd_mask;

    /* PMU, charger, and DAC electrical configuration & safety ceilings */
    uint8_t  pmu_dcdc_type;
    uint16_t charger_max_ma;
    uint8_t  charger_full_v_enum;
    uint8_t  dac_vcm_cap_en;
    uint16_t charger_safety_max_ma;
    uint8_t  charger_safety_full_v_enum;
    uint8_t  require_capless_dac;

    /* ADKEY ladder table and press timing defaults */
    const phon_adkey_window_t *adkey_windows;
    size_t                    adkey_window_count;
    uint32_t                  adkey_power_long_ms;
    uint32_t                  adkey_volume_long_ms;
    uint32_t                  adkey_rescue_chord_mask;

    /* Battery capacity, R_int, and calibrated LiPo OCV -> SOC lookup table */
    uint16_t        battery_capacity_mah;
    uint16_t        battery_rint_mohm;
    const uint16_t *battery_curve_mv;
    const uint8_t  *battery_curve_pct;
    size_t          battery_curve_points;
    uint16_t        vbat_cutoff_mv;
    uint16_t        vbat_low_warn_mv;
    uint16_t        vbat_full_mv;

    /* Flash geometry & packing metadata */
    uint32_t flash_size_bytes;
    uint32_t bank1_offset;
    uint32_t bank2_offset;
    uint32_t bank_max_bytes;
    uint32_t anc_factory_offset;
    uint32_t kv_offset;
    uint32_t crash_offset;
    uint32_t tentative_offset;
    uint16_t ufw_chip_key;

    /* Stage-1 factory acoustic driver compensation curve */
    const phon_driver_curve_band_t *driver_curve_bands;
    size_t                         driver_curve_count;
    float                          driver_curve_global_gain_db;
} phon_board_descriptor_t;

/* Returns the active board descriptor selected at build time (PHON_BOARD). */
const phon_board_descriptor_t *phon_board_descriptor(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_BOARD_DESCRIPTOR_H */
