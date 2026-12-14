#ifndef PHON_BOARDS_GENERIC_BR28_H
#define PHON_BOARDS_GENERIC_BR28_H

/*
 * Generic JieLi JL701N (br28) Reference Board Descriptor
 *
 * Demonstrates hardware-independent board configuration with a standard
 * 400 mAh LiPo OCV curve, flat 0-band driver EQ, and generic pinout.
 */

#include <stddef.h>
#include <stdint.h>

#include "phon/board/descriptor.h"
#include "phon/hal/flash_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_MODEL_ID_GENERIC           0u

#define PHON_BOARD_NAME                  "generic_br28"
#define PHON_BOARD_SLUG                  "generic-br28"
#define PHON_MODEL_NAME                  "Phon Generic BR28"
#define PHON_SOC_PART_NUMBER             "JL701N"
#define PHON_SOC_SERIES                  "JL701N"

#define PHON_BT_NAME_CLASSIC             "Phon-BR28"
#define PHON_BT_NAME_LE                  "Phon-BR28 LE"
#define PHON_USB_VID                     0x3654u
#define PHON_USB_PID                     0x2800u
#define PHON_USB_MANUFACTURER            "Phon Audio"
#define PHON_USB_PRODUCT                 "Phon Generic BR28"
#define PHON_USB_SERIAL                  "BR28-0000001"

/* Generic JL701N Reference GPIO Pin Map */
#define PHON_PIN_POWER_HOLD              PHON_IO_PORTA(0)
#define PHON_PIN_IMU_VDD_EN              PHON_IO_PORTA(1)
#define PHON_PIN_LED_RED                 PHON_IO_PORTA(2)
#define PHON_PIN_LED_WHITE               PHON_IO_PORTA(3)
#define PHON_PIN_LED_CANDIDATE           PHON_PIN_LED_RED
#define PHON_PIN_TOUCH_RIGHT             PHON_IO_PORTB(0)
#define PHON_TOUCH_LPCTM_CH              0u
#define PHON_PIN_ADKEY                   PHON_IO_PORTB(1)
#define PHON_PIN_EXT_WAKEUP              PHON_IO_PORTB(2)
#define PHON_PIN_I2C0_SDA                PHON_IO_PORTB(4)
#define PHON_PIN_I2C0_SCL                PHON_IO_PORTB(5)
#define PHON_PIN_RF_CURRENT_BOND         PHON_PIN_NONE
#define PHON_IMU_I2C_ADDR_7BIT           0x69u

#define PHON_PIN_VBUS_LDOIN              PHON_IO_PORTP(0)
#define PHON_PIN_USB_DP                  PHON_IO_PORTUSB(0)
#define PHON_PIN_USB_DM                  PHON_IO_PORTUSB(1)

#define PHON_PIN_ADC0_ANCL_FF_P          PHON_IO_PORTC(0)
#define PHON_PIN_ADC0_ANCL_FF_N          PHON_IO_PORTC(1)

/* Unmapped GPIO masks (PA02,04,05; PB03,06,07; PC02,03; PD00,01,02) */
#define PHON_UNMAPPED_PORTA_MASK         0x0034u
#define PHON_UNMAPPED_PORTB_MASK         0x00C8u
#define PHON_UNMAPPED_PORTC_MASK         0x000Cu
#define PHON_UNMAPPED_PORTD_MASK         0x0007u

/* PMU, Charger & DAC Safety Configuration */
#define PHON_PMU_DCDC_TYPE               6u
#define PHON_CHARGER_FULL_V_ENUM         8u
#define PHON_CHARGER_MAX_MA              20u
#define PHON_DAC_VCM_CAP_EN              0u
#define PHON_REQUIRE_CAPLESS_DAC         1u

/* ADKEY Ladder Timing */
#define PHON_ADKEY_POWER_LONG_MS         3000u
#define PHON_ADKEY_VOLUME_LONG_MS        800u

/* Standard 400 mAh LiPo OCV Curve */
#define PHON_BATTERY_CAPACITY_MAH        400u
#define PHON_BATTERY_RINT_MOHM           180u
#define PHON_BATTERY_CURVE_POINTS        12u
#define PHON_VBAT_CUTOFF_MV              3150u
#define PHON_VBAT_LOW_WARN_MV            3420u
#define PHON_VBAT_FULL_CURVE_MV          4180u

extern const uint16_t k_generic_br28_battery_curve_mv[PHON_BATTERY_CURVE_POINTS];
extern const uint8_t  k_generic_br28_battery_curve_pct[PHON_BATTERY_CURVE_POINTS];
extern const phon_board_descriptor_t k_phon_board_generic_br28;

#ifdef __cplusplus
}
#endif

#endif /* PHON_BOARDS_GENERIC_BR28_H */
