#ifndef PHON_BOARDS_PHON_S40_H
#define PHON_BOARDS_PHON_S40_H

/*
 * Phon S40 Board Descriptor: Pin Map, PB01 ADKEY Table, Electrical Safety
 * Invariants, and 12-Point Calibrated LiPo Voltage Curve.
 *
 * Primary SoC: JieLi JL7083F6 (JL708N / br50, dual-core q32DSP + P11)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/board/descriptor.h"
#include "phon/hal/flash_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. Silicon & Board Identity Constants
 * ========================================================================== */
#define PHON_BOARD_NAME                  "phon_s40"
#define PHON_BOARD_SLUG                  "s40"
#define PHON_MODEL_NAME                  "Haylou S40"
#define PHON_SOC_PART_NUMBER             "JL7083F6"
#define PHON_SOC_SERIES                  "JL708N"

#define PHON_BT_NAME_CLASSIC             "Phon-S40"
#define PHON_BT_NAME_LE                  "Phon-S40 LE"
#define PHON_USB_VID                     0x3654u
#define PHON_USB_PID                     0x5340u
#define PHON_USB_MANUFACTURER            "Phon Audio"
#define PHON_USB_PRODUCT                 "Phon S40"
#define PHON_USB_SERIAL                  "S40-00000001"

/* ==========================================================================
 * 2. Exact Phon S40 GPIO Pin Numbering (Port Stride = 16, macros in descriptor.h)
 * ========================================================================== */

/* Board Power, Wakeup, Verified Dual-Color LED, Right Touch & Untouchable RF Bond */
#define PHON_PIN_POWER_HOLD              PHON_PIN_NONE    /* No external GPIO hold; P33 PMU latches power */
#define PHON_PIN_IMU_VDD_EN              PHON_IO_PORTC(1) /* PC01: active-HIGH IMU rail */
#define PHON_PIN_LED_RED                 PHON_IO_PORTC(3) /* PC03: Red LED (stock v1.0.3.0 led0, strict High-Z OFF) */
#define PHON_PIN_LED_WHITE               PHON_IO_PORTB(4) /* PB04: White LED (stock v1.0.3.0 led1, strict High-Z OFF) */
#define PHON_PIN_LED_CANDIDATE           PHON_PIN_LED_RED /* Legacy compatibility alias */
#define PHON_PIN_TOUCH_RIGHT             PHON_IO_PORTB(0) /* PB00: Right earcup touch (P11 LPCTM0 ch 0) */
#define PHON_TOUCH_LPCTM_CH              0u
#define PHON_PIN_EXT_WAKEUP              PHON_IO_PORTC(4) /* PC04: rising-edge wakeup */
#define PHON_PIN_RF_CURRENT_BOND         PHON_IO_PORTC(7) /* PC07: RF bond - DO NOT TOUCH */

/* Software I2C0 (6-Axis IMU @ 0x69) & PB01 4-Key ADKEY */
#define PHON_PIN_ADKEY                   PHON_IO_PORTB(1) /* PB01: 4-button ADKEY */
#define PHON_PIN_I2C0_SDA                PHON_IO_PORTB(2) /* PB02: SW I2C0 SDA */
#define PHON_PIN_I2C0_SCL                PHON_IO_PORTB(3) /* PB03: SW I2C0 SCL */
#define PHON_IMU_I2C_ADDR_7BIT           0x69u
#define PHON_IMU_WHOAMI_ICM42607P        0x60u
#define PHON_IMU_WHOAMI_ICM42670P        0x67u

/* USB-C VBUS Sense & Full-Speed Data */
#define PHON_PIN_VBUS_LDOIN              PHON_IO_PORTP(0)
#define PHON_PIN_USB_DP                  PHON_IO_PORTUSB(0)
#define PHON_PIN_USB_DM                  PHON_IO_PORTUSB(1)

/* 5 Differential Analog Microphones (ADC0..ADC4) & Dedicated Bias Rails */
#define PHON_PIN_ADC0_ANCL_FF_P          PHON_IO_PORTA(5) /* PA05: Left FF +P (NO UART TX) */
#define PHON_PIN_ADC0_ANCL_FF_N          PHON_IO_PORTA(6) /* PA06: Left FF -N */
#define PHON_PIN_ADC1_ANCR_FF_P          PHON_IO_PORTA(3) /* PA03: Right FF +P */
#define PHON_PIN_ADC1_ANCR_FF_N          PHON_IO_PORTA(4) /* PA04: Right FF -N */
#define PHON_PIN_ADC2_TALK_P             PHON_IO_PORTD(7) /* PD07: Voice Talk +P */
#define PHON_PIN_ADC2_TALK_N             PHON_IO_PORTD(8) /* PD08: Voice Talk -N */
#define PHON_PIN_ADC2_TALK_BIAS          PHON_IO_PORTD(2) /* PD02: Talk mic bias */
#define PHON_PIN_ADC3_ANCL_FB_P          PHON_IO_PORTA(1) /* PA01: Left FB +P */
#define PHON_PIN_ADC3_ANCL_FB_N          PHON_IO_PORTA(2) /* PA02: Left FB -N */
#define PHON_PIN_ADC4_ANCR_FB_P          PHON_IO_PORTD(3) /* PD03: Right FB +P */
#define PHON_PIN_ADC4_ANCR_FB_N          PHON_IO_PORTD(4) /* PD04: Right FB -N */
#define PHON_PIN_ANC_MIC_LDO_PWR         PHON_IO_PORTD(9) /* PD09: Shared 4-ANC-mic LDO */

/* Verified Unmapped/LED Port Masks (PA00; PB00,04; PC00,03,05,06; PD00,01,05,06; PC02 untouched) */
#define PHON_UNMAPPED_PORTA_MASK         0x0001u
#define PHON_UNMAPPED_PORTB_MASK         0x0011u
#define PHON_UNMAPPED_PORTC_MASK         0x0069u
#define PHON_UNMAPPED_PORTD_MASK         0x0063u

/* ==========================================================================
 * 3. PMU, Capless Differential DAC & <= 20 mA Charger Safety Invariants
 * ========================================================================== */
#define PHON_PMU_DCDC_TYPE               6u    /* PWR_DCDC18_DCDC12 (DCDC09 unpopulated; DVDD shorted to DVDD2) */
#define PHON_CHARGER_FULL_V_ENUM         8u    /* <= 4.20 V (CHARGE_FULL_V_4199) */
#define PHON_CHARGER_MAX_MA              20u   /* <= 20 mA VPWR sense ceiling */
#define PHON_DAC_VCM_CAP_EN              0u    /* Capless differential speaker */
#define PHON_REQUIRE_CAPLESS_DAC         1u

_Static_assert(PHON_PMU_DCDC_TYPE == 6u,
               "S40 safety invariant: DCDC09 is unpopulated; must use PWR_DCDC18_DCDC12 (6)");
_Static_assert(PHON_CHARGER_MAX_MA <= 20u,
               "S40 safety invariant: internal charger current must stay <= 20 mA");
_Static_assert(PHON_CHARGER_FULL_V_ENUM <= 8u,
               "S40 safety invariant: internal charger voltage must stay <= 4.20 V");
_Static_assert(PHON_DAC_VCM_CAP_EN == 0u,
               "S40 safety invariant: capless differential DAC requires vcm_cap_en == 0");
_Static_assert(PHON_PIN_LED_RED == PHON_IO_PORTC(3),
               "S40 hardware invariant: Red LED (led0) is PC03 (35)");
_Static_assert(PHON_PIN_LED_WHITE == PHON_IO_PORTB(4),
               "S40 hardware invariant: White LED (led1) is PB04 (20)");
_Static_assert(PHON_PIN_POWER_HOLD == PHON_PIN_NONE ||
               (PHON_PIN_POWER_HOLD != PHON_PIN_LED_RED &&
                PHON_PIN_POWER_HOLD != PHON_PIN_LED_WHITE),
               "S40 hardware invariant: power hold must never collide with LED pins");

/* ==========================================================================
 * 4. PB01 4-Button ADKEY Resistor-Ladder Windows & Press Timings
 *    Hardware measurements (10-bit SARADC):
 *      Power/Play (2):      0 ..  60  (0 Ohm)
 *      Vol+ (215):       195 .. 231  (3.0 kOhm)
 *      ANC+Vol- (252):   240 .. 266  (rollback chord)
 *      Vol- (362):       311 .. 400  (6.2 kOhm)
 *      ANC (455):        417 .. 720  (9.1 kOhm)
 * ========================================================================== */
#define PHON_ADKEY_ADC_KEY3_ANC_LO       417u
#define PHON_ADKEY_ADC_KEY3_ANC_HI       720u

#define PHON_ADKEY_POWER_LONG_MS         3000u
#define PHON_ADKEY_VOLUME_LONG_MS         800u

/* ==========================================================================
 * 5. 12-Point Calibrated LiPo Voltage Curve (3100..4120 mV) & Driver Curve
 * ========================================================================== */
#define PHON_BATTERY_CAPACITY_MAH        650u
#define PHON_BATTERY_RINT_MOHM           195u
#define PHON_BATTERY_CURVE_POINTS        12u
#define PHON_VBAT_CUTOFF_MV              3100u
#define PHON_VBAT_LOW_WARN_MV            3400u
#define PHON_VBAT_FULL_CURVE_MV          4120u

#define PHON_S40_DRIVER_CURVE_SLOTS          12u
#define PHON_S40_DRIVER_CURVE_GLOBAL_GAIN_DB 4.00f

/* SOC knots (%): {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100} */
extern const uint16_t k_phon_battery_curve_mv[PHON_BATTERY_CURVE_POINTS];
extern const uint8_t  k_phon_battery_curve_pct[PHON_BATTERY_CURVE_POINTS];
extern const phon_driver_curve_band_t k_phon_s40_driver_curve[PHON_S40_DRIVER_CURVE_SLOTS];
extern const size_t k_phon_s40_driver_curve_count;
extern const phon_board_descriptor_t k_phon_board_phon_s40;

#ifdef __cplusplus
}
#endif

#endif /* PHON_BOARDS_PHON_S40_H */
