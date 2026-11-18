#ifndef S40_BSP_BOARD_PINS_H
#define S40_BSP_BOARD_PINS_H

/*
 * Haylou S40 Hardware Pin Map, Electrical Invariants & LiPo Voltage Curve
 * Target SoC: JieLi JL7083F6 (JL708N / br50, dual-core q32DSP + P11)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. Silicon, Flash Partition & Memory Geometry Constants
 * ========================================================================== */
#define S40_SOC_PART_NUMBER             "JL7083F6"
#define S40_SOC_SERIES                  "JL708N"
#define S40_FLASH_SIZE_BYTES            0x00200000u /* 2 MB Dual-IO NOR */
#define S40_FLASH_SECTOR_SIZE           0x00001000u /* 4 KB erase unit */
#define S40_CHIP_KEY                    0x3496u

#define S40_FLASH_BANK1_BASE            0x00001000u
#define S40_FLASH_BANK1_PAYLOAD_ADDR    0x00001020u
#define S40_FLASH_BANK2_BASE            0x000FB000u
#define S40_FLASH_BANK2_PAYLOAD_ADDR    0x000FB020u
#define S40_FLASH_BANK_HDR_SIZE         0x00000020u
#define S40_FLASH_BANK_MAX_PAYLOAD      0x000F7000u /* 988 KB: 0x0FB020 + 0x0F7000 = 0x1F2020 <= 0x1F3000 */

#define S40_FLASH_TENTATIVE_META_ADDR   0x001F3000u /* 4 KB Tentative Boot Guard (0x1F3000..0x1F3FFF) */
#define S40_FLASH_CRASH_SECTOR_ADDR     0x001F4000u /* 4 KB Crash & Diagnostics (0x1F4000..0x1F4FFF) */
#define S40_FLASH_VM_ADDR               0x001F5000u /* 32 KB Factory/SDK VM syscfg (0x1F5000..0x1FCFFF, PROTECT) */
#define S40_FLASH_BTIF_ADDR             0x001FD000u /* 4 KB Factory BTIF (PROTECT) */
#define S40_FLASH_ANCIF_ADDR            0x001FE000u /* Factory ANCIF (PROTECT) */
#define S40_FLASH_ANCIF1_ADDR           0x001FE100u /* Factory ANCIF1 (PROTECT) */
#define S40_FLASH_KEY_MAC_ADDR          0x001FF000u /* Factory MAC/trim (PROTECT) */

_Static_assert((S40_FLASH_BANK2_PAYLOAD_ADDR + S40_FLASH_BANK_MAX_PAYLOAD) <= S40_FLASH_TENTATIVE_META_ADDR,
               "S40 flash map invariant: Bank 2 payload must never overlap 0x1F3000 tentative boot sector");
_Static_assert((S40_FLASH_TENTATIVE_META_ADDR + S40_FLASH_SECTOR_SIZE) <= S40_FLASH_CRASH_SECTOR_ADDR,
               "S40 flash map invariant: 0x1F3000 tentative boot sector must precede 0x1F4000 crash sector");
_Static_assert((S40_FLASH_CRASH_SECTOR_ADDR + S40_FLASH_SECTOR_SIZE) <= S40_FLASH_VM_ADDR,
               "S40 flash map invariant: 0x1F4000 crash sector must never overlap 0x1F5000 VM partition");

/* ==========================================================================
 * 2. Exact S40 GPIO Pin Numbering (Port Stride = 16)
 * ========================================================================== */
#define S40_IO_GROUP_STRIDE             16u
#define S40_IO_PORTA(n)                 ((uint8_t)(0u * S40_IO_GROUP_STRIDE + (n)))
#define S40_IO_PORTB(n)                 ((uint8_t)(1u * S40_IO_GROUP_STRIDE + (n)))
#define S40_IO_PORTC(n)                 ((uint8_t)(2u * S40_IO_GROUP_STRIDE + (n)))
#define S40_IO_PORTD(n)                 ((uint8_t)(3u * S40_IO_GROUP_STRIDE + (n)))
#define S40_IO_PORTF(n)                 ((uint8_t)(5u * S40_IO_GROUP_STRIDE + (n)))
#define S40_IO_PORTP(n)                 ((uint8_t)(13u * S40_IO_GROUP_STRIDE + (n)))
#define S40_IO_PORTUSB(n)               ((uint8_t)(14u * S40_IO_GROUP_STRIDE + (n)))

/* Board Power, Wakeup, LED Candidate & Untouchable RF Bond */
#define S40_PIN_POWER_HOLD              S40_IO_PORTC(3) /* PC03: active-HIGH hold */
#define S40_PIN_IMU_VDD_EN              S40_IO_PORTC(1) /* PC01: active-HIGH IMU rail */
#define S40_PIN_LED_CANDIDATE           S40_IO_PORTC(2) /* PC02: primary LED candidate */
#define S40_PIN_EXT_WAKEUP              S40_IO_PORTC(4) /* PC04: rising-edge wakeup */
#define S40_PIN_RF_CURRENT_BOND         S40_IO_PORTC(7) /* PC07: RF bond - DO NOT TOUCH */

/* Software I2C0 (6-Axis IMU @ 0x69) & PB01 4-Key ADKEY */
#define S40_PIN_ADKEY                   S40_IO_PORTB(1) /* PB01: 4-button ADKEY */
#define S40_PIN_I2C0_SDA                S40_IO_PORTB(2) /* PB02: SW I2C0 SDA */
#define S40_PIN_I2C0_SCL                S40_IO_PORTB(3) /* PB03: SW I2C0 SCL */
#define S40_IMU_I2C_ADDR_7BIT           0x69u
#define S40_IMU_WHOAMI_ICM42607P        0x60u
#define S40_IMU_WHOAMI_ICM42670P        0x67u

/* USB-C VBUS Sense & Full-Speed Data */
#define S40_PIN_VBUS_LDOIN              S40_IO_PORTP(0)
#define S40_PIN_USB_DP                  S40_IO_PORTUSB(0)
#define S40_PIN_USB_DM                  S40_IO_PORTUSB(1)

/* 5 Differential Analog Microphones (ADC0..ADC4) & Dedicated Bias Rails */
#define S40_PIN_ADC0_ANCL_FF_P          S40_IO_PORTA(5) /* PA05: Left FF +P (NO UART TX) */
#define S40_PIN_ADC0_ANCL_FF_N          S40_IO_PORTA(6) /* PA06: Left FF -N */
#define S40_PIN_ADC1_ANCR_FF_P          S40_IO_PORTA(3) /* PA03: Right FF +P */
#define S40_PIN_ADC1_ANCR_FF_N          S40_IO_PORTA(4) /* PA04: Right FF -N */
#define S40_PIN_ADC2_TALK_P             S40_IO_PORTD(7) /* PD07: Voice Talk +P */
#define S40_PIN_ADC2_TALK_N             S40_IO_PORTD(8) /* PD08: Voice Talk -N */
#define S40_PIN_ADC2_TALK_BIAS          S40_IO_PORTD(2) /* PD02: Talk mic bias */
#define S40_PIN_ADC3_ANCL_FB_P          S40_IO_PORTA(1) /* PA01: Left FB +P */
#define S40_PIN_ADC3_ANCL_FB_N          S40_IO_PORTA(2) /* PA02: Left FB -N */
#define S40_PIN_ADC4_ANCR_FB_P          S40_IO_PORTD(3) /* PD03: Right FB +P */
#define S40_PIN_ADC4_ANCR_FB_N          S40_IO_PORTD(4) /* PD04: Right FB -N */
#define S40_PIN_ANC_MIC_LDO_PWR         S40_IO_PORTD(9) /* PD09: Shared 4-ANC-mic LDO */

/* Verified Unmapped Port Masks (PA00; PB00,04; PC00,02,05,06; PD00,01,05,06) */
#define S40_UNMAPPED_PORTA_MASK         0x0001u
#define S40_UNMAPPED_PORTB_MASK         0x0011u
#define S40_UNMAPPED_PORTC_MASK         0x0065u
#define S40_UNMAPPED_PORTD_MASK         0x0063u

/* ==========================================================================
 * 3. PMU, Capless Differential DAC & <= 20 mA Charger Safety Invariants
 * ========================================================================== */
#define S40_PMU_DCDC_TYPE               6u    /* PWR_DCDC18_DCDC12 (DCDC09 unpopulated; DVDD shorted to DVDD2) */
#define S40_CHARGER_FULL_V_ENUM         8u    /* <= 4.20 V (CHARGE_FULL_V_4199) */
#define S40_CHARGER_MAX_MA              20u   /* <= 20 mA VPWR sense ceiling */
#define S40_DAC_VCM_CAP_EN              0u    /* Capless differential speaker */

_Static_assert(S40_PMU_DCDC_TYPE == 6u,
               "S40 safety invariant: DCDC09 is unpopulated; must use PWR_DCDC18_DCDC12 (6)");

_Static_assert(S40_CHARGER_MAX_MA <= 20u,
               "S40 safety invariant: internal charger current must stay <= 20 mA");
_Static_assert(S40_CHARGER_FULL_V_ENUM <= 8u,
               "S40 safety invariant: internal charger voltage must stay <= 4.20 V");
_Static_assert(S40_DAC_VCM_CAP_EN == 0u,
               "S40 safety invariant: capless differential DAC requires vcm_cap_en == 0");

/* ==========================================================================
 * 4. 12-Point Calibrated LiPo Voltage Curve (3100..4120 mV)
 * ========================================================================== */
#define S40_BATTERY_CURVE_POINTS        12u
#define S40_VBAT_CUTOFF_MV              3100u
#define S40_VBAT_LOW_WARN_MV            3400u
#define S40_VBAT_FULL_CURVE_MV          4120u

/* SOC knots (%): {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100} */
extern const uint16_t k_s40_battery_curve_mv[S40_BATTERY_CURVE_POINTS];
extern const uint8_t  k_s40_battery_curve_pct[S40_BATTERY_CURVE_POINTS];

const uint16_t *s40_bsp_get_battery_curve_mv(size_t *out_points);

#ifdef __cplusplus
}
#endif

#endif /* S40_BSP_BOARD_PINS_H */
