#ifndef S40_BOARD_H
#define S40_BOARD_H

/*
 * Haylou S40 Hardware Board Support Package (BSP) Definitions
 * Target SoC: JieLi JL7083F6 (JL708N / AC708N series, silicon codename br50)
 * Architecture: Dual-core 32-bit q32DSP (pi32v2 r3 + IEEE-754 FPU) + P11 (q32s)
 *
 * All constants recovered and verified against stock S40 v1.0.3.0 (app.bin,
 * stream.bin, ANCIF, cfg_tool.bin, config.dat, isd_config.ini) and br50 SDK.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. Silicon, Clock, Memory & XIP NOR Flash Geometry (JL7083F6 / br50)
 * ========================================================================== */
#define S40_SOC_PART_NUMBER             "JL7083F6"
#define S40_SOC_SERIES                  "JL708N"
#define S40_CPU_CODENAME                "br50"
#define S40_CPU_CORE_COUNT              2u

#define S40_BTOSC_HZ                    24000000u   /* 24 MHz differential XOSC */
#define S40_SYS_CLK_DEFAULT_HZ          128000000u  /* 128 MHz stock ceiling */
#define S40_SYS_CLK_MAX_HZ              160000000u  /* 160 MHz turbo ceiling */

/* 384 KB (20-bank) internal SRAM, zero external PSRAM */
#define S40_SRAM_BASE                   0x00100000u
#define S40_SRAM_TOTAL_BYTES            0x00060000u /* 384 KB */
#define S40_SRAM_USABLE_BASE            0x00100300u
#define S40_SRAM_USABLE_BYTES           0x0005FC00u /* 383 KB usable */
#define S40_UPDATA_RAM_ADDR             0x0015FF00u /* Bootloader handover RAM */

/* 64 KB MaskROM exports (maskrom_stubs.ld) */
#define S40_MASKROM_BASE                0x000F0000u
#define S40_MASKROM_SIZE                0x00010000u
#define S40_MASKROM_CHIP_CRC16_ADDR     0x000FFF68u
#define S40_MASKROM_CRC_DECODE_ADDR     0x000FFF6Cu
#define S40_MASKROM_SET_BOOT_STATE_ADDR 0x000FFF78u /* state=2 -> USB DFU ISP */

/* P11 hardware watchdog control register (wdt_p11.c.o) */
#define S40_P11_WDT_CON_ADDR            0x00F2A800u
#define S40_P11_WDT_IRQ_MODE_BIT        (1u << 6)   /* Clear bit 6 -> HW reset */

/* 2 MB internal Dual-IO SPI NOR Flash on PORTF (PF00..PF05) */
#define S40_XIP_APP_BASE                0x04000100u
#define S40_FLASH_SIZE_BYTES            0x00200000u /* 2,097,152 B (16 Mbit) */
#define S40_FLASH_SECTOR_SIZE           0x00001000u /* 4,096 B erase unit */
#define S40_CHIP_KEY                    0x3496u     /* S40 sector cipher key */

/* Dual-Bank & System Partition Offsets in 2 MB NOR */
#define S40_FLASH_BANK1_BASE            0x00001000u /* Bank 1 h1000 header */
#define S40_FLASH_BANK1_PAYLOAD_ADDR    0x00001020u /* Bank 1 payload (+32 B) */
#define S40_FLASH_BANK2_BASE            0x000FB000u /* Bank 2 h1000 header */
#define S40_FLASH_BANK2_PAYLOAD_ADDR    0x000FB020u /* Bank 2 payload (+32 B) */
#define S40_FLASH_BANK_HDR_SIZE         0x00000020u /* 32 B stBOOT_INFO_HEAD */
#define S40_FLASH_BANK_MAX_PAYLOAD      0x000F9000u /* 1,019,904 B max bank cap */

#define S40_FLASH_CRASH_SECTOR_ADDR     0x001F4000u /* 4 KB crash record slot */
#define S40_FLASH_TENTATIVE_META_ADDR   0x001F5000u /* 4 KB tentative boot meta */
#define S40_FLASH_BTIF_ADDR             0x001FD000u /* 4 KB BTIF */
#define S40_FLASH_ANCIF_ADDR            0x001FE000u /* Factory ANCIF (PROTECT!) */
#define S40_FLASH_ANCIF1_ADDR           0x001FE100u /* Factory ANCIF1 (PROTECT!) */
#define S40_FLASH_KEY_MAC_ADDR          0x001FF000u /* Factory MAC/trim (PROTECT!) */

/* ==========================================================================
 * 2. GPIO Numbering & Exact Haylou S40 Pin Assignments (gpio_hw.h stride=16)
 * ========================================================================== */
#define S40_IO_GROUP_STRIDE             16u
#define S40_IO_PORTA(n)                 (0u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_PORTB(n)                 (1u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_PORTC(n)                 (2u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_PORTD(n)                 (3u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_PORTF(n)                 (5u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_PORTP(n)                 (13u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_PORTUSB(n)               (14u * S40_IO_GROUP_STRIDE + (n))
#define S40_IO_NO_CONFIG_PORT           (-1)

/* Board Power, Wakeup & Silicon Bond Pins */
#define S40_PIN_POWER_HOLD              S40_IO_PORTC(3) /* PC03: active-HIGH hold */
#define S40_PIN_EXT_WAKEUP              S40_IO_PORTC(4) /* PC04: rising-edge wake */
#define S40_PIN_RF_CURRENT_BOND         S40_IO_PORTC(7) /* PC07: RF bond - DO NOT DRIVE */
#define S40_PIN_LED_CANDIDATE           S40_IO_PORTC(2) /* PC02: JL_PLED candidate */

/* 6-Axis IMU (ICM-42607-P / 0x60, I2C addr 0x69) & Software I2C0 */
#define S40_PIN_IMU_VDD_EN              S40_IO_PORTC(1) /* PC01: active-HIGH IMU VDD */
#define S40_PIN_I2C0_SCL                S40_IO_PORTB(3) /* PB03: SW I2C0 SCL */
#define S40_PIN_I2C0_SDA                S40_IO_PORTB(2) /* PB02: SW I2C0 SDA */
#define S40_SW_I2C0_DELAY_TICKS         50u
#define S40_IMU_I2C_ADDR_7BIT           0x69u
#define S40_IMU_WHOAMI_ICM42607P        0x60u
#define S40_IMU_WHOAMI_ICM42670P        0x67u

/* USB-C Full-Speed Data & 5V VBUS Sense */
#define S40_PIN_VBUS_LDOIN              S40_IO_PORTP(0)   /* PP00: 5V VPWR/LDOIN */
#define S40_PIN_USB_DP                  S40_IO_PORTUSB(0) /* 0xE0: USB D+ */
#define S40_PIN_USB_DM                  S40_IO_PORTUSB(1) /* 0xE1: USB D- */

/* 5 Differential Analog Microphones & Dedicated Mic Bias Pins */
#define S40_PIN_ADC0_ANCL_FF_P          S40_IO_PORTA(5) /* PA05: Left FF +P (NO UART TX!) */
#define S40_PIN_ADC0_ANCL_FF_N          S40_IO_PORTA(6) /* PA06: Left FF -N */
#define S40_PIN_ADC1_ANCR_FF_P          S40_IO_PORTA(3) /* PA03: Right FF / ENC +P */
#define S40_PIN_ADC1_ANCR_FF_N          S40_IO_PORTA(4) /* PA04: Right FF / ENC -N */
#define S40_PIN_ADC2_TALK_P             S40_IO_PORTD(7) /* PD07: Voice Talk Mic +P */
#define S40_PIN_ADC2_TALK_N             S40_IO_PORTD(8) /* PD08: Voice Talk Mic -N */
#define S40_PIN_ADC2_TALK_BIAS          S40_IO_PORTD(2) /* PD02: AUDIO_MIC_BIAS_CH3 */
#define S40_PIN_ADC3_ANCL_FB_P          S40_IO_PORTA(1) /* PA01: Left FB +P */
#define S40_PIN_ADC3_ANCL_FB_N          S40_IO_PORTA(2) /* PA02: Left FB -N */
#define S40_PIN_ADC4_ANCR_FB_P          S40_IO_PORTD(3) /* PD03: Right FB +P */
#define S40_PIN_ADC4_ANCR_FB_N          S40_IO_PORTD(4) /* PD04: Right FB -N */
#define S40_PIN_ANC_MIC_LDO_PWR         S40_IO_PORTD(9) /* PD09: Shared 4-ANC-mic LDO */

/* ==========================================================================
 * 3. PMU, Triple-Buck DCDC & Charger Safety Invariants
 * ========================================================================== */
#define S40_PMU_DCDC_TYPE               7u  /* PWR_DCDC18_DCDC12_DCDC09 */
#define S40_PMU_VDDIOM_LEVEL            7u  /* VDDIOM_VOL_28V = 2.8 V */
#define S40_PMU_VDDIOW_LEVEL            6u  /* VDDIOW_VOL_27V = 2.7 V */
#define S40_PMU_OSC_TYPE                0u  /* OSC_TYPE_LRC */
#define S40_PMU_SLEEP_EN                1u

/*
 * CRITICAL HARDWARE SAFETY INVARIANT:
 * S40 charges its pouch cell via a standalone external charger IC on the PCB.
 * Internal JL7083F6 VPWR charger MUST stay <= 20 mA and <= 4.20V (enum 8)
 * solely for USB-C VBUS plug/unplug sense without QFN-52 thermal contention.
 */
#define S40_CHARGER_ENABLE              1u
#define S40_CHARGER_POWERON_EN          0u
#define S40_CHARGER_FULL_V_ENUM         8u    /* CHARGE_FULL_V_4199 (4.20 V) */
#define S40_CHARGER_FULL_MV             4200u
#define S40_CHARGER_FULL_MA_ENUM        0u    /* CC/5 */
#define S40_CHARGER_MAX_MA              20u   /* <= 20 mA hard safety ceiling */
#define S40_CHARGER_TRICKLE_MA          10u
#define S40_CHARGER_TRICKLE_REG         0x020Au /* 10 mA | TRICKLE_EN_FLAG */
#define S40_LDO5V_PULLDOWN_EN           1u
#define S40_LDO5V_PULLDOWN_LVL          3u    /* 200 kOhm */
#define S40_LDO5V_ON_FILTER_MS          100u
#define S40_LDO5V_OFF_FILTER_MS         200u
#define S40_LDO5V_KEEP_FILTER_MS        440u

_Static_assert(S40_CHARGER_MAX_MA <= 20u,
               "S40 safety invariant: internal charger current must be <= 20 mA");
_Static_assert(S40_CHARGER_FULL_V_ENUM <= 8u,
               "S40 safety invariant: internal charger voltage must be <= 4.20 V");

/* 12-Point Calibrated LiPo Curve (v1.0.3.0 app.bin @ 0x040AD800) */
#define S40_VBAT_CUTOFF_MV              3100u
#define S40_VBAT_LOW_WARN_MV            3400u
#define S40_VBAT_FULL_CURVE_MV          4120u
#define S40_BATTERY_CURVE_POINTS        12u

/* ==========================================================================
 * 4. Capless Differential Stereo DAC & 5-Channel Differential ADC
 * ========================================================================== */
#define S40_DAC_OUTPUT_LR               0x08u /* True differential L+R */
#define S40_DAC_VCM_CAP_EN              0u    /* Capless VCM - NEVER set 1 */
#define S40_DAC_PERF_HIGH               0u    /* DAC_MODE_HIGH_PERFORMANCE */
#define S40_DAC_L_ANA_GAIN              3u
#define S40_DAC_R_ANA_GAIN              3u
#define S40_DAC_PA_ISEL0                4u
#define S40_DAC_PA_ISEL1                6u
#define S40_DAC_DCC_LEVEL               14u
#define S40_DAC_FADE_EN                 1u
#define S40_DAC_FADE_POINTS             4u
#define S40_DAC_FADE_VOLUME             1u
#define S40_DAC_DMA_BUF_TIME_MS         50u

_Static_assert(S40_DAC_VCM_CAP_EN == 0u,
               "S40 safety invariant: capless differential DAC requires vcm_cap_en == 0");

#define S40_MIC_CHANNEL_COUNT           5u
#define S40_MIC_MODE_DIFF_AC            1u    /* Differential AC-coupled */
#define S40_MIC_BIAS_SEL_ANC_LDO        0x20u /* Shared PD09 LDO */
#define S40_MIC_BIAS_SEL_CH3_PD02       0x08u /* Dedicated PD02 Talk bias */
#define S40_MIC_BIAS_RSEL_DEFAULT       3u
#define S40_MIC_DCC_DEFAULT             1u
#define S40_ADC_DVOL_44K1               25u
#define S40_ADC_DVOL_48K                21u

typedef enum {
    S40_MIC_CH_ADC0_ANCL_FF = 0,
    S40_MIC_CH_ADC1_ANCR_FF = 1,
    S40_MIC_CH_ADC2_TALK    = 2,
    S40_MIC_CH_ADC3_ANCL_FB = 3,
    S40_MIC_CH_ADC4_ANCR_FB = 4
} s40_mic_channel_id_t;

typedef struct {
    uint8_t channel_id;
    uint8_t pin_pos;
    uint8_t pin_neg;
    uint8_t bias_pin;
    uint8_t mic_mode;
    uint8_t bias_sel;
    uint8_t rsel;
    uint8_t dcc;
    uint8_t default_gain;
} s40_mic_hw_cfg_t;

typedef struct {
    uint8_t output_mode;
    uint8_t vcm_cap_en;
    uint8_t performance_mode;
    uint8_t l_ana_gain;
    uint8_t r_ana_gain;
    uint8_t pa_isel0;
    uint8_t pa_isel1;
    uint8_t dcc_level;
    uint8_t fade_en;
    uint8_t fade_points;
    uint8_t fade_volume;
    uint8_t dma_buf_time_ms;
} s40_dac_hw_cfg_t;

/* ==========================================================================
 * 5. PB01 4-Key ADKEY Resistor Ladder & Rescue Chords
 * ========================================================================== */
#define S40_PIN_ADKEY                   S40_IO_PORTB(1) /* PB01, 10k pullup */
#define S40_ADKEY_MAX_ADC               1023u           /* 10-bit SARADC */
#define S40_ADKEY_PULLUP_OHM            10000u          /* Internal 10 kOhm */
#define S40_ADKEY_COUNT                 4u

/* Exact resistor values from v1.0.3.0 adkey_res_table @ 0x040B263C */
#define S40_ADKEY_RES_KEY0_OHM          0u    /* Power / Play-Pause (0 Ohm) */
#define S40_ADKEY_RES_KEY1_OHM          3000u /* [ANC] button (3.0 kOhm) */
#define S40_ADKEY_RES_KEY2_OHM          6200u /* [Vol+] button (6.2 kOhm) */
#define S40_ADKEY_RES_KEY3_OHM          9100u /* [Vol-] button (9.1 kOhm) */

/*
 * Expected 10-bit SARADC codes on PB01 (10 kOhm pull-up to VDDIOM):
 * - Open (no press):              1023
 * - KEY3 [Vol-] (9.1 kOhm):        487
 * - KEY2 [Vol+] (6.2 kOhm):        391
 * - KEY1 [ANC]  (3.0 kOhm):        236
 * - CHORD [ANC]+[Vol-] (2.256k):   188  (parallel 3.0k || 9.1k)
 * - KEY0 [Power] (0 Ohm):            0
 */
#define S40_ADKEY_ADC_KEY0_MAX          60u
#define S40_ADKEY_ADC_CHORD_ANC_VOLM_LO 155u
#define S40_ADKEY_ADC_CHORD_ANC_VOLM_HI 210u
#define S40_ADKEY_ADC_KEY1_ANC_LO       211u
#define S40_ADKEY_ADC_KEY1_ANC_HI       310u
#define S40_ADKEY_ADC_KEY2_VOLP_LO      311u
#define S40_ADKEY_ADC_KEY2_VOLP_HI      440u
#define S40_ADKEY_ADC_KEY3_VOLM_LO      441u
#define S40_ADKEY_ADC_KEY3_VOLM_HI      720u

typedef enum {
    S40_KEY_NONE            = 0,
    S40_KEY_POWER_PLAY      = (1u << 0), /* PB01 0 Ohm */
    S40_KEY_ANC             = (1u << 1), /* PB01 3.0 kOhm */
    S40_KEY_VOL_UP          = (1u << 2), /* PB01 6.2 kOhm */
    S40_KEY_VOL_DOWN        = (1u << 3)  /* PB01 9.1 kOhm */
} s40_key_mask_t;

#define S40_CHORD_ANC_PLUS_VOLDOWN      (S40_KEY_ANC | S40_KEY_VOL_DOWN)

/* Board state & table accessors (implemented in s40_bsp.c) */
const s40_dac_hw_cfg_t *s40_board_get_dac_cfg(void);
const s40_mic_hw_cfg_t *s40_board_get_mic_cfg(uint32_t *out_count);
const uint16_t *s40_board_get_battery_curve_mv(uint32_t *out_points);
uint32_t s40_board_decode_adkey_adc(uint16_t adc_10bit);
uint32_t s40_board_read_keys_mask(void);
bool s40_board_is_vbus_present(void);
uint32_t s40_board_uptime_ms(void);

#ifdef S40_HOST_TEST
void s40_host_set_mock_inputs(uint16_t adkey_adc, uint32_t explicit_key_mask, bool vbus_present);
void s40_host_advance_uptime_ms(uint32_t delta_ms);
uint32_t s40_host_get_p11_wdt_con(void);
bool s40_host_get_pin_level(uint8_t gpio_pin);
#endif

#ifdef __cplusplus
}
#endif

#endif /* S40_BOARD_H */
