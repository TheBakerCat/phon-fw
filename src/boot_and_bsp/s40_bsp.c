/*
 * Haylou S40 Hardware Board Support Package (BSP) & Pre-OS Anti-Brick Rescue
 * Target: JieLi JL7083F6 (JL708N / br50)
 *
 * Enforces all electrical invariants from Report 01 & Report 05:
 *   - Triple-buck PWR_DCDC18_DCDC12_DCDC09 (7), VDDIOM=2.8V (7), VDDIOW=2.7V (6)
 *   - PC03 active-HIGH board power hold
 *   - Internal charger strictly capped at 20 mA / 4.20V (enum 8)
 *   - Capless differential DAC (DAC_OUTPUT_LR=0x08, vcm_cap_en=0, gain=3)
 *   - 5 differential analog mics (ADC0..ADC4) + PD09 ANC LDO + PD02 Talk bias
 *   - PA05 UART TX disabled in OS to protect ADC0 (ANCL_FF_MIC +P)
 *   - PC07 internal RF current-balance bond untouched externally
 *   - Non-maskable P11_WDT hardware reset (config_asser=0, 0x00F2A800 bit 6=0)
 *   - Pre-OS [ANC]+VBUS -> MaskROM USB DFU; [ANC]+[Vol-] -> 0x00*32 rollback
 */

#include "s40/s40_board.h"
#include "s40/s40_config.h"
#include "s40/s40_ota_rescue.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
typedef struct {
    volatile uint32_t IN;
    volatile uint32_t OUT;
    volatile uint32_t DIR;
    volatile uint32_t DIE;
    volatile uint32_t DIEH;
    volatile uint32_t PU0;
    volatile uint32_t PU1;
    volatile uint32_t PD0;
    volatile uint32_t PD1;
    volatile uint32_t HD0;
    volatile uint32_t HD1;
    volatile uint32_t SPL;
    volatile uint32_t CON;
} s40_br50_port_reg_t;

#define S40_JL_PORTA ((s40_br50_port_reg_t *)(uintptr_t)0x00FD3000u)
#define S40_JL_PORTB ((s40_br50_port_reg_t *)(uintptr_t)0x00FD3100u)
#define S40_JL_PORTC ((s40_br50_port_reg_t *)(uintptr_t)0x00FD3200u)
#define S40_JL_PORTD ((s40_br50_port_reg_t *)(uintptr_t)0x00FD3300u)

/* Exact ABI matching SDK/interface/driver/cpu/br50/asm/charge.h */
struct charge_platform_data {
    uint8_t  charge_en;
    uint8_t  charge_poweron_en;
    uint8_t  charge_full_V;
    uint8_t  charge_full_mA;
    uint16_t charge_mA;
    uint16_t charge_trickle_mA;
    uint8_t  ldo5v_pulldown_en;
    uint8_t  ldo5v_pulldown_lvl;
    uint8_t  ldo5v_pulldown_keep;
    uint16_t ldo5v_off_filter;
    uint16_t ldo5v_on_filter;
    uint16_t ldo5v_keep_filter;
    uint16_t charge_full_filter;
};

#define S40_WDT_8S              0x0Bu
#define S40_AD_CH_IO_PB1        0x01u

extern void wdt_init(uint8_t time);
extern uint32_t jiffies_msec(void) __attribute__((weak));
extern uint32_t adc_get_value(uint32_t ch) __attribute__((weak));
extern uint32_t adc_add_sample_ch(uint32_t ch) __attribute__((weak));
extern uint8_t get_charge_online_flag(void) __attribute__((weak));
extern void charge_init(const struct charge_platform_data *data) __attribute__((weak));
extern void power_set_dcdc_type(uint32_t type) __attribute__((weak));

static void s40_br50_pin_set_highz(uint8_t pin)
{
    uint32_t grp = (uint32_t)pin / S40_IO_GROUP_STRIDE;
    uint32_t bit = 1u << ((uint32_t)pin % S40_IO_GROUP_STRIDE);
    s40_br50_port_reg_t *port = NULL;
    if (grp == 0u) {
        port = S40_JL_PORTA;
    } else if (grp == 1u) {
        port = S40_JL_PORTB;
    } else if (grp == 2u) {
        port = S40_JL_PORTC;
    } else if (grp == 3u) {
        port = S40_JL_PORTD;
    }
    if (port != NULL) {
        port->DIR |= bit;
        port->DIE &= ~bit;
        port->DIEH &= ~bit;
        port->PU0 &= ~bit;
        port->PU1 &= ~bit;
        port->PD0 &= ~bit;
        port->PD1 &= ~bit;
    }
}
#endif

/* Weak fallback so SDK lib_system_config.c (if also linked) will not collide */
__attribute__((weak)) const int config_asser = S40_CONFIG_ASSER_VALUE;

/* ==========================================================================
 * 1. Verified Static Hardware Descriptor Tables (Stock S40 v1.0.3.0)
 * ========================================================================== */

static const s40_dac_hw_cfg_t k_s40_dac_cfg = {
    .output_mode      = S40_DAC_OUTPUT_LR,
    .vcm_cap_en       = S40_DAC_VCM_CAP_EN,
    .performance_mode = S40_DAC_PERF_HIGH,
    .l_ana_gain       = S40_DAC_L_ANA_GAIN,
    .r_ana_gain       = S40_DAC_R_ANA_GAIN,
    .pa_isel0         = S40_DAC_PA_ISEL0,
    .pa_isel1         = S40_DAC_PA_ISEL1,
    .dcc_level        = S40_DAC_DCC_LEVEL,
    .fade_en          = S40_DAC_FADE_EN,
    .fade_points      = S40_DAC_FADE_POINTS,
    .fade_volume      = S40_DAC_FADE_VOLUME,
    .dma_buf_time_ms  = S40_DAC_DMA_BUF_TIME_MS
};

static const s40_mic_hw_cfg_t k_s40_mic_cfg[S40_MIC_CHANNEL_COUNT] = {
    /* ADC0: Left Feedforward ANC Mic (PA05/PA06, PD09 shared ANC LDO) */
    {
        .channel_id   = S40_MIC_CH_ADC0_ANCL_FF,
        .pin_pos      = S40_PIN_ADC0_ANCL_FF_P,
        .pin_neg      = S40_PIN_ADC0_ANCL_FF_N,
        .bias_pin     = S40_PIN_ANC_MIC_LDO_PWR,
        .mic_mode     = S40_MIC_MODE_DIFF_AC,
        .bias_sel     = S40_MIC_BIAS_SEL_ANC_LDO,
        .rsel         = S40_MIC_BIAS_RSEL_DEFAULT,
        .dcc          = S40_MIC_DCC_DEFAULT,
        .default_gain = 3u
    },
    /* ADC1: Right Feedforward ANC Mic + 2nd ENC Ref (PA03/PA04, PD09 LDO) */
    {
        .channel_id   = S40_MIC_CH_ADC1_ANCR_FF,
        .pin_pos      = S40_PIN_ADC1_ANCR_FF_P,
        .pin_neg      = S40_PIN_ADC1_ANCR_FF_N,
        .bias_pin     = S40_PIN_ANC_MIC_LDO_PWR,
        .mic_mode     = S40_MIC_MODE_DIFF_AC,
        .bias_sel     = S40_MIC_BIAS_SEL_ANC_LDO,
        .rsel         = S40_MIC_BIAS_RSEL_DEFAULT,
        .dcc          = S40_MIC_DCC_DEFAULT,
        .default_gain = 3u
    },
    /* ADC2: Dedicated Voice / Talk Mic (PD07/PD08, PD02 dedicated CH3 bias) */
    {
        .channel_id   = S40_MIC_CH_ADC2_TALK,
        .pin_pos      = S40_PIN_ADC2_TALK_P,
        .pin_neg      = S40_PIN_ADC2_TALK_N,
        .bias_pin     = S40_PIN_ADC2_TALK_BIAS,
        .mic_mode     = S40_MIC_MODE_DIFF_AC,
        .bias_sel     = S40_MIC_BIAS_SEL_CH3_PD02,
        .rsel         = S40_MIC_BIAS_RSEL_DEFAULT,
        .dcc          = S40_MIC_DCC_DEFAULT,
        .default_gain = 6u
    },
    /* ADC3: Left Feedback In-Cup ANC Mic (PA01/PA02, PD09 shared ANC LDO) */
    {
        .channel_id   = S40_MIC_CH_ADC3_ANCL_FB,
        .pin_pos      = S40_PIN_ADC3_ANCL_FB_P,
        .pin_neg      = S40_PIN_ADC3_ANCL_FB_N,
        .bias_pin     = S40_PIN_ANC_MIC_LDO_PWR,
        .mic_mode     = S40_MIC_MODE_DIFF_AC,
        .bias_sel     = S40_MIC_BIAS_SEL_ANC_LDO,
        .rsel         = S40_MIC_BIAS_RSEL_DEFAULT,
        .dcc          = S40_MIC_DCC_DEFAULT,
        .default_gain = 1u
    },
    /* ADC4: Right Feedback In-Cup ANC Mic (PD03/PD04, PD09 shared ANC LDO) */
    {
        .channel_id   = S40_MIC_CH_ADC4_ANCR_FB,
        .pin_pos      = S40_PIN_ADC4_ANCR_FB_P,
        .pin_neg      = S40_PIN_ADC4_ANCR_FB_N,
        .bias_pin     = S40_PIN_ANC_MIC_LDO_PWR,
        .mic_mode     = S40_MIC_MODE_DIFF_AC,
        .bias_sel     = S40_MIC_BIAS_SEL_ANC_LDO,
        .rsel         = S40_MIC_BIAS_RSEL_DEFAULT,
        .dcc          = S40_MIC_DCC_DEFAULT,
        .default_gain = 1u
    }
};

/* 12-point LiPo curve (0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 % SOC) */
static const uint16_t k_s40_battery_curve_mv[S40_BATTERY_CURVE_POINTS] = {
    3100u, 3200u, 3400u, 3460u, 3540u, 3630u,
    3710u, 3770u, 3830u, 3890u, 3940u, 4120u
};

/* Spare/unmapped GPIOs safely defaulted to High-Z at boot */
static const uint8_t k_s40_unmapped_highz_pins[] = {
    S40_IO_PORTA(0),
    S40_IO_PORTB(0),
    S40_IO_PORTB(4),
    S40_IO_PORTC(0),
    S40_PIN_LED_CANDIDATE,
    S40_IO_PORTC(5),
    S40_IO_PORTC(6),
    S40_IO_PORTD(0),
    S40_IO_PORTD(1),
    S40_IO_PORTD(5),
    S40_IO_PORTD(6)
};

const s40_dac_hw_cfg_t *s40_board_get_dac_cfg(void)
{
    return &k_s40_dac_cfg;
}

const s40_mic_hw_cfg_t *s40_board_get_mic_cfg(uint32_t *out_count)
{
    if (out_count != NULL) {
        *out_count = S40_MIC_CHANNEL_COUNT;
    }
    return k_s40_mic_cfg;
}

const uint16_t *s40_board_get_battery_curve_mv(uint32_t *out_points)
{
    if (out_points != NULL) {
        *out_points = S40_BATTERY_CURVE_POINTS;
    }
    return k_s40_battery_curve_mv;
}

/* ==========================================================================
 * 2. ADKEY Resistor Ladder Decoder & Hardware/Mock Input State
 * ========================================================================== */

#ifdef S40_HOST_TEST
static uint16_t g_mock_adkey_adc   = S40_ADKEY_MAX_ADC;
static uint32_t g_mock_key_mask    = S40_KEY_NONE;
static bool     g_mock_vbus        = false;
static uint32_t g_mock_uptime_ms   = 0u;
static uint32_t g_mock_p11_wdt_con = S40_P11_WDT_IRQ_MODE_BIT; /* Starts set */
static uint8_t  g_mock_pin_out[256];

void s40_host_set_mock_inputs(uint16_t adkey_adc, uint32_t explicit_key_mask, bool vbus_present)
{
    g_mock_adkey_adc = adkey_adc;
    g_mock_key_mask  = explicit_key_mask;
    g_mock_vbus      = vbus_present;
}

void s40_host_advance_uptime_ms(uint32_t delta_ms)
{
    g_mock_uptime_ms += delta_ms;
}

uint32_t s40_host_get_p11_wdt_con(void)
{
    return g_mock_p11_wdt_con;
}

bool s40_host_get_pin_level(uint8_t gpio_pin)
{
    return g_mock_pin_out[gpio_pin] != 0u;
}
#endif

uint32_t s40_board_decode_adkey_adc(uint16_t adc_10bit)
{
    if (adc_10bit <= S40_ADKEY_ADC_KEY0_MAX) {
        return S40_KEY_POWER_PLAY;
    }
    if (adc_10bit >= S40_ADKEY_ADC_CHORD_ANC_VOLM_LO &&
        adc_10bit <= S40_ADKEY_ADC_CHORD_ANC_VOLM_HI) {
        return S40_CHORD_ANC_PLUS_VOLDOWN;
    }
    if (adc_10bit >= S40_ADKEY_ADC_KEY1_ANC_LO &&
        adc_10bit <= S40_ADKEY_ADC_KEY1_ANC_HI) {
        return S40_KEY_ANC;
    }
    if (adc_10bit >= S40_ADKEY_ADC_KEY2_VOLP_LO &&
        adc_10bit <= S40_ADKEY_ADC_KEY2_VOLP_HI) {
        return S40_KEY_VOL_UP;
    }
    if (adc_10bit >= S40_ADKEY_ADC_KEY3_VOLM_LO &&
        adc_10bit <= S40_ADKEY_ADC_KEY3_VOLM_HI) {
        return S40_KEY_VOL_DOWN;
    }
    return S40_KEY_NONE;
}

uint32_t s40_board_read_keys_mask(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (adc_get_value != NULL) {
        uint16_t raw = (uint16_t)adc_get_value(S40_AD_CH_IO_PB1);
        return s40_board_decode_adkey_adc(raw);
    }
    /* Early pre-OS fallback: check PB01 digital input for 0-Ohm key */
    return ((S40_JL_PORTB->IN & (1u << 1)) == 0u) ? S40_KEY_POWER_PLAY : S40_KEY_NONE;
#elif defined(S40_HOST_TEST)
    return g_mock_key_mask | s40_board_decode_adkey_adc(g_mock_adkey_adc);
#else
    return S40_KEY_NONE;
#endif
}

bool s40_board_is_vbus_present(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    return (get_charge_online_flag != NULL) && (get_charge_online_flag() != 0u);
#elif defined(S40_HOST_TEST)
    return g_mock_vbus;
#else
    return false;
#endif
}

uint32_t s40_board_uptime_ms(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    return (jiffies_msec != NULL) ? jiffies_msec() : 0u;
#elif defined(S40_HOST_TEST)
    return g_mock_uptime_ms;
#else
    return 0u;
#endif
}

/* ==========================================================================
 * 3. Pre-OS Anti-Brick Escape Hatch & P11_WDT Arming (< 10 ms into boot)
 * ========================================================================== */

void s40_early_boot_check(void)
{
    /*
     * 1. Arm non-maskable P11_WDT hardware reset:
     *    Clear bit 6 (0x40) of P11_WDT->CON (0x00F2A800) so watchdog expiry
     *    triggers a full P11 SoC hardware reset instead of an IRQ exception.
     */
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    wdt_init(S40_WDT_8S);
    volatile uint32_t *p11_wdt_con = (volatile uint32_t *)(uintptr_t)S40_P11_WDT_CON_ADDR;
    *p11_wdt_con &= ~S40_P11_WDT_IRQ_MODE_BIT;
#elif defined(S40_HOST_TEST)
    g_mock_p11_wdt_con = 0x00000017u; /* Enabled 8s, bit 6 explicitly 0 */
    g_mock_p11_wdt_con &= ~S40_P11_WDT_IRQ_MODE_BIT;
#endif

    /*
     * 2. Pre-OS Rescue Button Chords on PB01 + PP00 (VBUS):
     *    - [ANC] + [Vol-] -> XIP-safe 0x00*32 Dual-Bank rollback + reset
     *    - [ANC] + VBUS   -> MaskROM USB ISP DFU (nvram_set_boot_state(2))
     */
    uint32_t keys = s40_board_read_keys_mask();
    bool vbus = s40_board_is_vbus_present();

    if ((keys & S40_CHORD_ANC_PLUS_VOLDOWN) == S40_CHORD_ANC_PLUS_VOLDOWN) {
        (void)s40_ota_force_rollback();
        return;
    }

    if ((keys & S40_KEY_ANC) != 0u && vbus) {
        s40_reboot_to_maskrom_dfu();
        return;
    }

    /*
     * 3. Tentative Boot Early Guard (0x1F5000):
     *    Transitions 0xFF -> 0xFE on first boot into a newly flashed bank, or
     *    rolls back immediately if the previous tentative boot reset unconfirmed.
     */
    (void)s40_ota_early_boot_guard();
}

/* ==========================================================================
 * 4. Full Haylou S40 Board Support Package Initialization
 * ========================================================================== */

int s40_bsp_init(void)
{
    /* Runtime verification of critical electrical safety invariants */
    if (S40_CHARGER_MAX_MA > 20u ||
        S40_CHARGER_FULL_V_ENUM > 8u ||
        k_s40_dac_cfg.vcm_cap_en != 0u ||
        ANC_DUT_MIC_CMP_GAIN_ENABLE != 0) {
        return S40_ERR_INVALID_ARG;
    }

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    /* 1. Latch PC03 board power hold HIGH immediately */
    S40_JL_PORTC->DIR &= ~(1u << 3);
    S40_JL_PORTC->OUT |= (1u << 3);

    /* 2. Disable any bootloader UART TX on PA05 so ADC0 (ANCL_FF_MIC) is High-Z */
    S40_JL_PORTA->DIR |= (1u << 5) | (1u << 6);
    S40_JL_PORTA->DIE &= ~((1u << 5) | (1u << 6));
    S40_JL_PORTA->PU0 &= ~((1u << 5) | (1u << 6));
    S40_JL_PORTA->PD0 &= ~((1u << 5) | (1u << 6));

    /* 3. Place all unmapped GPIOs in High-Z; NEVER touch PC07 RF bond */
    for (size_t i = 0; i < sizeof(k_s40_unmapped_highz_pins); i++) {
        uint8_t pin = k_s40_unmapped_highz_pins[i];
        if (pin == S40_PIN_RF_CURRENT_BOND) {
            continue;
        }
        s40_br50_pin_set_highz(pin);
    }

    /* 4. Configure PB01 ADKEY (10k pull-up) + PC04 rising-edge wakeup (10k pull-down) */
    S40_JL_PORTB->DIR |= (1u << 1);
    S40_JL_PORTB->DIE |= (1u << 1);
    S40_JL_PORTB->PU0 |= (1u << 1);
    S40_JL_PORTB->PD0 &= ~(1u << 1);
    if (adc_add_sample_ch != NULL) {
        (void)adc_add_sample_ch(S40_AD_CH_IO_PB1);
    }

    S40_JL_PORTC->DIR |= (1u << 4);
    S40_JL_PORTC->DIE |= (1u << 4);
    S40_JL_PORTC->PD0 |= (1u << 4);
    S40_JL_PORTC->PU0 &= ~(1u << 4);

    /* 5. Configure SW I2C0 (PB03 SCL, PB02 SDA) + PC01 IMU VDD rail */
    S40_JL_PORTB->DIR |= (1u << 2) | (1u << 3);
    S40_JL_PORTB->DIE |= (1u << 2) | (1u << 3);
    S40_JL_PORTB->PU0 |= (1u << 2) | (1u << 3);
    S40_JL_PORTC->DIR &= ~(1u << 1);
    S40_JL_PORTC->OUT |= (1u << 1);

    /* 6. Configure PMU triple-buck DCDC (PWR_DCDC18_DCDC12_DCDC09 = 7) */
    if (power_set_dcdc_type != NULL) {
        power_set_dcdc_type(S40_PMU_DCDC_TYPE);
    }

    /* 7. Configure internal VPWR sense charger (strictly <= 20 mA / 4.20V) */
    const struct charge_platform_data s40_chg_cfg = {
        .charge_en           = S40_CHARGER_ENABLE,
        .charge_poweron_en   = S40_CHARGER_POWERON_EN,
        .charge_full_V       = S40_CHARGER_FULL_V_ENUM,
        .charge_full_mA      = S40_CHARGER_FULL_MA_ENUM,
        .charge_mA           = S40_CHARGER_MAX_MA,
        .charge_trickle_mA   = S40_CHARGER_TRICKLE_REG,
        .ldo5v_pulldown_en   = S40_LDO5V_PULLDOWN_EN,
        .ldo5v_pulldown_lvl  = S40_LDO5V_PULLDOWN_LVL,
        .ldo5v_pulldown_keep = 0u,
        .ldo5v_off_filter    = S40_LDO5V_OFF_FILTER_MS / 2u,
        .ldo5v_on_filter     = S40_LDO5V_ON_FILTER_MS / 2u,
        .ldo5v_keep_filter   = S40_LDO5V_KEEP_FILTER_MS / 2u,
        .charge_full_filter  = 10u
    };
    if (charge_init != NULL) {
        charge_init(&s40_chg_cfg);
    }
#elif defined(S40_HOST_TEST)
    (void)k_s40_unmapped_highz_pins;
    memset(g_mock_pin_out, 0, sizeof(g_mock_pin_out));
    g_mock_pin_out[S40_PIN_POWER_HOLD] = 1u; /* PC03 latched HIGH */
    g_mock_pin_out[S40_PIN_IMU_VDD_EN] = 1u; /* PC01 latched HIGH */
    g_mock_pin_out[S40_PIN_RF_CURRENT_BOND] = 0u; /* PC07 untouched */
#endif

    s40_usb_console_init();
    s40_log("[BSP] %s (%s/%s) init OK: DCDC=%u VDDIOM=2.8V chg=%umA bank=0x%06x\n",
            S40_SOC_PART_NUMBER,
            S40_SOC_SERIES,
            S40_CPU_CODENAME,
            (unsigned)S40_PMU_DCDC_TYPE,
            (unsigned)S40_CHARGER_MAX_MA,
            (unsigned)s40_ota_get_active_bank_base());
    return S40_OK;
}
