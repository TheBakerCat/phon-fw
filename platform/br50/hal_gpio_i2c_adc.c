/*
 * JL7083F6 (br50) Real Silicon GPIO (PC07 Untouchable Guard), Open-Drain I2C & SARADC HAL
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/board/descriptor.h"
#include "phon/hal/types.h"
#include "phon/hal/gpio.h"
#include "phon/hal/i2c.h"
#include "phon/hal/adc.h"
#include "phon/hal/pm.h"

#include "app_config.h"
#include "system/includes.h"
#include "gpadc.h"

#define PHON_BR50_I2C_HALF_PERIOD_US   2u

static bool phon_is_untouchable_pin(uint8_t pin)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    return (bd != NULL && bd->pin_rf_bond_untouchable != PHON_PIN_NONE &&
            pin == bd->pin_rf_bond_untouchable);
}

static JL_PORT_TypeDef *phon_port_reg(uint8_t port_idx)
{
    switch (port_idx) {
    case 0u: return JL_PORTA;
    case 1u: return JL_PORTB;
    case 2u: return JL_PORTC;
    case 3u: return JL_PORTD;
    default: return NULL;
    }
}

void phon_hal_gpio_configure(uint8_t pin, phon_gpio_mode_t mode)
{
    if (pin == PHON_PIN_NONE || phon_is_untouchable_pin(pin)) {
        return; /* Hardware safety rule: PHON_PIN_NONE or RF/charger bond pin is untouchable */
    }
    JL_PORT_TypeDef *port = phon_port_reg(pin / 16u);
    if (port == NULL) {
        return;
    }
    const uint32_t mask = 1u << (pin % 16u);

    switch (mode) {
    case PHON_GPIO_HIGHZ:
        port->DIR |= mask; port->DIE &= ~mask;
        port->PU0 &= ~mask; port->PU1 &= ~mask;
        port->PD0 &= ~mask; port->PD1 &= ~mask;
        break;
    case PHON_GPIO_IN_PU10K:
        port->DIR |= mask; port->PD0 &= ~mask; port->PD1 &= ~mask;
        port->PU1 &= ~mask; port->PU0 |= mask; port->DIE |= mask;
        break;
    case PHON_GPIO_IN_PD10K:
        port->DIR |= mask; port->PU0 &= ~mask; port->PU1 &= ~mask;
        port->PD1 &= ~mask; port->PD0 |= mask; port->DIE |= mask;
        break;
    case PHON_GPIO_OUT_LOW:
    case PHON_GPIO_OUT_HIGH:
        port->PU0 &= ~mask; port->PU1 &= ~mask;
        port->PD0 &= ~mask; port->PD1 &= ~mask;
        port->HD0 |= mask; port->HD1 &= ~mask;
        if (mode == PHON_GPIO_OUT_HIGH) { port->OUT |= mask; } else { port->OUT &= ~mask; }
        port->DIR &= ~mask; port->DIE |= mask;
        break;
    case PHON_GPIO_OUT_LOW_2MA4:
    case PHON_GPIO_OUT_HIGH_2MA4:
        port->PU0 &= ~mask; port->PU1 &= ~mask;
        port->PD0 &= ~mask; port->PD1 &= ~mask;
        port->HD0 &= ~mask; port->HD1 &= ~mask; /* Lowest 2.4 mA drive current for LED probing */
        if (mode == PHON_GPIO_OUT_HIGH_2MA4) { port->OUT |= mask; } else { port->OUT &= ~mask; }
        port->DIR &= ~mask; port->DIE |= mask;
        break;
    }
}

void phon_hal_gpio_write(uint8_t pin, bool high)
{
    if (pin == PHON_PIN_NONE || phon_is_untouchable_pin(pin)) { return; }
    JL_PORT_TypeDef *port = phon_port_reg(pin / 16u);
    if (port == NULL) { return; }
    const uint32_t mask = 1u << (pin % 16u);
    if (high) { port->OUT |= mask; } else { port->OUT &= ~mask; }
}

bool phon_hal_gpio_read(uint8_t pin)
{
    if (pin == PHON_PIN_NONE) { return false; }
    JL_PORT_TypeDef *port = phon_port_reg(pin / 16u);
    return (port != NULL) && ((port->IN & (1u << (pin % 16u))) != 0u);
}

uint32_t phon_hal_gpio_read_port(uint8_t port_idx)
{
    JL_PORT_TypeDef *port = phon_port_reg(port_idx);
    return (port != NULL) ? port->IN : 0u;
}

/* Open-Drain Software I2C Master (~250 kHz on PB03 SCL / PB02 SDA) */
static uint8_t g_i2c_scl = 19u;
static uint8_t g_i2c_sda = 18u;

static void phon_i2c_sda_rel(void) { phon_hal_gpio_configure(g_i2c_sda, PHON_GPIO_IN_PU10K); }
static void phon_i2c_sda_low(void) { phon_hal_gpio_configure(g_i2c_sda, PHON_GPIO_OUT_LOW); }
static void phon_i2c_scl_rel(void) { phon_hal_gpio_configure(g_i2c_scl, PHON_GPIO_IN_PU10K); }
static void phon_i2c_scl_low(void) { phon_hal_gpio_configure(g_i2c_scl, PHON_GPIO_OUT_LOW); }

static void phon_i2c_start(void)
{
    phon_i2c_sda_rel(); phon_i2c_scl_rel(); phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
    phon_i2c_sda_low(); phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US); phon_i2c_scl_low();
}

static void phon_i2c_stop(void)
{
    phon_i2c_sda_low(); phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US); phon_i2c_scl_rel();
    phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US); phon_i2c_sda_rel(); phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
}

static bool phon_i2c_tx_byte(uint8_t val)
{
    for (uint8_t b = 0u; b < 8u; b++) {
        if ((val & 0x80u) != 0u) { phon_i2c_sda_rel(); } else { phon_i2c_sda_low(); }
        val = (uint8_t)(val << 1u);
        phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
        phon_i2c_scl_rel();
        phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
        phon_i2c_scl_low();
    }
    phon_i2c_sda_rel();
    phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
    phon_i2c_scl_rel();
    bool ack = !phon_hal_gpio_read(g_i2c_sda);
    phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
    phon_i2c_scl_low();
    return ack;
}

static uint8_t phon_i2c_rx_byte(bool send_ack)
{
    uint8_t val = 0u;
    phon_i2c_sda_rel();
    for (uint8_t b = 0u; b < 8u; b++) {
        phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
        phon_i2c_scl_rel();
        val = (uint8_t)((val << 1u) | (phon_hal_gpio_read(g_i2c_sda) ? 1u : 0u));
        phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
        phon_i2c_scl_low();
    }
    if (send_ack) { phon_i2c_sda_low(); } else { phon_i2c_sda_rel(); }
    phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
    phon_i2c_scl_rel();
    phon_hal_delay_us(PHON_BR50_I2C_HALF_PERIOD_US);
    phon_i2c_scl_low();
    phon_i2c_sda_rel();
    return val;
}

int phon_hal_i2c_init(uint8_t scl_pin, uint8_t sda_pin)
{
    if (phon_is_untouchable_pin(scl_pin) || phon_is_untouchable_pin(sda_pin)) {
        return PHON_ERR_ARG;
    }
    g_i2c_scl = scl_pin;
    g_i2c_sda = sda_pin;
    phon_i2c_sda_rel();
    phon_i2c_scl_rel();
    return PHON_OK;
}

int phon_hal_i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    if (len > 0u && data == NULL) {
        return PHON_ERR_ARG;
    }
    phon_i2c_start();
    if (!phon_i2c_tx_byte((uint8_t)(addr7 << 1u)) || !phon_i2c_tx_byte(reg)) {
        phon_i2c_stop();
        return PHON_ERR_IO;
    }
    for (size_t i = 0u; i < len; i++) {
        if (!phon_i2c_tx_byte(data[i])) {
            phon_i2c_stop();
            return PHON_ERR_IO;
        }
    }
    phon_i2c_stop();
    return PHON_OK;
}

int phon_hal_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out, size_t len)
{
    if (out == NULL || len == 0u) {
        return PHON_ERR_ARG;
    }
    phon_i2c_start();
    if (!phon_i2c_tx_byte((uint8_t)(addr7 << 1u)) || !phon_i2c_tx_byte(reg)) {
        phon_i2c_stop();
        return PHON_ERR_IO;
    }
    phon_i2c_start();
    if (!phon_i2c_tx_byte((uint8_t)((addr7 << 1u) | 1u))) {
        phon_i2c_stop();
        return PHON_ERR_IO;
    }
    for (size_t i = 0u; i < len; i++) {
        out[i] = phon_i2c_rx_byte((i + 1u) < len);
    }
    phon_i2c_stop();
    return PHON_OK;
}

/* Real br50 10-Bit SARADC Channels (ADKEY, VBAT_4, MBG08, AUDIO_HPVDD) */
static bool     g_adc_adkey_ready = false;
static enum AD_CH g_adc_adkey_ch  = AD_CH_IO_PB1;

void phon_hal_adc_enable_pin(uint8_t pin)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t adkey_pin = (bd != NULL) ? bd->pin_adkey : PHON_IO_PORTB(1);
    if (!phon_is_untouchable_pin(pin)) {
        JL_PORT_TypeDef *port = phon_port_reg(pin / 16u);
        if (port != NULL) {
            /* PORT_FUNC_GPADC: disable digital input buffer while keeping 10k pull-up;
             * keep DIEH enabled on ADKEY so P33 wakeup / 8s PINR0 reset stay live. */
            const uint32_t mask = 1u << (pin % 16u);
            port->DIE &= ~mask;
            if (pin == adkey_pin) {
                port->DIEH |= mask;
            }
        }
    }
    const u32 ch = adc_io2ch((int)pin);
    if (ch != 0xFFFFFFFFu) {
        (void)adc_add_sample_ch((enum AD_CH)ch);
        if (pin == adkey_pin) {
            g_adc_adkey_ch    = (enum AD_CH)ch;
            g_adc_adkey_ready = true;
        }
    }
    (void)adc_add_sample_ch(AD_CH_PMU_VBAT_4);
    (void)adc_add_sample_ch(AD_CH_PMU_MBG08);
}

uint16_t phon_hal_adc_read_adkey_raw(bool fresh)
{
    if (!g_adc_adkey_ready) { return 1023u; }
    u32 raw = fresh ? adc_get_value_blocking(g_adc_adkey_ch) : adc_get_value(g_adc_adkey_ch);
    /* The cached read uses 1 for a missing channel. A fresh conversion may
     * legitimately return 1 for the grounded Power button. */
    if (!fresh && (raw == 1u || raw >= 0xFFFFu)) { raw = adc_get_value_blocking(g_adc_adkey_ch); }
    if (raw >= 0x3FFu) { return 1023u; }
    return (uint16_t)raw;
}

uint16_t phon_hal_adc_read_vbat_raw(void)
{
    extern u32 adc_get_value_blocking_filter(enum AD_CH ch, u32 sample_times);
    u32 raw = adc_get_value_blocking_filter(AD_CH_PMU_VBAT_4, 8u);
    if (raw <= 1u || raw >= 0xFFFFu) {
        raw = adc_get_value_blocking(AD_CH_PMU_VBAT_4);
    }
    return (uint16_t)raw;
}

uint16_t phon_hal_adc_read_vbg_raw(void)
{
    extern u32 adc_get_value_blocking_filter(enum AD_CH ch, u32 sample_times);
    u32 raw = adc_get_value_blocking_filter(AD_CH_PMU_MBG08, 8u);
    if (raw <= 1u || raw >= 0xFFFFu) {
        raw = adc_get_value_blocking(AD_CH_PMU_MBG08);
    }
    return (uint16_t)raw;
}

uint16_t phon_hal_adc_read_hpvdd_mv(void)
{
    return (uint16_t)adc_get_voltage_blocking(AD_CH_AUDIO_HPVDD);
}
