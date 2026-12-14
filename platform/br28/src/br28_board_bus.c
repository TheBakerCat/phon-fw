/*
 * JL701N (br28) Platform Skeleton: GPIO, SW-I2C, SARADC, PM/WDT & SRAM Stats.
 *
 * Implements the s40_hal board/bus contract with br28 memory geometry and
 * verified SFR register addresses; hardware peripheral bring-up can fill in
 * real SDK/register calls incrementally without changing upper layers.
 */

#include "s40/hal/adc.h"
#include "s40/hal/gpio.h"
#include "s40/hal/i2c.h"
#include "s40/hal/led.h"
#include "s40/hal/pm.h"
#include "s40/hal/sram.h"
#include "s40/hal/touch.h"
#include "s40/hal/types.h"
#include "s40/platform/br28_memmap.h"

#include <string.h>

extern uint8_t _s40_br28_data_start;
extern uint8_t _s40_br28_data_end;
extern uint8_t _s40_br28_bss_start;
extern uint8_t _s40_br28_bss_end;
extern uint8_t _s40_br28_heap_start;
extern uint8_t _s40_br28_ram_end;

/* Port register layout shared by JL_PORTA..JL_PORTD on br28 (br28.h). */
typedef struct {
    volatile uint32_t out;
    volatile uint32_t in;
    volatile uint32_t dir;
    volatile uint32_t die;
    volatile uint32_t pu;
    volatile uint32_t pd;
    volatile uint32_t hd0;
    volatile uint32_t hd;
    volatile uint32_t dieh;
} br28_port_regs_t;

static volatile uint32_t g_br28_uptime_ms;
static uint32_t g_br28_port_shadow[4];

static br28_port_regs_t *br28_port_regs(uint8_t port_idx)
{
    switch (port_idx) {
    case 0u: return (br28_port_regs_t *)(uintptr_t)S40_BR28_PORTA_BASE;
    case 1u: return (br28_port_regs_t *)(uintptr_t)S40_BR28_PORTB_BASE;
    case 2u: return (br28_port_regs_t *)(uintptr_t)S40_BR28_PORTC_BASE;
    case 3u: return (br28_port_regs_t *)(uintptr_t)S40_BR28_PORTD_BASE;
    default: return NULL;
    }
}

/* ==========================================================================
 * GPIO
 * ========================================================================== */
void s40_hal_gpio_configure(uint8_t pin, s40_gpio_mode_t mode)
{
    const uint8_t port = (uint8_t)(pin / 16u);
    const uint32_t bit = 1u << (pin % 16u);
    br28_port_regs_t *regs = br28_port_regs(port);
    if (regs == NULL) {
        return;
    }

    switch (mode) {
    case S40_GPIO_HIGHZ:
        regs->dir |= bit;
        regs->die &= ~bit;
        regs->pu  &= ~bit;
        regs->pd  &= ~bit;
        break;
    case S40_GPIO_IN_PU10K:
        regs->dir |= bit;
        regs->die |= bit;
        regs->pu  |= bit;
        regs->pd  &= ~bit;
        break;
    case S40_GPIO_IN_PD10K:
        regs->dir |= bit;
        regs->die |= bit;
        regs->pu  &= ~bit;
        regs->pd  |= bit;
        break;
    case S40_GPIO_OUT_LOW:
    case S40_GPIO_OUT_LOW_2MA4:
        regs->out &= ~bit;
        regs->dir &= ~bit;
        regs->die |= bit;
        regs->hd0 &= ~bit;
        regs->hd  &= ~bit;
        g_br28_port_shadow[port] &= ~bit;
        break;
    case S40_GPIO_OUT_HIGH:
    case S40_GPIO_OUT_HIGH_2MA4:
        regs->out |= bit;
        regs->dir &= ~bit;
        regs->die |= bit;
        regs->hd0 &= ~bit;
        regs->hd  &= ~bit;
        g_br28_port_shadow[port] |= bit;
        break;
    default:
        break;
    }
}

void s40_hal_gpio_write(uint8_t pin, bool high)
{
    const uint8_t port = (uint8_t)(pin / 16u);
    const uint32_t bit = 1u << (pin % 16u);
    br28_port_regs_t *regs = br28_port_regs(port);
    if (regs == NULL) {
        return;
    }
    if (high) {
        regs->out |= bit;
        g_br28_port_shadow[port] |= bit;
    } else {
        regs->out &= ~bit;
        g_br28_port_shadow[port] &= ~bit;
    }
}

bool s40_hal_gpio_read(uint8_t pin)
{
    const uint8_t port = (uint8_t)(pin / 16u);
    const uint32_t bit = 1u << (pin % 16u);
    br28_port_regs_t *regs = br28_port_regs(port);
    if (regs == NULL) {
        return false;
    }
    return (regs->in & bit) != 0u;
}

uint32_t s40_hal_gpio_read_port(uint8_t port_idx)
{
    br28_port_regs_t *regs = br28_port_regs(port_idx);
    if (regs == NULL) {
        return 0u;
    }
    return regs->in & 0xFFFFu;
}

/* ==========================================================================
 * Software I2C (skeleton stubs until board bring-up on br28 hardware)
 * ========================================================================== */
int s40_hal_i2c_init(uint8_t scl_pin, uint8_t sda_pin)
{
    s40_hal_gpio_configure(scl_pin, S40_GPIO_IN_PU10K);
    s40_hal_gpio_configure(sda_pin, S40_GPIO_IN_PU10K);
    return S40_OK;
}

int s40_hal_i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    (void)addr7;
    (void)reg;
    (void)data;
    (void)len;
    return S40_ERR_NOSUP;
}

int s40_hal_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out, size_t len)
{
    (void)addr7;
    (void)reg;
    if (out != NULL && len > 0u) {
        memset(out, 0, len);
    }
    return S40_ERR_NOSUP;
}

/* ==========================================================================
 * SARADC (idle/safe defaults for skeleton bring-up)
 * ========================================================================== */
void s40_hal_adc_enable_pin(uint8_t pin)
{
    s40_hal_gpio_configure(pin, S40_GPIO_HIGHZ);
}

uint16_t s40_hal_adc_read_adkey_raw(bool fresh)
{
    (void)fresh;
    return 1023u;
}

uint16_t s40_hal_adc_read_vbat_raw(void)  { return 0u; }
uint16_t s40_hal_adc_read_vbg_raw(void)   { return 0u; }
uint16_t s40_hal_adc_read_hpvdd_mv(void)  { return 1800u; }

/* ==========================================================================
 * Time, Watchdog & Power Management (P33/P11 + MaskROM jump table)
 * ========================================================================== */
uint32_t s40_hal_uptime_ms(void)
{
    return g_br28_uptime_ms;
}

void s40_hal_delay_us(uint32_t us)
{
    volatile uint32_t loops = us * 16u;
    while (loops-- > 0u) {
        __asm__ volatile("" ::: "memory");
    }
}

void s40_hal_delay_ms(uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; ++i) {
        s40_hal_delay_us(1000u);
        g_br28_uptime_ms++;
    }
}

void s40_hal_wdt_arm_hw_reset_8s(void) {}
void s40_hal_wdt_kick(void) {}

bool s40_hal_pm_is_vbus_present(void)
{
    return false;
}

int s40_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum)
{
    if (max_ma > 20u || full_v_enum > 8u) {
        return S40_ERR_ARG;
    }
    (void)dcdc_mode;
    return S40_OK;
}

void s40_hal_pm_reboot_system(void)
{
    typedef void (*br28_reset_fn_t)(void);
    const br28_reset_fn_t fn = (br28_reset_fn_t)(uintptr_t)S40_BR28_ROM_CHIP_RESET;
    fn();
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}

void s40_hal_pm_reboot_maskrom_dfu(void)
{
    typedef void (*br28_usb_dfu_fn_t)(void);
    const br28_usb_dfu_fn_t fn = (br28_usb_dfu_fn_t)(uintptr_t)S40_BR28_ROM_USB_SLAVE_MODE;
    fn();
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}

int s40_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin)
{
    (void)wom_thr_mg;
    (void)detected_int_pin;
    return S40_ERR_NOSUP;
}

void s40_hal_pm_enter_smart_soff(void) {}

void s40_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin)
{
    s40_hal_gpio_configure(imu_pwr_pin, S40_GPIO_OUT_LOW);
    s40_hal_gpio_configure(hold_pin, S40_GPIO_OUT_LOW);
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}

/* ==========================================================================
 * Touch (LPCTM0) & Dual-Color LED (strict High-Z OFF)
 * ========================================================================== */
bool s40_hal_touch_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    (void)ch;
    if (out_khz != NULL) {
        *out_khz = 0u;
    }
    return false;
}

static uint16_t g_br28_led_red_q10k;
static uint16_t g_br28_led_white_q10k;

void s40_hal_led_set_pwm(uint16_t red_q10k, uint16_t white_q10k)
{
    /* PC02 = 34 (Red), PB04 = 20 (White); 0 strictly forces High-Z. */
    g_br28_led_red_q10k   = (red_q10k > 10000u) ? 10000u : red_q10k;
    g_br28_led_white_q10k = (white_q10k > 10000u) ? 10000u : white_q10k;
    s40_hal_gpio_configure(34u, (g_br28_led_red_q10k > 0u) ? S40_GPIO_OUT_HIGH_2MA4 : S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(20u, (g_br28_led_white_q10k > 0u) ? S40_GPIO_OUT_HIGH_2MA4 : S40_GPIO_HIGHZ);
}

void s40_hal_led_set_raw(bool red_on, bool white_on)
{
    s40_hal_led_set_pwm(red_on ? 10000u : 0u, white_on ? 10000u : 0u);
}

/* ==========================================================================
 * SRAM Telemetry (reports verified 640 KB br28 SRAM geometry)
 * ========================================================================== */
void s40_hal_sram_poll(void) {}

void s40_hal_sram_get(s40_sram_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    const uintptr_t data_beg = (uintptr_t)&_s40_br28_data_start;
    const uintptr_t data_end = (uintptr_t)&_s40_br28_data_end;
    const uintptr_t bss_beg  = (uintptr_t)&_s40_br28_bss_start;
    const uintptr_t bss_end  = (uintptr_t)&_s40_br28_bss_end;
    const uintptr_t heap_beg = (uintptr_t)&_s40_br28_heap_start;
    const uintptr_t ram_end  = (uintptr_t)&_s40_br28_ram_end;
    const uint32_t  free_b   = (ram_end > heap_beg) ? (uint32_t)(ram_end - heap_beg) : 0u;
    const uint32_t  stat_b   = (S40_BR28_RAM0_SIZE > free_b) ? (S40_BR28_RAM0_SIZE - free_b) : 0u;

    out->ram_begin         = S40_BR28_SRAM_BASE;
    out->ram_end           = ram_end;
    out->heap_begin        = heap_beg;
    out->heap_end          = ram_end;
    out->bss_begin         = bss_beg;
    out->bss_end           = bss_end;
    out->static_bytes      = stat_b;
    out->data_bytes        = (data_end > data_beg) ? (uint32_t)(data_end - data_beg) : 0u;
    out->physical_total    = S40_BR28_RAM0_SIZE;
    out->physical_free     = free_b;
    out->physical_used     = stat_b;
    out->physical_free_low = free_b;
    out->samples           = 1u;
    out->physical_valid    = true;
}

unsigned s40_hal_sram_get_stacks(s40_sram_stack_t *out, unsigned capacity)
{
    (void)out;
    (void)capacity;
    return 0u;
}
