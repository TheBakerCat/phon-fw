/*
 * JL701N (br28) Platform Skeleton: GPIO, SW-I2C, SARADC, PM/WDT & SRAM Stats.
 *
 * Implements the phon_hal board/bus contract with br28 memory geometry and
 * verified SFR register addresses; hardware peripheral bring-up can fill in
 * real SDK/register calls incrementally without changing upper layers.
 */

#include "phon/board/descriptor.h"
#include "phon/hal/adc.h"
#include "phon/hal/gpio.h"
#include "phon/hal/i2c.h"
#include "phon/hal/led.h"
#include "phon/hal/pm.h"
#include "phon/hal/os.h"
#include "phon/hal/sram.h"
#include "phon/hal/touch.h"
#include "phon/hal/types.h"
#include "phon/platform/br28_memmap.h"

#include <string.h>

extern uint8_t _phon_br28_data_start;
extern uint8_t _phon_br28_data_end;
extern uint8_t _phon_br28_bss_start;
extern uint8_t _phon_br28_bss_end;
extern uint8_t _phon_br28_heap_start;
extern uint8_t _phon_br28_ram_end;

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
    case 0u: return (br28_port_regs_t *)(uintptr_t)PHON_BR28_PORTA_BASE;
    case 1u: return (br28_port_regs_t *)(uintptr_t)PHON_BR28_PORTB_BASE;
    case 2u: return (br28_port_regs_t *)(uintptr_t)PHON_BR28_PORTC_BASE;
    case 3u: return (br28_port_regs_t *)(uintptr_t)PHON_BR28_PORTD_BASE;
    default: return NULL;
    }
}

/* ==========================================================================
 * GPIO
 * ========================================================================== */
void phon_hal_gpio_configure(uint8_t pin, phon_gpio_mode_t mode)
{
    if (pin == PHON_PIN_NONE) {
        return;
    }
    const uint8_t port = (uint8_t)(pin / 16u);
    const uint32_t bit = 1u << (pin % 16u);
    br28_port_regs_t *regs = br28_port_regs(port);
    if (regs == NULL) {
        return;
    }

    switch (mode) {
    case PHON_GPIO_HIGHZ:
        regs->dir |= bit;
        regs->die &= ~bit;
        regs->pu  &= ~bit;
        regs->pd  &= ~bit;
        break;
    case PHON_GPIO_IN_PU10K:
        regs->dir |= bit;
        regs->die |= bit;
        regs->pu  |= bit;
        regs->pd  &= ~bit;
        break;
    case PHON_GPIO_IN_PD10K:
        regs->dir |= bit;
        regs->die |= bit;
        regs->pu  &= ~bit;
        regs->pd  |= bit;
        break;
    case PHON_GPIO_OUT_LOW:
    case PHON_GPIO_OUT_LOW_2MA4:
        regs->out &= ~bit;
        regs->dir &= ~bit;
        regs->die |= bit;
        regs->hd0 &= ~bit;
        regs->hd  &= ~bit;
        g_br28_port_shadow[port] &= ~bit;
        break;
    case PHON_GPIO_OUT_HIGH:
    case PHON_GPIO_OUT_HIGH_2MA4:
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

void phon_hal_gpio_write(uint8_t pin, bool high)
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

bool phon_hal_gpio_read(uint8_t pin)
{
    const uint8_t port = (uint8_t)(pin / 16u);
    const uint32_t bit = 1u << (pin % 16u);
    br28_port_regs_t *regs = br28_port_regs(port);
    if (regs == NULL) {
        return false;
    }
    return (regs->in & bit) != 0u;
}

uint32_t phon_hal_gpio_read_port(uint8_t port_idx)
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
int phon_hal_i2c_init(uint8_t scl_pin, uint8_t sda_pin)
{
    phon_hal_gpio_configure(scl_pin, PHON_GPIO_IN_PU10K);
    phon_hal_gpio_configure(sda_pin, PHON_GPIO_IN_PU10K);
    return PHON_OK;
}

int phon_hal_i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len)
{
    (void)addr7;
    (void)reg;
    (void)data;
    (void)len;
    return PHON_ERR_NOSUP;
}

int phon_hal_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out, size_t len)
{
    (void)addr7;
    (void)reg;
    if (out != NULL && len > 0u) {
        memset(out, 0, len);
    }
    return PHON_ERR_NOSUP;
}

/* ==========================================================================
 * SARADC (idle/safe defaults for skeleton bring-up)
 * ========================================================================== */
void phon_hal_adc_enable_pin(uint8_t pin)
{
    phon_hal_gpio_configure(pin, PHON_GPIO_HIGHZ);
}

uint16_t phon_hal_adc_read_adkey_raw(bool fresh)
{
    (void)fresh;
    return 1023u;
}

uint16_t phon_hal_adc_read_vbat_raw(void)  { return 0u; }
uint16_t phon_hal_adc_read_vbg_raw(void)   { return 0u; }
uint16_t phon_hal_adc_read_hpvdd_mv(void)  { return 1800u; }

/* ==========================================================================
 * Time, Watchdog & Power Management (P33/P11 + MaskROM jump table)
 * ========================================================================== */
uint32_t phon_hal_uptime_ms(void)
{
    return g_br28_uptime_ms;
}

void phon_hal_delay_us(uint32_t us)
{
    volatile uint32_t loops = us * 16u;
    while (loops-- > 0u) {
        __asm__ volatile("" ::: "memory");
    }
}

void phon_hal_delay_ms(uint32_t ms)
{
    for (uint32_t i = 0u; i < ms; ++i) {
        phon_hal_delay_us(1000u);
        g_br28_uptime_ms++;
    }
}

void phon_hal_wdt_arm_hw_reset_8s(void) {}
void phon_hal_wdt_kick(void) {}

bool phon_hal_pm_is_vbus_present(void)
{
    return false;
}

int phon_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (max_ma > bd->charger_safety_max_ma || full_v_enum > bd->charger_safety_full_v_enum) {
        return PHON_ERR_ARG;
    }
    (void)dcdc_mode;
    return PHON_OK;
}

void phon_hal_pm_reboot_system(void)
{
    typedef void (*br28_reset_fn_t)(void);
    const br28_reset_fn_t fn = (br28_reset_fn_t)(uintptr_t)PHON_BR28_ROM_CHIP_RESET;
    fn();
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}

void phon_hal_pm_reboot_maskrom_dfu(void)
{
    typedef void (*br28_usb_dfu_fn_t)(void);
    const br28_usb_dfu_fn_t fn = (br28_usb_dfu_fn_t)(uintptr_t)PHON_BR28_ROM_USB_SLAVE_MODE;
    fn();
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}

int phon_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin)
{
    (void)wom_thr_mg;
    (void)detected_int_pin;
    return PHON_ERR_NOSUP;
}

void phon_hal_pm_enter_smart_soff(void) {}

void phon_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin)
{
    phon_hal_gpio_configure(imu_pwr_pin, PHON_GPIO_OUT_LOW);
    phon_hal_gpio_configure(hold_pin, PHON_GPIO_OUT_LOW);
    for (;;) {
        __asm__ volatile("" ::: "memory");
    }
}

/* ==========================================================================
 * Touch (LPCTM0) & Dual-Color LED (strict High-Z OFF)
 * ========================================================================== */
bool phon_hal_touch_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    (void)ch;
    if (out_khz != NULL) {
        *out_khz = 0u;
    }
    return false;
}

static uint16_t g_br28_led_red_q10k;
static uint16_t g_br28_led_white_q10k;

void phon_hal_led_set_pwm(uint16_t red_q10k, uint16_t white_q10k)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    g_br28_led_red_q10k   = (red_q10k > 10000u) ? 10000u : red_q10k;
    g_br28_led_white_q10k = (white_q10k > 10000u) ? 10000u : white_q10k;
    phon_hal_gpio_configure(bd->pin_led_red,
                           (g_br28_led_red_q10k > 0u) ? PHON_GPIO_OUT_HIGH_2MA4 : PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_led_white,
                           (g_br28_led_white_q10k > 0u) ? PHON_GPIO_OUT_HIGH_2MA4 : PHON_GPIO_HIGHZ);
}

void phon_hal_led_set_raw(bool red_on, bool white_on)
{
    phon_hal_led_set_pwm(red_on ? 10000u : 0u, white_on ? 10000u : 0u);
}

/* ==========================================================================
 * SRAM Telemetry (reports verified 640 KB br28 SRAM geometry)
 * ========================================================================== */
void phon_hal_sram_poll(void) {}

void phon_hal_sram_get(phon_sram_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    const uintptr_t data_beg = (uintptr_t)&_phon_br28_data_start;
    const uintptr_t data_end = (uintptr_t)&_phon_br28_data_end;
    const uintptr_t bss_beg  = (uintptr_t)&_phon_br28_bss_start;
    const uintptr_t bss_end  = (uintptr_t)&_phon_br28_bss_end;
    const uintptr_t heap_beg = (uintptr_t)&_phon_br28_heap_start;
    const uintptr_t ram_end  = (uintptr_t)&_phon_br28_ram_end;
    const uint32_t  free_b   = (ram_end > heap_beg) ? (uint32_t)(ram_end - heap_beg) : 0u;
    const uint32_t  stat_b   = (PHON_BR28_RAM0_SIZE > free_b) ? (PHON_BR28_RAM0_SIZE - free_b) : 0u;

    out->ram_begin         = PHON_BR28_SRAM_BASE;
    out->ram_end           = ram_end;
    out->heap_begin        = heap_beg;
    out->heap_end          = ram_end;
    out->bss_begin         = bss_beg;
    out->bss_end           = bss_end;
    out->static_bytes      = stat_b;
    out->data_bytes        = (data_end > data_beg) ? (uint32_t)(data_end - data_beg) : 0u;
    out->physical_total    = PHON_BR28_RAM0_SIZE;
    out->physical_free     = free_b;
    out->physical_used     = stat_b;
    out->physical_free_low = free_b;
    out->samples           = 1u;
    out->physical_valid    = true;
}

unsigned phon_hal_sram_get_stacks(phon_sram_stack_t *out, unsigned capacity)
{
    (void)out;
    (void)capacity;
    return 0u;
}

int phon_hal_os_spawn_task(const char *name, phon_hal_task_fn_t fn, void *priv,
                           const phon_hal_task_cfg_t *cfg)
{
    (void)name;
    (void)fn;
    (void)priv;
    (void)cfg;
    return PHON_ERR_NOSUP;
}

void phon_hal_os_sleep_ms(uint32_t ms) { phon_hal_delay_ms(ms); }
void phon_hal_os_yield(void) {}
uint32_t phon_hal_os_core_id(void) { return 0u; }
int phon_hal_pm_set_sys_clk_mhz(uint32_t mhz) { (void)mhz; return PHON_OK; }
uint32_t phon_hal_pm_get_sys_clk_mhz(void) { return 160u; }
uint32_t phon_hal_mem_free_bytes(void)
{
    phon_sram_stats_t st;
    phon_hal_sram_get(&st);
    return st.physical_free;
}
