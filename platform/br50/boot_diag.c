/*
 * JL7083F6 (br50) Bare-Metal 24 MHz XOSC UART0 Boot Telemetry & Panic Broadcaster
 *
 * Uses JL_UART0 clocked directly from the fixed 24.000 MHz crystal (PRP_CON1[2:0]=1,
 * BAUD=51 -> 115,384.6 bps, 0.16% error) routed onto USB D+ (JL_OMAP->USBDP_OUT).
 * Zero heap, zero RTOS mutex/semaphore, and 100% independent of HSB CPU clock
 * scaling (24..192 MHz) across cold boot, IRQ context, CPU0/CPU1 exceptions & ASSERTs.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "flash_trace.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "asm/usb_hw.h"
#include "gpio.h"

#define S40_UART0_BAUD_115200_AT_24M  51u /* 24,000,000 / (4 * (51 + 1)) = 115,384.6 bps */
#define S40_UART0_CON0_RESET          0x3400u
#define S40_UART0_CON0_ENABLE         0x3403u
#define S40_UART0_CON0_CLR_TX_PND     0x2000u
#define S40_UART0_CON0_TX_PND         0x8000u
#define S40_EMU_SYSTEM_EXCEPTION     BIT(31)

struct s40_system_fault {
    uint32_t cemu0, cemu1, cemu2, cemu_id;
    uint32_t hemu0, hemu_id;
    uint32_t lemu0, lemu_id;
};

extern void sdk_orig_setup_arch(void);
extern void power_early_flowing(void);
extern void ram_protect_close(void) __attribute__((weak));
extern void nvram_set_boot_state(u32 state);
extern bool s40_tentative_boot_in_window(void) __attribute__((weak));

static volatile uint8_t g_boot_stage      = 0u;
static volatile uint8_t g_diag_uart_owned = 1u;

bool s40_boot_diag_owns_usb_pins(void)
{
    return g_diag_uart_owned != 0u;
}

static void s40_latch_pc03_power_hold(void)
{
    JL_PORTC->OUT |= BIT(3);
    JL_PORTC->PU0 &= ~BIT(3);
    JL_PORTC->PD0 &= ~BIT(3);
    JL_PORTC->DIE |= BIT(3);
    JL_PORTC->DIR &= ~BIT(3);
}

static void s40_uart0_wait_tx_pnd(void)
{
    uint32_t guard = 500000u;
    while (((JL_UART0->CON0 & S40_UART0_CON0_TX_PND) == 0u) && (--guard > 0u)) {
        __asm__ volatile("nop");
    }
}

static void s40_dp_raw_uart0_open(void)
{
    SFR(JL_LSBCLK->PRP_CON1, 0, 3, 1); /* Select fixed 24.000 MHz XOSC for JL_UART0 */
    JL_USB->CON0 = 0u;
    JL_OMAP->USBDP_OUT = 0u;
    JL_PORTUSB->CON |= BIT(IO_MODE);
    JL_PORTUSB->OUT |= BIT(0);
    JL_PORTUSB->PU0 |= BIT(0);
    JL_PORTUSB->PD0 &= ~BIT(0);
    JL_PORTUSB->DIE |= BIT(0);
    JL_PORTUSB->DIR &= ~BIT(0);

    JL_UART0->CON0 = S40_UART0_CON0_RESET;
    JL_UART0->CON1 = 0u;
    JL_UART0->CON2 = 0x80u;
    JL_UART0->BAUD = S40_UART0_BAUD_115200_AT_24M;
    JL_UART0->CON0 = S40_UART0_CON0_ENABLE;
    JL_UART0->BUF  = 0xFFu; /* Prime TX_PND while DP is still held steady HIGH */
    __asm__ volatile("csync");
    s40_uart0_wait_tx_pnd();
    JL_OMAP->USBDP_OUT = FO_UART0_TX;
    g_diag_uart_owned = 1u;
}

static void s40_diag_putc(char ch)
{
    s40_uart0_wait_tx_pnd();
    JL_UART0->CON0 |= S40_UART0_CON0_CLR_TX_PND;
    JL_UART0->BUF   = (uint8_t)ch;
    __asm__ volatile("csync");
}

/* Exact 24 MHz crystal-paced delay (12 x 86.7 us = 1.04 ms) with DP held quiet HIGH */
static void s40_crystal_delay_ms(uint32_t ms)
{
    s40_uart0_wait_tx_pnd();
    JL_UART0->CON0 |= S40_UART0_CON0_CLR_TX_PND;
    JL_UART0->BUF   = 0xFFu;
    __asm__ volatile("csync");
    s40_uart0_wait_tx_pnd();

    const uint32_t prev_omap = JL_OMAP->USBDP_OUT;
    JL_PORTUSB->OUT |= BIT(0);
    JL_OMAP->USBDP_OUT = 0u;
    const uint32_t frames = ms * 12u;
    for (uint32_t i = 0u; i < frames; i++) {
        JL_UART0->CON0 |= S40_UART0_CON0_CLR_TX_PND;
        JL_UART0->BUF   = 0xFFu;
        __asm__ volatile("csync");
        s40_uart0_wait_tx_pnd();
    }
    JL_OMAP->USBDP_OUT = prev_omap;
}

/* Visible 80 ms push-pull + High-Z pulse on PC02 (never blurs into 89 Hz solid red) */
void s40_boot_diag_led_blink(uint8_t count)
{
    for (uint8_t i = 0u; i < count; i++) {
        JL_PORTC->PU0 &= ~BIT(2);
        JL_PORTC->PD0 &= ~BIT(2);
        JL_PORTC->DIE |= BIT(2);
        JL_PORTC->OUT |= BIT(2);
        JL_PORTC->DIR &= ~BIT(2);
        s40_crystal_delay_ms(80u);
        JL_PORTC->OUT &= ~BIT(2);
        s40_crystal_delay_ms(80u);
        JL_PORTC->DIR |= BIT(2);
        JL_PORTC->DIE &= ~BIT(2);
        if (i + 1u < count) { s40_crystal_delay_ms(80u); }
    }
}

static void s40_diag_puts(const char *s)
{
    if (s != NULL) {
        while (*s != '\0') { s40_diag_putc(*s++); }
    }
}

static void s40_diag_hex32(uint32_t val)
{
    static const char k_hex[16] = "0123456789abcdef";
    s40_diag_puts("0x");
    for (int shift = 28; shift >= 0; shift -= 4) {
        s40_diag_putc(k_hex[(val >> (uint32_t)shift) & 0x0Fu]);
    }
}

static void s40_diag_hex_field(const char *label, uint32_t value)
{
    s40_diag_puts(label);
    s40_diag_hex32(value);
}

static void s40_diag_system_fault(const struct s40_system_fault *fault)
{
    s40_diag_hex_field("[S40:SYS cemu0=", fault->cemu0);
    s40_diag_hex_field(" cemu1=", fault->cemu1);
    s40_diag_hex_field(" cemu2=", fault->cemu2);
    s40_diag_hex_field(" cemu_id=", fault->cemu_id);
    s40_diag_hex_field(" hemu0=", fault->hemu0);
    s40_diag_hex_field(" hemu_id=", fault->hemu_id);
    s40_diag_hex_field(" lemu0=", fault->lemu0);
    s40_diag_hex_field(" lemu_id=", fault->lemu_id);
    s40_diag_puts("]\r\n");
}

static void s40_diag_dec(uint32_t val)
{
    char buf[12];
    uint32_t n = 0u;
    if (val == 0u) { s40_diag_putc('0'); return; }
    while (val > 0u && n < sizeof(buf)) {
        buf[n++] = (char)('0' + (val % 10u));
        val /= 10u;
    }
    while (n > 0u) { s40_diag_putc(buf[--n]); }
}

void s40_boot_diag_stage(uint8_t stage, const char *label)
{
    g_boot_stage = stage;
    s40_latch_pc03_power_hold();
    if (g_diag_uart_owned == 0u) { return; }
    s40_diag_puts("[S40:");
    s40_diag_dec(stage);
    s40_diag_putc(' ');
    s40_diag_puts(label);
    s40_diag_puts("]\r\n");
}

void s40_boot_diag_usb_handover(void)
{
    s40_boot_diag_stage(15u, "usb_sie_handover");
    s40_crystal_delay_ms(2u);
    JL_OMAP->USBDP_OUT = 0u;
    JL_UART0->CON0     = S40_UART0_CON0_RESET;
    /* Drive 25 ms SE0 (DP=0, DM=0) so any connected USB host sees a clean bus attach */
    usb_iomode(1u);
    JL_PORTUSB->PU0 &= ~(BIT(0) | BIT(1));
    JL_PORTUSB->PD0 &= ~(BIT(0) | BIT(1));
    JL_PORTUSB->OUT &= ~(BIT(0) | BIT(1));
    JL_PORTUSB->DIR &= ~(BIT(0) | BIT(1));
    udelay(25000u);
    JL_PORTUSB->DIR |= (BIT(0) | BIT(1));
    usb_iomode(0u);
    g_diag_uart_owned = 0u;
}

void setup_arch(void)
{
    g_boot_stage = 0u;
    s40_latch_pc03_power_hold();
    s40_dp_raw_uart0_open();
    s40_diag_puts("\r\n[S40:0 setup_arch]\r\n");
    s40_boot_diag_led_blink(1u);
    sdk_orig_setup_arch();
}

void s40_wrap_power_early_flowing(void)
{
    s40_boot_diag_stage(1u, "pre_pmu_early");
    power_early_flowing();
    /* power_early_flowing() closes unprotected GPIOs; immediately restore PC03 + DP UART0 */
    s40_latch_pc03_power_hold();
    s40_dp_raw_uart0_open();
    s40_boot_diag_stage(2u, "pmu_early_ok");
}

static void s40_panic_loop(const char *kind, uint32_t pc_val, uint32_t rets_val,
                           uint32_t emu_val, const char *file, int line, const char *expr,
                           const struct s40_system_fault *system_fault)
{
    local_irq_disable();
    const uint32_t cpu_id = (uint32_t)core_num();
    s40_latch_pc03_power_hold();
    s40_dp_raw_uart0_open();

    for (uint32_t sec = 0u; sec < 15u; sec++) {
        wdt_clear();
        s40_diag_puts("\r\n[S40:PANIC type=");
        s40_diag_puts(kind);
        s40_diag_puts(" cpu=");
        s40_diag_dec(cpu_id);
        s40_diag_puts(" stage=");
        s40_diag_dec(g_boot_stage);
        s40_diag_hex_field(" pc=", pc_val);
        s40_diag_hex_field(" rets=", rets_val);
        s40_diag_hex_field(" emu=", emu_val);
        if (file != NULL) { s40_diag_puts(" file="); s40_diag_puts(file); s40_diag_putc(':'); s40_diag_dec((uint32_t)line); }
        if (expr != NULL) { s40_diag_puts(" expr="); s40_diag_puts(expr); }
        s40_diag_puts("]\r\n");
        if (system_fault != NULL) { s40_diag_system_fault(system_fault); }
        for (unsigned core = 0u; core < 2u; ++core) {
            s40_diag_puts("[S40:NOR cpu=");
            s40_diag_dec(core);
            s40_diag_hex_field(" op=", g_s40_flash_trace[core].operation);
            s40_diag_hex_field(" addr=", g_s40_flash_trace[core].address);
            s40_diag_hex_field(" len=", g_s40_flash_trace[core].length);
            s40_diag_puts("]\r\n");
        }
        s40_boot_diag_led_blink(2u);
        wdt_clear();
        s40_crystal_delay_ms(600u);
    }
    /* Auto-park into USB MaskROM DFU after 15 s unless tentative OTA rollback must run on reset. */
    if (ram_protect_close != NULL) { ram_protect_close(); }
    if (s40_tentative_boot_in_window == NULL || !s40_tentative_boot_in_window()) {
        nvram_set_boot_state(2u);
    }
    cpu_reset();
}

__attribute__((noinline))
void cpu_assert(char *file, int line, bool condition, char *cond_str)
{
    if (!condition) {
        const uint32_t caller = (uint32_t)(uintptr_t)__builtin_return_address(0);
        s40_panic_loop("ASSERT", caller, caller, JL_HEMU->MSG0, file, line, cond_str, NULL);
    }
}

void __wrap_exception_analyze(unsigned int *sp)
{
    const uint32_t emu = q32DSP(core_num())->EMU_MSG;
    const uint32_t reti_val = (sp != NULL) ? sp[16] : 0u;
    const uint32_t rets_val = (sp != NULL) ? sp[19] : 0u;
    struct s40_system_fault fault;
    const struct s40_system_fault *system_fault = NULL;
    if ((emu & S40_EMU_SYSTEM_EXCEPTION) != 0u) {
        /* Snapshot before the panic handler reconfigures USB and UART0. */
        fault = (struct s40_system_fault){
            .cemu0 = JL_CEMU->MSG0, .cemu1 = JL_CEMU->MSG1,
            .cemu2 = JL_CEMU->MSG2, .cemu_id = JL_CEMU->ID,
            .hemu0 = JL_HEMU->MSG0, .hemu_id = JL_HEMU->ID,
            .lemu0 = JL_LEMU->MSG0, .lemu_id = JL_LEMU->ID,
        };
        system_fault = &fault;
    }
    s40_panic_loop("EXCPT", reti_val, rets_val, emu, NULL, 0, NULL, system_fault);
}
