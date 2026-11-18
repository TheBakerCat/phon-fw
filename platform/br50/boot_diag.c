/*
 * JL7083F6 (br50) Zero-Disassembly Early-Boot Telemetry & Crash/Assert Broadcaster
 *
 * 1. Latches PC03 (power_io = PC03_1) HIGH at the very first instruction of setup_arch().
 * 2. Pulses physical LED candidate PC02 (S40_PIN_LED_CANDIDATE) at key boot milestones.
 * 3. Emits deterministic 115200-8N1 stage beacons [S40:0..9] on USB D+ (IO_PORT_DP)
 *    before clean 25 ms SE0 handover to Full-Speed USB SIE (CDC ACM + Custom HID).
 * 4. Traps any CPU exception or SDK ASSERT, shuts down USB SIE, switches USB D+ to
 *    115200-8N1 UART, and broadcasts [S40:PANIC ...] once per second for 60 s while
 *    flashing PC02 at 5 Hz before resetting cleanly.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "asm/usb_hw.h"
#include "gpio.h"
#include "uart.h"

#define S40_DIAG_BITBANG_TICKS_24M  208u /* 24,000,000 Hz / 115,200 bps = 208.33 ticks */
#define S40_DIAG_TTMR_CNT_ADDR      0x00FFE0F0u
#define S40_DIAG_TTMR_CON_ADDR      0x00FFE0F4u

extern void sdk_orig_setup_arch(void);
extern void power_early_flowing(void);

static volatile uint8_t g_boot_stage     = 0u;
static volatile uint8_t g_hw_uart_active = 0u;

static inline uint32_t s40_ttmr_now(void)
{
    return *(volatile uint32_t *)(uintptr_t)S40_DIAG_TTMR_CNT_ADDR;
}

static void s40_latch_pc03_power_hold(void)
{
    JL_PORTC->OUT |= BIT(3);
    JL_PORTC->PU0 &= ~BIT(3);
    JL_PORTC->PD0 &= ~BIT(3);
    JL_PORTC->DIE |= BIT(3);
    JL_PORTC->DIR &= ~BIT(3);
}

static void s40_delay_24m_ticks(uint32_t ticks)
{
    *(volatile uint32_t *)(uintptr_t)S40_DIAG_TTMR_CON_ADDR = 1u;
    const uint32_t start = s40_ttmr_now();
    while ((uint32_t)(s40_ttmr_now() - start) < ticks) { __asm__ volatile("nop"); }
}

static void s40_diag_wait_ms(uint32_t ms)
{
    if (g_hw_uart_active != 0u) { udelay(ms * 1000u); } else { s40_delay_24m_ticks(24000u * ms); }
}

/* Push-pull + High-Z pulse on PC02 works for active-high, active-low, or dual-LED wiring */
void s40_boot_diag_led_blink(uint8_t count)
{
    for (uint8_t i = 0u; i < count; i++) {
        JL_PORTC->PU0 &= ~BIT(2);
        JL_PORTC->PD0 &= ~BIT(2);
        JL_PORTC->DIE |= BIT(2);
        JL_PORTC->OUT |= BIT(2);
        JL_PORTC->DIR &= ~BIT(2);
        s40_diag_wait_ms(45u);
        JL_PORTC->OUT &= ~BIT(2);
        s40_diag_wait_ms(45u);
        JL_PORTC->DIR |= BIT(2);
        JL_PORTC->DIE &= ~BIT(2);
        if (i + 1u < count) { s40_diag_wait_ms(55u); }
    }
}

static void s40_dp_bitbang_init_24m(void)
{
    *(volatile uint32_t *)(uintptr_t)S40_DIAG_TTMR_CON_ADDR = 1u;
    JL_USB->CON0 = 0u;
    JL_PORTUSB->CON |= BIT(IO_MODE);
    JL_PORTUSB->OUT |= BIT(0);
    JL_PORTUSB->PU0 |= BIT(0);
    JL_PORTUSB->PD0 &= ~BIT(0);
    JL_PORTUSB->DIE |= BIT(0);
    JL_PORTUSB->DIR &= ~BIT(0);
    s40_delay_24m_ticks(S40_DIAG_BITBANG_TICKS_24M * 4u);
}

static void s40_dp_bitbang_putc_24m(char ch)
{
    const uint32_t frame = ((uint32_t)(uint8_t)ch << 1u) | (1u << 9u);
    uint32_t t0 = s40_ttmr_now();
    for (uint32_t b = 0u; b < 10u; b++) {
        if ((frame & (1u << b)) != 0u) { JL_PORTUSB->OUT |= BIT(0); } else { JL_PORTUSB->OUT &= ~BIT(0); }
        t0 += S40_DIAG_BITBANG_TICKS_24M;
        while ((int32_t)(s40_ttmr_now() - t0) < 0) { __asm__ volatile("nop"); }
    }
}

static void s40_dp_hw_uart_open(void)
{
    const struct uart_config cfg = {
        .baud_rate = 115200u, .tx_pin = IO_PORT_DP, .rx_pin = 0xFFFFu,
        .parity = UART_PARITY_DISABLE, .tx_wait_mutex = 0u,
    };
    JL_USB->CON0 = 0u;
    usb_iomode(1u);
    if (uart_init(0, &cfg) >= 0) {
        g_hw_uart_active = 1u;
    }
}

static void s40_diag_putc(char ch)
{
    if (g_hw_uart_active != 0u) {
        (void)uart_log_putbyte(0, (u32)(uint8_t)ch);
    } else {
        s40_dp_bitbang_putc_24m(ch);
    }
}

static void s40_diag_puts(const char *s)
{
    if (s != NULL) {
        while (*s != '\0') {
            s40_diag_putc(*s++);
        }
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

static void s40_diag_dec(uint32_t val)
{
    char buf[12];
    uint32_t n = 0u;
    if (val == 0u) {
        s40_diag_putc('0');
        return;
    }
    while (val > 0u && n < sizeof(buf)) {
        buf[n++] = (char)('0' + (val % 10u));
        val /= 10u;
    }
    while (n > 0u) {
        s40_diag_putc(buf[--n]);
    }
}

void s40_boot_diag_stage(uint8_t stage, const char *label)
{
    g_boot_stage = stage;
    s40_latch_pc03_power_hold();
    s40_diag_puts("[S40:");
    s40_diag_dec(stage);
    s40_diag_putc(' ');
    s40_diag_puts(label);
    s40_diag_puts("]\r\n");
}

void s40_boot_diag_usb_handover(void)
{
    s40_boot_diag_stage(9u, "usb_sie_handover");
    if (g_hw_uart_active != 0u) {
        (void)uart_wait_tx_idle(0, 10u);
        (void)uart_deinit(0);
        g_hw_uart_active = 0u;
    }
    /* Drive 25 ms SE0 (DP=0, DM=0) so any connected USB host sees a clean bus reset/attach */
    usb_iomode(1u);
    JL_PORTUSB->PU0 &= ~(BIT(0) | BIT(1));
    JL_PORTUSB->PD0 &= ~(BIT(0) | BIT(1));
    JL_PORTUSB->OUT &= ~(BIT(0) | BIT(1));
    JL_PORTUSB->DIR &= ~(BIT(0) | BIT(1));
    udelay(25000u);
    JL_PORTUSB->DIR |= (BIT(0) | BIT(1));
    usb_iomode(0u);
}

void setup_arch(void)
{
    g_boot_stage = 0u;
    s40_latch_pc03_power_hold();
    s40_dp_bitbang_init_24m();
    s40_diag_puts("\r\n[S40:0 setup_arch]\r\n");
    s40_boot_diag_led_blink(1u);
    sdk_orig_setup_arch();
}

void s40_wrap_power_early_flowing(void)
{
    g_boot_stage = 1u;
    s40_latch_pc03_power_hold();
    s40_dp_hw_uart_open();
    s40_boot_diag_stage(1u, "pre_pmu_early");
    power_early_flowing();
    /* power_early_flowing() closes unprotected GPIOs; immediately restore PC03 + DP UART0 */
    s40_latch_pc03_power_hold();
    g_hw_uart_active = 0u;
    s40_dp_hw_uart_open();
    s40_boot_diag_stage(2u, "pmu_early_ok");
}

static void s40_panic_loop(const char *kind, uint32_t pc_val, uint32_t rets_val,
                           uint32_t extra, const char *file, int line, const char *expr)
{
    local_irq_disable();
    s40_latch_pc03_power_hold();
    if (g_boot_stage >= 1u) {
        g_hw_uart_active = 0u;
        s40_dp_hw_uart_open();
    } else {
        s40_dp_bitbang_init_24m();
    }
    for (uint32_t sec = 0u; sec < 60u; sec++) {
        wdt_clear();
        s40_diag_puts("\r\n[S40:PANIC type=");
        s40_diag_puts(kind);
        s40_diag_puts(" stage=");
        s40_diag_dec(g_boot_stage);
        s40_diag_puts(" pc=");
        s40_diag_hex32(pc_val);
        s40_diag_puts(" rets=");
        s40_diag_hex32(rets_val);
        s40_diag_puts(" emu=");
        s40_diag_hex32(extra);
        if (file != NULL) { s40_diag_puts(" file="); s40_diag_puts(file); s40_diag_putc(':'); s40_diag_dec((uint32_t)line); }
        if (expr != NULL) { s40_diag_puts(" expr="); s40_diag_puts(expr); }
        s40_diag_puts("]\r\n");
        for (uint8_t b = 0u; b < 5u; b++) { s40_boot_diag_led_blink(1u); wdt_clear(); }
    }
    cpu_reset();
}

__attribute__((noinline))
void cpu_assert(char *file, int line, bool condition, char *cond_str)
{
    if (!condition) {
        const uint32_t caller = (uint32_t)(uintptr_t)__builtin_return_address(0);
        s40_panic_loop("ASSERT", caller, caller, 0u, file, line, cond_str);
    }
}

void __wrap_exception_analyze(unsigned int *sp)
{
    const uint32_t reti_val = (sp != NULL) ? sp[16] : 0u;
    const uint32_t rets_val = (sp != NULL) ? sp[19] : 0u;
    s40_panic_loop("EXCPT", reti_val, rets_val, q32DSP(0)->EMU_MSG, NULL, 0, NULL);
}
