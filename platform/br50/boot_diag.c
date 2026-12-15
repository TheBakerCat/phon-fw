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
#include <string.h>

#include "app_config.h"
#include "flash_trace.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "power/power_reset.h"
#include "asm/usb_hw.h"
#include "gpio.h"
#include "phon/hal/types.h"
#include "phon/services/crash_store.h"

#define PHON_UART0_BAUD_115200_AT_24M  51u /* 24,000,000 / (4 * (51 + 1)) = 115,384.6 bps */
#define PHON_UART0_CON0_RESET          0x3400u
#define PHON_UART0_CON0_ENABLE         0x3403u
#define PHON_UART0_CON0_CLR_TX_PND     0x2000u
#define PHON_UART0_CON0_TX_PND         0x8000u
#define PHON_EMU_SYSTEM_EXCEPTION     BIT(31)

#define PHON_CRASH_STAGE_MAGIC         0x53344352u /* "S4CR" */
#define PHON_CRASH_STREAK_MAGIC        0x53344353u /* "S4CS" */
#define PHON_CRASH_DFU_STREAK_LIMIT    3u

struct phon_system_fault {
    uint32_t cemu0, cemu1, cemu2, cemu_id;
    uint32_t hemu0, hemu_id;
    uint32_t lemu0, lemu_id;
};

/* Survives cpu_reset() / system_reset() in .debug_record_ram (outside .bss) */
typedef struct {
    uint32_t magic;
    uint16_t crc16;
    uint8_t  boot_stage;
    uint8_t  is_assert;
    uint32_t uptime_ms;
    uint32_t regs[16];
    uint32_t reti;
    uint32_t rets;
    uint32_t psr;
    char     tag_log[36];
} phon_crash_stage_t;

typedef struct {
    uint32_t magic;
    uint32_t streak;
    uint32_t magic_inv;
} phon_crash_streak_t;

static volatile phon_crash_stage_t  g_phon_crash_stage
    __attribute__((section(".debug_record"), aligned(4)));
static volatile phon_crash_streak_t g_phon_crash_streak
    __attribute__((section(".debug_record"), aligned(4)));

extern unsigned long jiffies_msec(void);
extern void sdk_orig_setup_arch(void);
extern void power_early_flowing(void);
extern void ram_protect_close(void) __attribute__((weak));
extern void nvram_set_boot_state(u32 state);
extern bool phon_tentative_boot_in_window(void) __attribute__((weak));

static volatile uint8_t g_boot_stage      = 0u;
static volatile uint8_t g_diag_uart_owned = 1u;

bool phon_boot_diag_owns_usb_pins(void)
{
    return g_diag_uart_owned != 0u;
}

static void phon_uart0_wait_tx_pnd(void)
{
    uint32_t guard = 500000u;
    while (((JL_UART0->CON0 & PHON_UART0_CON0_TX_PND) == 0u) && (--guard > 0u)) {
        __asm__ volatile("nop");
    }
}

static void phon_dp_raw_uart0_open(void)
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

    JL_UART0->CON0 = PHON_UART0_CON0_RESET;
    JL_UART0->CON1 = 0u;
    JL_UART0->CON2 = 0x80u;
    JL_UART0->BAUD = PHON_UART0_BAUD_115200_AT_24M;
    JL_UART0->CON0 = PHON_UART0_CON0_ENABLE;
    JL_UART0->BUF  = 0xFFu; /* Prime TX_PND while DP is still held steady HIGH */
    __asm__ volatile("csync");
    phon_uart0_wait_tx_pnd();
    JL_OMAP->USBDP_OUT = FO_UART0_TX;
    g_diag_uart_owned = 1u;
}

static void phon_diag_putc(char ch)
{
    phon_uart0_wait_tx_pnd();
    JL_UART0->CON0 |= PHON_UART0_CON0_CLR_TX_PND;
    JL_UART0->BUF   = (uint8_t)ch;
    __asm__ volatile("csync");
}

/* Exact 24 MHz crystal-paced delay (12 x 86.7 us = 1.04 ms) with DP held quiet HIGH */
static void phon_crystal_delay_ms(uint32_t ms)
{
    phon_uart0_wait_tx_pnd();
    JL_UART0->CON0 |= PHON_UART0_CON0_CLR_TX_PND;
    JL_UART0->BUF   = 0xFFu;
    __asm__ volatile("csync");
    phon_uart0_wait_tx_pnd();

    const uint32_t prev_omap = JL_OMAP->USBDP_OUT;
    JL_PORTUSB->OUT |= BIT(0);
    JL_OMAP->USBDP_OUT = 0u;
    const uint32_t frames = ms * 12u;
    for (uint32_t i = 0u; i < frames; i++) {
        JL_UART0->CON0 |= PHON_UART0_CON0_CLR_TX_PND;
        JL_UART0->BUF   = 0xFFu;
        __asm__ volatile("csync");
        phon_uart0_wait_tx_pnd();
    }
    JL_OMAP->USBDP_OUT = prev_omap;
}

/* Visible 80 ms push-pull + High-Z panic pulse on confirmed Red LED (PC03) */
void phon_boot_diag_led_blink(uint8_t count)
{
    for (uint8_t i = 0u; i < count; i++) {
        JL_PORTC->PU0 &= ~BIT(3);
        JL_PORTC->PD0 &= ~BIT(3);
        JL_PORTC->DIE |= BIT(3);
        JL_PORTC->OUT |= BIT(3);
        JL_PORTC->DIR &= ~BIT(3);
        phon_crystal_delay_ms(80u);
        JL_PORTC->OUT &= ~BIT(3);
        phon_crystal_delay_ms(80u);
        JL_PORTC->DIR |= BIT(3);
        JL_PORTC->DIE &= ~BIT(3);
        if (i + 1u < count) { phon_crystal_delay_ms(80u); }
    }
}

static void phon_diag_puts(const char *s)
{
    if (s != NULL) {
        while (*s != '\0') { phon_diag_putc(*s++); }
    }
}

static void phon_diag_hex32(uint32_t val)
{
    static const char k_hex[16] = "0123456789abcdef";
    phon_diag_puts("0x");
    for (int shift = 28; shift >= 0; shift -= 4) {
        phon_diag_putc(k_hex[(val >> (uint32_t)shift) & 0x0Fu]);
    }
}

static void phon_diag_hex_field(const char *label, uint32_t value)
{
    phon_diag_puts(label);
    phon_diag_hex32(value);
}

static void phon_diag_system_fault(const struct phon_system_fault *fault)
{
    phon_diag_hex_field("[PHON:SYS cemu0=", fault->cemu0);
    phon_diag_hex_field(" cemu1=", fault->cemu1);
    phon_diag_hex_field(" cemu2=", fault->cemu2);
    phon_diag_hex_field(" cemu_id=", fault->cemu_id);
    phon_diag_hex_field(" hemu0=", fault->hemu0);
    phon_diag_hex_field(" hemu_id=", fault->hemu_id);
    phon_diag_hex_field(" lemu0=", fault->lemu0);
    phon_diag_hex_field(" lemu_id=", fault->lemu_id);
    phon_diag_puts("]\r\n");
}

static void phon_diag_dec(uint32_t val)
{
    char buf[12];
    uint32_t n = 0u;
    if (val == 0u) { phon_diag_putc('0'); return; }
    while (val > 0u && n < sizeof(buf)) {
        buf[n++] = (char)('0' + (val % 10u));
        val /= 10u;
    }
    while (n > 0u) { phon_diag_putc(buf[--n]); }
}

void phon_boot_diag_stage(uint8_t stage, const char *label)
{
    g_boot_stage = stage;
    if (g_diag_uart_owned == 0u) { return; }
    phon_diag_puts("[PHON:");
    phon_diag_dec(stage);
    phon_diag_putc(' ');
    phon_diag_puts(label);
    phon_diag_puts("]\r\n");
}

void phon_boot_diag_usb_handover(void)
{
    phon_boot_diag_stage(15u, "usb_sie_handover");
    phon_crystal_delay_ms(2u);
    JL_OMAP->USBDP_OUT = 0u;
    JL_UART0->CON0     = PHON_UART0_CON0_RESET;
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

static const char *phon_path_basename(const char *path)
{
    if (path == NULL) { return "?"; }
    const char *base = path;
    for (const char *p = path; *p != '\0'; ++p) {
        if (*p == '/' || *p == '\\') { base = p + 1; }
    }
    return base;
}

static size_t phon_buf_str(char *dst, size_t pos, size_t cap, const char *s)
{
    if (dst == NULL || cap == 0u || s == NULL) { return pos; }
    while (*s != '\0' && (pos + 1u) < cap) { dst[pos++] = *s++; }
    dst[pos] = '\0';
    return pos;
}

static size_t phon_buf_dec(char *dst, size_t pos, size_t cap, uint32_t val)
{
    char tmp[12];
    size_t n = 0u;
    if (val == 0u) { tmp[n++] = '0'; }
    else {
        while (val > 0u && n < sizeof(tmp)) {
            tmp[n++] = (char)('0' + (val % 10u));
            val /= 10u;
        }
    }
    while (n > 0u && (pos + 1u) < cap) { dst[pos++] = tmp[--n]; }
    if (cap > 0u) { dst[pos] = '\0'; }
    return pos;
}

static size_t phon_buf_hex8(char *dst, size_t pos, size_t cap, uint32_t val)
{
    static const char k_hex[] = "0123456789abcdef";
    for (int shift = 28; shift >= 0; shift -= 4) {
        if ((pos + 1u) < cap) { dst[pos++] = k_hex[(val >> (uint32_t)shift) & 0x0Fu]; }
    }
    if (cap > 0u) { dst[pos] = '\0'; }
    return pos;
}

static size_t phon_buf_hex2(char *dst, size_t pos, size_t cap, uint8_t val)
{
    static const char k_hex[] = "0123456789abcdef";
    if ((pos + 1u) < cap) { dst[pos++] = k_hex[(val >> 4u) & 0x0Fu]; }
    if ((pos + 1u) < cap) { dst[pos++] = k_hex[val & 0x0Fu]; }
    if (cap > 0u) { dst[pos] = '\0'; }
    return pos;
}

static uint16_t phon_stage_crc16(const phon_crash_stage_t *st)
{
    const uint8_t *raw = (const uint8_t *)st;
    uint16_t crc = 0u;
    for (size_t i = 6u; i < sizeof(*st); ++i) {
        crc ^= (uint16_t)((uint16_t)raw[i] << 8u);
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1u) ^ 0x1021u) : (uint16_t)(crc << 1u);
        }
    }
    return crc;
}

static uint32_t phon_crash_streak_bump(void)
{
    uint32_t streak = 0u;
    if (g_phon_crash_streak.magic == PHON_CRASH_STREAK_MAGIC &&
        g_phon_crash_streak.magic_inv == ~PHON_CRASH_STREAK_MAGIC) {
        streak = g_phon_crash_streak.streak;
    }
    if (streak < 255u) { streak++; }
    g_phon_crash_streak.magic     = PHON_CRASH_STREAK_MAGIC;
    g_phon_crash_streak.streak    = streak;
    g_phon_crash_streak.magic_inv = ~PHON_CRASH_STREAK_MAGIC;
    __asm__ volatile("csync" ::: "memory");
    return streak;
}

void phon_boot_diag_clear_crash_streak(void)
{
    g_phon_crash_streak.magic     = PHON_CRASH_STREAK_MAGIC;
    g_phon_crash_streak.streak    = 0u;
    g_phon_crash_streak.magic_inv = ~PHON_CRASH_STREAK_MAGIC;
    __asm__ volatile("csync" ::: "memory");
}

static void phon_stage_crash_record(const char *kind, bool is_assert,
                                   const uint32_t regs[16], uint32_t reti_val,
                                   uint32_t rets_val, uint32_t emu_val,
                                   const char *file, int line,
                                   const struct phon_system_fault *system_fault)
{
    phon_crash_stage_t st;
    memset(&st, 0, sizeof(st));
    st.boot_stage = g_boot_stage;
    st.is_assert  = is_assert ? 1u : 0u;
    st.uptime_ms  = (g_boot_stage >= 4u) ? (uint32_t)jiffies_msec() : 0u;
    if (regs != NULL) {
        memcpy(st.regs, regs, sizeof(st.regs));
    }
    st.reti = reti_val;
    st.rets = rets_val;
    st.psr  = emu_val;

    /* "EX0 s=14 c=XXXXXXXX h=XXXXXXXX i=XX" = 35 chars, fits tag_log[36] lossless. */
    const char *tag_kind = kind;
    if (file == NULL && system_fault != NULL) {
        tag_kind = (current_cpu_id() == 0u) ? "EX0" : "EX1";
    }
    size_t p = phon_buf_str(st.tag_log, 0u, sizeof(st.tag_log), tag_kind);
    p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " s=");
    p = phon_buf_dec(st.tag_log, p, sizeof(st.tag_log), g_boot_stage);
    if (file != NULL) {
        p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " ");
        p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), phon_path_basename(file));
        p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), ":");
        (void)phon_buf_dec(st.tag_log, p, sizeof(st.tag_log), (uint32_t)line);
    } else if (system_fault != NULL) {
        if (system_fault->cemu0 == 0u && system_fault->hemu0 == 0u) {
            p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " 1=");
            p = phon_buf_hex8(st.tag_log, p, sizeof(st.tag_log), system_fault->cemu1);
            p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " l=");
            p = phon_buf_hex8(st.tag_log, p, sizeof(st.tag_log), system_fault->lemu0);
            p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " i=");
            (void)phon_buf_hex2(st.tag_log, p, sizeof(st.tag_log), (uint8_t)system_fault->lemu_id);
        } else {
            p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " c=");
            p = phon_buf_hex8(st.tag_log, p, sizeof(st.tag_log), system_fault->cemu0);
            p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " h=");
            p = phon_buf_hex8(st.tag_log, p, sizeof(st.tag_log), system_fault->hemu0);
            p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " i=");
            (void)phon_buf_hex2(st.tag_log, p, sizeof(st.tag_log), (uint8_t)system_fault->hemu_id);
        }
    } else {
        p = phon_buf_str(st.tag_log, p, sizeof(st.tag_log), " e=");
        (void)phon_buf_hex8(st.tag_log, p, sizeof(st.tag_log), emu_val);
    }
    st.crc16 = phon_stage_crc16(&st);
    st.magic = PHON_CRASH_STAGE_MAGIC;

    memcpy((void *)&g_phon_crash_stage, &st, sizeof(st));
    __asm__ volatile("csync" ::: "memory");
}

static bool phon_boot_is_crash_recovery_early(void)
{
    if (g_phon_crash_stage.magic == PHON_CRASH_STAGE_MAGIC) {
        return true;
    }
    return is_reset_source(P33_WDT_RST) || is_reset_source(P11_WDT_RST) ||
           is_system_reset(EXCEPTION_FLAG) || is_system_reset(ASSERT_FLAG);
}

bool phon_boot_diag_commit_pending_crash(void)
{
    bool recovered = false;
    phon_crash_stage_t st;
    memcpy(&st, (const void *)&g_phon_crash_stage, sizeof(st));

    if (st.magic == PHON_CRASH_STAGE_MAGIC && phon_stage_crc16(&st) == st.crc16) {
        g_phon_crash_stage.magic = 0u;
        __asm__ volatile("csync" ::: "memory");
        (void)phon_crash_record_save_tagged(st.regs, st.reti, st.rets, st.psr,
                                           st.uptime_ms, st.tag_log);
        recovered = true;
    } else if (is_reset_source(P33_WDT_RST) || is_reset_source(P11_WDT_RST)) {
        uint32_t regs[16];
        memset(regs, 0, sizeof(regs));
        const uint32_t wdt_mask = (is_reset_source(P33_WDT_RST) ? 1u : 0u) |
                                  (is_reset_source(P11_WDT_RST) ? 2u : 0u);
        regs[0] = wdt_mask;
        (void)phon_crash_record_save_tagged(regs, 0u, 0u, wdt_mask, 0u,
                                           (wdt_mask & 2u) != 0u ? "WDT_RESET p11" : "WDT_RESET p33");
        recovered = true;
    } else if (is_system_reset(EXCEPTION_FLAG) || is_system_reset(ASSERT_FLAG)) {
        uint32_t regs[16];
        memset(regs, 0, sizeof(regs));
        const bool is_a = is_system_reset(ASSERT_FLAG);
        regs[0] = is_a ? 2u : 1u;
        (void)phon_crash_record_save_tagged(regs, 0u, 0u, regs[0], 0u,
                                           is_a ? "ASSERT_RESET" : "EXCPT_RESET");
        recovered = true;
    }

    if (recovered) {
        phon_crash_set_silent_boot(true);
    }
    return recovered;
}

/* Strictly extinguish both confirmed LEDs: Red (PC03) & White (PB04) into High-Z.
 * Stock v1.0.3.0 app.bin @ 0x040AF815: led0=PC03(35), led1=PB04(20), TWO_IO_TWO_LED.
 * PC02 is an external input (PU10K) and is intentionally untouched here. */
static void phon_boot_diag_leds_off(void)
{
    JL_PORTC->DIR |= BIT(3);
    JL_PORTC->DIE &= ~BIT(3);
    JL_PORTC->OUT &= ~BIT(3);
    JL_PORTC->PU0 &= ~BIT(3);
    JL_PORTC->PU1 &= ~BIT(3);
    JL_PORTC->PD0 &= ~BIT(3);
    JL_PORTC->PD1 &= ~BIT(3);
    JL_PORTC->HD0 &= ~BIT(3);
    JL_PORTC->HD1 &= ~BIT(3);

    JL_PORTB->DIR |= BIT(4);
    JL_PORTB->DIE &= ~BIT(4);
    JL_PORTB->OUT &= ~BIT(4);
    JL_PORTB->PU0 &= ~BIT(4);
    JL_PORTB->PU1 &= ~BIT(4);
    JL_PORTB->PD0 &= ~BIT(4);
    JL_PORTB->PD1 &= ~BIT(4);
    JL_PORTB->HD0 &= ~BIT(4);
    JL_PORTB->HD1 &= ~BIT(4);
}

void setup_arch(void)
{
    g_boot_stage = 0u;
    phon_boot_diag_leds_off();
    phon_dp_raw_uart0_open();
    const bool silent = phon_boot_is_crash_recovery_early();
    phon_diag_puts(silent ? "\r\n[PHON:0 setup_arch silent_recovery]\r\n"
                         : "\r\n[PHON:0 setup_arch]\r\n");
    sdk_orig_setup_arch();
}

void phon_wrap_power_early_flowing(void)
{
    phon_boot_diag_stage(1u, "pre_pmu_early");
    power_early_flowing();
    /* power_early_flowing() closes unprotected GPIOs; keep Red(PC03)/White(PB04) dark + DP UART0 */
    phon_boot_diag_leds_off();
    phon_dp_raw_uart0_open();
    phon_boot_diag_stage(2u, "pmu_early_ok");
}

static void phon_panic_loop(const char *kind, bool is_assert,
                           const uint32_t regs[16], uint32_t pc_val, uint32_t rets_val,
                           uint32_t emu_val, const char *file, int line, const char *expr,
                           const struct phon_system_fault *system_fault)
{
    local_irq_disable();
    const uint32_t cpu_id = (uint32_t)core_num();
    phon_boot_diag_leds_off();

    /* Stage full crash record in .debug_record RAM so next boot commits it to 0x1F4000 */
    phon_stage_crash_record(kind, is_assert, regs, pc_val, rets_val, emu_val, file, line, system_fault);
    const uint32_t streak = phon_crash_streak_bump();

    phon_dp_raw_uart0_open();
    wdt_clear();
    phon_diag_puts("\r\n[PHON:PANIC type=");
    phon_diag_puts(kind);
    phon_diag_puts(" cpu=");
    phon_diag_dec(cpu_id);
    phon_diag_puts(" stage=");
    phon_diag_dec(g_boot_stage);
    phon_diag_puts(" streak=");
    phon_diag_dec(streak);
    phon_diag_hex_field(" pc=", pc_val);
    phon_diag_hex_field(" rets=", rets_val);
    phon_diag_hex_field(" emu=", emu_val);
    if (file != NULL) {
        phon_diag_puts(" file=");
        phon_diag_puts(phon_path_basename(file));
        phon_diag_putc(':');
        phon_diag_dec((uint32_t)line);
    }
    if (expr != NULL) { phon_diag_puts(" expr="); phon_diag_puts(expr); }
    phon_diag_puts("]\r\n");
    if (system_fault != NULL) { phon_diag_system_fault(system_fault); }
    for (unsigned core = 0u; core < 2u; ++core) {
        phon_diag_puts("[PHON:NOR cpu=");
        phon_diag_dec(core);
        phon_diag_hex_field(" op=", g_phon_flash_trace[core].operation);
        phon_diag_hex_field(" addr=", g_phon_flash_trace[core].address);
        phon_diag_hex_field(" len=", g_phon_flash_trace[core].length);
        phon_diag_puts("]\r\n");
    }
    phon_crystal_delay_ms(5u);

    /*
     * F3 Silent Auto-Reboot policy:
     *  - Tentative OTA window: reset immediately (no DFU park) so rollback executes.
     *  - Normal runtime crash (streak < 3): silent reset directly into app (no DFU hang!).
     *  - Persistent boot-loop (streak >= 3 before 30s uptime): safe USB MaskROM DFU fallback.
     */
    const bool in_tentative = (phon_tentative_boot_in_window != NULL) && phon_tentative_boot_in_window();
    if (!in_tentative && streak >= PHON_CRASH_DFU_STREAK_LIMIT) {
        if (ram_protect_close != NULL) { ram_protect_close(); }
        nvram_set_boot_state(2u);
        cpu_reset();
    }
    system_reset(is_assert ? ASSERT_FLAG : EXCEPTION_FLAG);
    cpu_reset();
}

extern u8 is_lowpower_anc_active(void) __attribute__((weak));

__attribute__((noinline))
void cpu_assert(char *file, int line, bool condition, char *cond_str)
{
    if (!condition) {
        const uint32_t caller = (uint32_t)(uintptr_t)__builtin_return_address(0);
        uint32_t regs[16];
        memset(regs, 0, sizeof(regs));
        regs[0] = g_boot_stage;
        regs[1] = (uint32_t)line;
        regs[2] = JL_HEMU->MSG0;
        regs[9]  = *(const volatile uint32_t *)0x00FD0100u; /* JL_PMU->PMU_CON */
        regs[10] = *(const volatile uint32_t *)0x00FD0104u; /* JL_PMU->PMU_STA */
        regs[12] = *(const volatile uint32_t *)0x00FE0410u; /* HSB SYS_SEL */
        if (g_boot_stage >= 7u) {
            regs[3] = *(const volatile uint32_t *)0x00F2A900u; /* P11_LPTMR0->CON0 */
            regs[4] = *(const volatile uint32_t *)0x00F2A904u; /* P11_LPTMR0->CON1 */
            regs[5] = *(const volatile uint32_t *)0x00F2A908u; /* P11_LPTMR0->CON2 */
            regs[6] = *(const volatile uint32_t *)0x00F2A90Cu; /* P11_LPTMR0->PRD */
            regs[7] = *(const volatile uint32_t *)0x00F2A910u; /* P11_LPTMR0->RSC */
            regs[8] = *(const volatile uint32_t *)0x00F2A914u; /* P11_LPTMR0->CNT */
            const uint32_t anc_lp = (is_lowpower_anc_active != NULL) ? (uint32_t)is_lowpower_anc_active() : 0xFFu;
            const uint32_t btosc_k = *(const volatile uint8_t *)0x00F21F0Au;
            const uint32_t pwr_m   = *(const volatile uint8_t *)0x00F21F11u;
            const uint32_t lrc_prd = *(const volatile uint8_t *)0x00F21F00u;
            regs[11] = (anc_lp & 0xFFu) | ((btosc_k & 0xFFu) << 8) |
                       ((pwr_m & 0xFFu) << 16) | ((lrc_prd & 0xFFu) << 24);
            const uint32_t lrc_lo = *(const volatile uint8_t *)0x00F21F0Eu;
            const uint32_t lrc_hi = *(const volatile uint8_t *)0x00F21F0Fu;
            regs[13] = lrc_lo | (lrc_hi << 8); /* M2P_LRC_FEQ (lrc_hz / 10) */
        }
        regs[15] = caller;
        phon_panic_loop("ASSERT", true, regs, caller, caller, JL_HEMU->MSG0, file, line, cond_str, NULL);
    }
}

void __wrap_exception_analyze(unsigned int *sp)
{
    const uint32_t emu = q32DSP(core_num())->EMU_MSG;
    uint32_t regs[16];
    memset(regs, 0, sizeof(regs));
    if (sp != NULL) {
        for (unsigned i = 0u; i < 16u; ++i) {
            regs[i] = sp[i];
        }
    }
    const uint32_t reti_val = (sp != NULL) ? sp[16] : 0u;
    const uint32_t rets_val = (sp != NULL) ? sp[19] : 0u;
    struct phon_system_fault fault;
    const struct phon_system_fault *system_fault = NULL;
    if ((emu & PHON_EMU_SYSTEM_EXCEPTION) != 0u) {
        /* Snapshot before the panic handler reconfigures USB and UART0. */
        fault = (struct phon_system_fault){
            .cemu0 = JL_CEMU->MSG0, .cemu1 = JL_CEMU->MSG1,
            .cemu2 = JL_CEMU->MSG2, .cemu_id = JL_CEMU->ID,
            .hemu0 = JL_HEMU->MSG0, .hemu_id = JL_HEMU->ID,
            .lemu0 = JL_LEMU->MSG0, .lemu_id = JL_LEMU->ID,
        };
        system_fault = &fault;
    }
    phon_panic_loop("EXCPT", false, regs, reti_val, rets_val, emu, NULL, 0, NULL, system_fault);
}
