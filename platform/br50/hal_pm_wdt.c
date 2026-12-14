/*
 * JL7083F6 (br50) PMU, DCDC, Safe <=20 mA Charger Guard, P11 HW WDT & MaskROM DFU HAL
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/bsp/led_probe.h"
#include "s40/hal/types.h"
#include "s40/hal/gpio.h"
#include "s40/hal/led.h"
#include "s40/hal/pm.h"

#include "app_config.h"
#include "anc_backend.h"
#include "a2dp_player.h"
#include "system/includes.h"
#include "clock.h"
#include "asm/gptimer_hw.h"
#include "asm/gpio_hw.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "power/power_wakeup.h"
#include "asm/charge.h"

#define S40_P11_WDT_CON0_ADDR         0x00F2A800u
#define S40_P11_WDT_INT_MODE_BIT      (1u << 6)
#define S40_UPGRADE_USB_MASKROM_KEY   2u
#define S40_CHARGER_MAX_SAFE_MA       20u
#define S40_CHARGER_MAX_FULL_V_ENUM   8u /* CHARGE_FULL_V_4199 (<= 4.20 V) */
#define S40_BR50_PIN_LED_RED_PC03     35u /* Confirmed stock v1.0.3.0 led0 = PC03 (BRIGHT_BY_HIGH) */
#define S40_BR50_PIN_EXT_WAKEUP_PC04  36u
#define S40_BR50_PIN_LED_WHITE_PB04   20u /* Confirmed stock v1.0.3.0 led1 = PB04 (BRIGHT_BY_HIGH) */
#define S40_BR50_PIN_ADC0_PA05        5u
#define S40_BR50_PIN_ADC0_PA06        6u

extern void s40_br50_sys_cfg_anchor(void);
extern void s40_br50_p11_set_sf_keep(bool keep_p11_alive);
extern int  s40_br50_p11_stage_wom(uint8_t wom_thr_mg, int detected_int_pin);
extern bool s40_br50_usb_is_host_online(void);
extern void s40_br50_usb_shutdown(void);
extern int s40_br50_audio_shutdown(void);
extern void s40_log(const char *fmt, ...);
extern void gpio_config_soft_poweroff(void);

extern unsigned long jiffies_msec(void);
extern void udelay(u32 us);
extern void mdelay(u32 ms);
extern void ram_protect_close(void) __attribute__((weak));
extern void nvram_set_boot_state(u32 state);

/* Earliest board_power_init() GPIO hook: keep both Red (PC03) & White (PB04) LEDs strictly dark */
int gpio_config_init(void)
{
    s40_hal_gpio_configure(S40_BR50_PIN_LED_RED_PC03, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_BR50_PIN_LED_WHITE_PB04, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_BR50_PIN_ADC0_PA05, S40_GPIO_HIGHZ);
    s40_hal_gpio_configure(S40_BR50_PIN_ADC0_PA06, S40_GPIO_HIGHZ);
    return 0;
}

int gpio_config_uninit(void)
{
    return 0;
}

/* Satisfy SDK cpu/br50/power/key_wakeup.c callback without linking key_driver.c */
void key_active_set(u8 port)
{
    (void)port;
}

uint32_t s40_hal_uptime_ms(void)
{
    return (uint32_t)jiffies_msec();
}

void s40_hal_delay_us(uint32_t us)
{
    udelay(us);
}

void s40_hal_delay_ms(uint32_t ms)
{
    if (os_task_get_handle("app_core") != NULL && ms >= 10u) {
        os_time_dly((int)(ms / 10u));
    } else {
        mdelay(ms);
    }
}

void s40_hal_wdt_arm_hw_reset_8s(void)
{
    s40_br50_sys_cfg_anchor();
    /* wdt_init(WDT_8S) unlocks wdt_key_patch() and clears INT_MODE bit 6 -> HW reset */
    wdt_init(WDT_8S);
    wdt_enable();
    wdt_clear();
}

void s40_hal_wdt_kick(void)
{
    wdt_clear();
}

bool s40_hal_pm_is_vbus_present(void)
{
    if (s40_br50_usb_is_host_online() || s40_hal_gpio_read(S40_BR50_PIN_EXT_WAKEUP_PC04)) {
        return true;
    }
    return (LVCMP_DET_GET() != 0) || (LDO5V_DET_GET() != 0);
}

static void s40_p33_wake_cb(P33_IO_WKUP_EDGE edge)
{
    (void)edge;
}

static bool g_p33_wkup_inited;

void s40_br50_arm_soff_wakeups(void)
{
    /* Restore digital input buffers + pull resistors on PB01 (Power/ADKEY) and PC04 (VBUS/ext wake) */
    JL_PORTB->DIR  |= BIT(1);
    JL_PORTB->PD0  &= ~BIT(1);
    JL_PORTB->PD1  &= ~BIT(1);
    JL_PORTB->PU1  &= ~BIT(1);
    JL_PORTB->PU0  |= BIT(1);
    JL_PORTB->DIE  |= BIT(1);
    JL_PORTB->DIEH |= BIT(1);

    JL_PORTC->DIR  |= BIT(4);
    JL_PORTC->PU0  &= ~BIT(4);
    JL_PORTC->PU1  &= ~BIT(4);
    JL_PORTC->PD1  &= ~BIT(4);
    JL_PORTC->PD0  |= BIT(4);
    JL_PORTC->DIE  |= BIT(4);
    JL_PORTC->DIEH |= BIT(4);
    udelay(20u);

    if (!g_p33_wkup_inited) {
        g_p33_wkup_inited = true;
        static const struct _p33_io_wakeup_config pb01_wk = {
            .pullup_down_mode = PORT_INPUT_PULLUP_10K,
            .filter           = PORT_FLT_4ms, /* BR50 P33 max HW filter (0x040760de); >4ms asserts p33_io_edge.c:206 */
            .edge             = FALLING_EDGE,
            .gpio             = IO_PORTB_01,
            .callback         = s40_p33_wake_cb,
        };
        static const struct _p33_io_wakeup_config pc04_wk = {
            .pullup_down_mode = PORT_INPUT_PULLDOWN_10K,
            .filter           = PORT_FLT_4ms, /* Must match shared pwk_hdl filter (p33_io_edge.c:183) */
            .edge             = RISING_EDGE,
            .gpio             = IO_PORTC_04,
            .callback         = s40_p33_wake_cb,
        };
        p33_io_wakeup_port_init(&pb01_wk);
        p33_io_wakeup_port_init(&pc04_wk);
    }
    const bool pb01_high = (gpio_read(IO_PORTB_01) != 0);
    const bool pc04_low  = (gpio_read(IO_PORTC_04) == 0);
    p33_io_wakeup_enable(IO_PORTB_01, pb01_high ? 1 : 0);
    p33_io_wakeup_enable(IO_PORTC_04, pc04_low ? 1 : 0);
    gpio_longpress_pin0_reset_config(IO_PORTB_01, 0, 8, 1, PORT_KEEP_STATE, 0);
}

int s40_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum)
{
    /* CRITICAL HARDWARE SAFETY INVARIANT: S40 has no DCDC09 buck (must be 6), <= 20 mA / 4.20 V */
    if (dcdc_mode != 6u || max_ma > S40_CHARGER_MAX_SAFE_MA || full_v_enum > S40_CHARGER_MAX_FULL_V_ENUM) {
        return S40_ERR_ARG;
    }

    /* External charger IC handles LiPo charging; force dual-buck DCDC18+DCDC12 (mode 6) active */
    power_set_dcdc_type((enum POWER_DCDC_TYPE)dcdc_mode);
    power_set_mode(PWR_DCDC15);
    /* Keep NOR flash on VDDIO standby across pdown (eliminates cold flash tPUW spin on wake) */
    (void)power_control(PCONTROL_FLASH_PG_VDDIO, 1u);

    /* Arm PB01 button + PC04 charger wakeups once (prevents duplicate p33_io_edge.c:416 assert on power-off) */
    s40_br50_arm_soff_wakeups();
    return S40_OK;
}

extern void s40_proto_kv_flush_now(void) __attribute__((weak));

void s40_hal_pm_reboot_system(void)
{
    if (s40_proto_kv_flush_now != NULL && !cpu_in_irq()) {
        s40_proto_kv_flush_now();
    }
    cpu_reset();
}

void s40_hal_pm_reboot_maskrom_dfu(void)
{
    local_irq_disable();
    if (ram_protect_close != NULL) {
        ram_protect_close();
    }
    nvram_set_boot_state(S40_UPGRADE_USB_MASKROM_KEY);
    cpu_reset();
}

int s40_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin)
{
    return s40_br50_p11_stage_wom(wom_thr_mg, detected_int_pin);
}

static void s40_br50_wait_pb01_release(void)
{
    /* Wait until active-LOW Power button (PB01) is stably released (>=120 ms HIGH)
     * so release contact bounce cannot immediately wake soft-poweroff. Keep Red LED
     * solid ON while held so the user clearly sees power-off was accepted. */
    JL_PORTB->DIR  |= BIT(1);
    JL_PORTB->PD0  &= ~BIT(1);
    JL_PORTB->PD1  &= ~BIT(1);
    JL_PORTB->PU1  &= ~BIT(1);
    JL_PORTB->PU0  |= BIT(1);
    JL_PORTB->DIE  |= BIT(1);
    JL_PORTB->DIEH |= BIT(1);

    uint32_t high_ms = 0u;
    uint32_t waited_ms = 0u;
    bool led_shown = false;
    while (high_ms < 160u && waited_ms < 6000u) {
        wdt_clear();
        if (gpio_read(IO_PORTB_01) != 0) {
            high_ms += 10u;
        } else {
            high_ms = 0u;
            if (!led_shown) {
                s40_hal_led_set_raw(true, false);
                led_shown = true;
            }
        }
        mdelay(10u);
        waited_ms += 10u;
    }
    s40_hal_led_set_raw(false, false);
    mdelay(10u);
}

void s40_hal_pm_enter_smart_soff(void)
{
    s40_br50_anc_shutdown();
    s40_br50_usb_shutdown();
    s40_br50_p11_set_sf_keep(true);
    (void)power_control(PCONTROL_SF_VDDIO_KEEP, VDDIO_KEEP_TYPE_PG);
    (void)power_control(PCONTROL_SF_KEEP_LRC, 1u);
    (void)power_control(PCONTROL_SF_KEEP_NVDD, 1u);
    (void)power_control(PCONTROL_SF_KEEP_PVDD, 1u);
    if (g_p33_wkup_inited) {
        p33_io_wakeup_enable(IO_PORTB_01, 0);
        p33_io_wakeup_enable(IO_PORTC_04, 0);
    }
    /* power_set_soft_poweroff() calls gpio_config_soft_poweroff() -> s40_br50_arm_soff_wakeups()
     * once right before core shutdown and IRQ disable (prevents double-arming). */
    power_set_soft_poweroff();
}

extern bool s40_br50_p11_is_findmy_wake_armed(void);

void s40_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin)
{
    if (g_p33_wkup_inited) {
        p33_io_wakeup_enable(IO_PORTB_01, 0);
        p33_io_wakeup_enable(IO_PORTC_04, 0);
    }
    s40_hal_bt_prepare_poweroff();
    const int rc = s40_br50_audio_shutdown();
    s40_log("[S40:DAC_OFF rc=%d]\n", rc);
    s40_br50_usb_shutdown();
    const bool keep_findmy = s40_br50_p11_is_findmy_wake_armed();
    s40_br50_p11_set_sf_keep(false);
    s40_hal_gpio_configure(imu_pwr_pin, S40_GPIO_OUT_LOW);
    if (keep_findmy) {
        (void)power_control(PCONTROL_SF_VDDIO_KEEP, VDDIO_KEEP_TYPE_PG);
        (void)power_control(PCONTROL_SF_KEEP_LRC, 1u);
        (void)power_control(PCONTROL_SF_KEEP_NVDD, 1u);
        (void)power_control(PCONTROL_SF_KEEP_PVDD, 1u);
    } else {
        (void)power_control(PCONTROL_SF_KEEP_LRC, 0u);
        (void)power_control(PCONTROL_SF_KEEP_NVDD, 0u);
    }
    s40_br50_wait_pb01_release();
    s40_hal_gpio_configure(hold_pin, S40_GPIO_HIGHZ);
    /* power_set_soft_poweroff() runs gpio_config_soft_poweroff() -> s40_br50_arm_soff_wakeups()
     * once cleanly after release settle and before __power_soff_down(). */
    power_set_soft_poweroff();
}

/* ---------------- HW-1 Silicon Diagnostic Ops (br50) ---------------- */

extern bool s40_br50_usb_is_active(void);
extern bool s40_br50_anc_dma_is_active(void);
extern bool s40_br50_bt_sniff_requested(void);

#define S40_BR50_PMU_DCDC_REG_ADDR    0x00FD0300u
#define S40_BR50_M2P_PWR_MODE_ADDR    0x00F21F11u
#define S40_BR50_DCDC18_CON1_ADDR     0x00F2C384u
#define S40_BR50_DCDC12_CON1_ADDR     0x00F2C3A4u
#define S40_BR50_LPCTMU_GPCNT_GUARD   200000u

static void hw1_append_lock_name(char *dst, size_t *pos, size_t cap, const char *name)
{
    if (dst == NULL || pos == NULL || cap == 0u || name == NULL || name[0] == '\0') {
        return;
    }
    if (*pos > 0u && (*pos + 1u) < cap) {
        dst[(*pos)++] = ',';
    }
    while (*name != '\0' && (*pos + 1u) < cap) {
        dst[(*pos)++] = *name++;
    }
    dst[*pos] = '\0';
}

static bool s40_br50_hw1_read_power_snap(s40_hw1_power_snap_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->sys_hz    = (uint32_t)clk_get("sys");
    out->lsb_hz    = (uint32_t)clk_get("lsb");
    out->hsb_sel   = (uint32_t)JL_HSBCLK->HSB_SEL;
    out->hsb_div   = (uint32_t)JL_HSBCLK->HSB_DIV;
    const uint32_t raw_dcdc = *(const volatile uint32_t *)(uintptr_t)S40_BR50_PMU_DCDC_REG_ADDR;
    const uint32_t m2p_mode = (uint32_t)(*(const volatile uint8_t *)(uintptr_t)S40_BR50_M2P_PWR_MODE_ADDR);
    const uint32_t d18_en   = ((*(const volatile uint32_t *)(uintptr_t)S40_BR50_DCDC18_CON1_ADDR) & BIT(1)) ? 1u : 0u;
    const uint32_t d12_en   = ((*(const volatile uint32_t *)(uintptr_t)S40_BR50_DCDC12_CON1_ADDR) & BIT(1)) ? 1u : 0u;
    out->dcdc_reg  = (raw_dcdc & 0xFFFFu) | ((m2p_mode & 0xFFu) << 16u) | (d18_en << 24u) | (d12_en << 25u);
    out->dcdc_type = (uint8_t)TCFG_DCDC_TYPE;
    out->ana_read  = (uint8_t)P33_CON_GET(P3_ANA_READ);
    out->lp_sel    = (uint8_t)TCFG_LOWPOWER_LOWPOWER_SEL;

    if (s40_hal_pm_is_vbus_present())    { out->flags |= S40_HW1_PWR_FLAG_VBUS; }
    if (s40_hal_gpio_read(S40_BR50_PIN_EXT_WAKEUP_PC04)) { out->flags |= S40_HW1_PWR_FLAG_PC04; }
    if (s40_br50_usb_is_active())        { out->flags |= S40_HW1_PWR_FLAG_USB_SIE; }
    if (s40_br50_anc_dma_is_active())    { out->flags |= S40_HW1_PWR_FLAG_ANC_DMA; }
    if (s40_br50_bt_sniff_requested())   { out->flags |= S40_HW1_PWR_FLAG_SNIFF_REQ; }

    size_t pos = 0u;
    const struct lp_target *p;
    list_for_each_lp_target(p) {
        if (out->lp_target_total < 255u) {
            out->lp_target_total++;
        }
        if (p->is_idle != NULL && p->is_idle() == 0u) {
            if (out->lp_locks_active < 255u) {
                out->lp_locks_active++;
            }
            hw1_append_lock_name(out->active_locks, &pos, sizeof(out->active_locks),
                                 (p->name != NULL) ? p->name : "?");
        }
    }
    if (pos == 0u) {
        hw1_append_lock_name(out->active_locks, &pos, sizeof(out->active_locks), "none");
    }
    return true;
}

/*
 * Direct MSYS P11_LPCTM0 + JL_GPCNT0 raw capacitance frequency probe.
 * Strictly restricted to free channels 0 (PB00) and 4 (PB04); never touches
 * PB01 (ADKEY) or PB02/PB03 (I2C0). Restores P11_PORT and disables analog immediately.
 */
static bool s40_br50_hw1_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    if (out_khz == NULL || (ch != 0u && ch != 4u)) {
        return false;
    }
    const uint8_t pin = (ch == 0u) ? 16u : 20u; /* PB00=16, PB04=20 */
    const u32 saved_pb_sel = P11_PORT->PB_SEL;
    const u32 saved_pb_dir = P11_PORT->PB_DIR;
    const u32 saved_pb_die = P11_PORT->PB_DIE;
    const u32 saved_pb_pu0 = P11_PORT->PB_PU0;
    const u32 saved_pb_pu1 = P11_PORT->PB_PU1;
    const u32 saved_pb_pd0 = P11_PORT->PB_PD0;
    const u32 saved_pb_pd1 = P11_PORT->PB_PD1;
    const u32 saved_och    = P11_PORT->OCH_CON0;
    const u32 saved_sys0   = P11_SYSTEM->P11_SYS_CON0;
    const u32 saved_ana0   = P11_LPCTM0->ANA0;
    const u32 saved_ana1   = P11_LPCTM0->ANA1;
    const u32 saved_con0   = P11_LPCTM0->CON0;
    const u32 saved_con1   = P11_LPCTM0->CON1;
    const u32 saved_con6   = P11_LPCTM0->CON6;

    s40_hal_gpio_configure(pin, S40_GPIO_HIGHZ);
    SFR(P11_PORT->PB_SEL, ch, 1, 1);
    SFR(P11_PORT->PB_DIR, ch, 1, 1);
    SFR(P11_PORT->PB_DIE, ch, 1, 0);
    SFR(P11_PORT->PB_PU0, ch, 1, 0);
    SFR(P11_PORT->PB_PU1, ch, 1, 0);
    SFR(P11_PORT->PB_PD0, ch, 1, 0);
    SFR(P11_PORT->PB_PD1, ch, 1, 0);

    SFR(P11_LPCTM0->CON0, 1, 1, 0); /* Keep LPCTMU IRQ disabled during polled probe */
    SFR(P11_LPCTM0->CON0, 0, 1, 1); /* Master enable required before SW analog/GPCNT readout */
    SFR(P11_LPCTM0->ANA1, 3, 1, 1); /* SW analog control */
    SFR(P11_LPCTM0->ANA1, 4, 1, 1); /* Analog bias enable */
    SFR(P11_LPCTM0->ANA0, 0, 1, 1); /* Analog module enable */
    SFR(P11_LPCTM0->ANA0, 5, 3, 4); /* Mid HV delta */
    SFR(P11_LPCTM0->ANA0, 1, 3, 3); /* Mid charge current */
    SFR(P11_LPCTM0->CON6, ch * 4u, 3, 3);
    SFR(P11_LPCTM0->CON1, 0, 5, ch + 1u);

    /* Allow LPCTMU analog bias and relaxation oscillator to settle before gating */
    udelay(60u);

    JL_GPCNT0->CON = BIT(30);
    SFR(P11_SYSTEM->P11_SYS_CON0, 2, 1, 0);
    SFR(P11_PORT->OCH_CON0, 8, 4, 9);   /* P11 output ch2 -> lpctmu_test */
    SFR(JL_GPCNT0->CON, 1, 5, 17);      /* Sub clock -> p11_dbg_out */
    SFR(JL_GPCNT0->CON, 16, 4, 8);      /* 32 * 2^8 = 8192 cycles of 24 MHz (~341 us) */
    SFR(JL_GPCNT0->CON, 8, 5, 15);      /* Main clock -> std24m */
    JL_GPCNT0->CON |= BIT(30) | BIT(0);

    uint32_t guard = S40_BR50_LPCTMU_GPCNT_GUARD;
    while (((JL_GPCNT0->CON & BIT(31)) == 0u) && (--guard > 0u)) {
        __asm__ volatile("nop");
    }
    const bool ok = (guard > 0u);
    const u32 gpcnt_num = JL_GPCNT0->NUM;
    JL_GPCNT0->CON &= ~BIT(0);

    /* Restore LPCTMU analog & P11 port ownership immediately */
    P11_LPCTM0->CON1         = saved_con1;
    P11_LPCTM0->CON6         = saved_con6;
    P11_LPCTM0->ANA0         = saved_ana0;
    P11_LPCTM0->ANA1         = saved_ana1;
    P11_LPCTM0->CON0         = saved_con0;
    P11_PORT->OCH_CON0       = saved_och;
    P11_SYSTEM->P11_SYS_CON0 = saved_sys0;
    P11_PORT->PB_PD1         = saved_pb_pd1;
    P11_PORT->PB_PD0         = saved_pb_pd0;
    P11_PORT->PB_PU1         = saved_pb_pu1;
    P11_PORT->PB_PU0         = saved_pb_pu0;
    P11_PORT->PB_DIE         = saved_pb_die;
    P11_PORT->PB_DIR         = saved_pb_dir;
    P11_PORT->PB_SEL         = saved_pb_sel;

    if (!ok) {
        return false;
    }
    const uint32_t khz = (uint32_t)(((uint64_t)24000u * (uint64_t)gpcnt_num) / 8192u);
    *out_khz = (khz > 0xFFFFu) ? 0xFFFFu : (uint16_t)khz;
    return true;
}

static void s40_br50_hw1_log_line(const char *msg)
{
    if (msg != NULL) {
        s40_log("%s", msg);
    }
}

static const s40_hw1_platform_ops_t k_br50_hw1_ops = {
    .read_power_snap = s40_br50_hw1_read_power_snap,
    .read_lpctmu_khz = s40_br50_hw1_read_lpctmu_khz,
    .log_line        = s40_br50_hw1_log_line,
};

void s40_br50_hw1_register_ops(void)
{
    s40_hw1_probe_register_ops(&k_br50_hw1_ops);
}

bool s40_hal_touch_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    return s40_br50_hw1_read_lpctmu_khz(ch, out_khz);
}

/* Direct crystal-clocked (STD12M, 2000 Hz, PRD=6000) JL_TIMER0/1 hardware PWM:
 * immune to 24..192 MHz CPU/LSB governor changes, zero gptimer.c.o bloat (~3.6 KB ROM
 * + 240 B BSS saved), glitch-free live PWM duty updates, and strict High-Z OFF. */
#define S40_LED_PWM_PRD          6000u   /* 12 MHz STD12M / 2000 Hz = 6000 ticks */
#define S40_LED_TIMER_CON_PCLR   (1u << 14)
#define S40_LED_TIMER_CON_STD12M (5u << 10)
#define S40_LED_TIMER_CON_PWM_EN (1u << 8)
#define S40_LED_TIMER_CON_RUN    (1u << 0)

typedef struct {
    JL_TIMER_TypeDef *reg;
    enum OUTPUT_CH_SIGNAL och_sig;
    enum gpio_port    port;
    u16               pin_mask;
    uint8_t           hal_pin;
    bool              pwm_active;
    uint16_t          duty;
} s40_br50_led_pwm_ch_t;

static s40_br50_led_pwm_ch_t g_led_pwm_red = {
    .reg = JL_TIMER0, .och_sig = OUTPUT_CH_SIGNAL_TIMER0_PWM,
    .port = PORTC, .pin_mask = BIT(3), .hal_pin = S40_BR50_PIN_LED_RED_PC03,
    .pwm_active = false, .duty = 0u
};
static s40_br50_led_pwm_ch_t g_led_pwm_white = {
    .reg = JL_TIMER1, .och_sig = OUTPUT_CH_SIGNAL_TIMER1_PWM,
    .port = PORTB, .pin_mask = BIT(4), .hal_pin = S40_BR50_PIN_LED_WHITE_PB04,
    .pwm_active = false, .duty = 0u
};

static void s40_br50_led_stop_pwm(s40_br50_led_pwm_ch_t *ch)
{
    if (!ch->pwm_active) {
        return;
    }
    ch->reg->CON &= ~S40_LED_TIMER_CON_PWM_EN;
    ch->reg->CON  = S40_LED_TIMER_CON_PCLR;
    ch->reg->CNT  = 0u;
    ch->reg->PRD  = 0u;
    ch->reg->PWM  = 0u;
    (void)gpio_och_disable_output_signal(ch->hal_pin, ch->och_sig);
    ch->pwm_active = false;
}

static void s40_br50_led_apply_ch(s40_br50_led_pwm_ch_t *ch, uint16_t q10k)
{
    if (q10k > S40_HAL_LED_PWM_MAX) {
        q10k = S40_HAL_LED_PWM_MAX;
    }
    if (q10k == 0u) {
        s40_br50_led_stop_pwm(ch);
        ch->duty = 0u;
        s40_hal_gpio_configure(ch->hal_pin, S40_GPIO_HIGHZ);
        return;
    }
    if (q10k >= S40_HAL_LED_PWM_MAX) {
        s40_br50_led_stop_pwm(ch);
        ch->duty = S40_HAL_LED_PWM_MAX;
        s40_hal_gpio_configure(ch->hal_pin, S40_GPIO_OUT_HIGH_2MA4);
        return;
    }
    const u32 pwm_ticks = ((u32)S40_LED_PWM_PRD * (u32)q10k + 5000u) / 10000u;
    if (pwm_ticks == 0u) {
        s40_br50_led_stop_pwm(ch);
        ch->duty = 0u;
        s40_hal_gpio_configure(ch->hal_pin, S40_GPIO_HIGHZ);
        return;
    }
    if (!ch->pwm_active) {
        ch->reg->CON = S40_LED_TIMER_CON_PCLR;
        ch->reg->CNT = 0u;
        ch->reg->PRD = S40_LED_PWM_PRD;
        ch->reg->PWM = pwm_ticks;
        ch->reg->CON = S40_LED_TIMER_CON_STD12M | S40_LED_TIMER_CON_PWM_EN;
        (void)gpio_och_sel_output_signal(ch->hal_pin, ch->och_sig);
        gpio_set_mode(ch->port, ch->pin_mask, PORT_OUTPUT_LOW);
        gpio_set_drive_strength(ch->port, ch->pin_mask, PORT_DRIVE_STRENGT_2p4mA);
        ch->reg->CNT = 0u;
        ch->reg->CON = S40_LED_TIMER_CON_PCLR | S40_LED_TIMER_CON_STD12M |
                       S40_LED_TIMER_CON_PWM_EN | S40_LED_TIMER_CON_RUN;
        ch->pwm_active = true;
        ch->duty       = q10k;
        return;
    }
    if (ch->duty != q10k) {
        ch->reg->PWM = pwm_ticks;
        ch->duty     = q10k;
    }
}

void s40_hal_led_set_pwm(uint16_t red_q10k, uint16_t white_q10k)
{
    /* Turn OFF channels first so Red+White never briefly overlap into pink. */
    if (red_q10k == 0u)   { s40_br50_led_apply_ch(&g_led_pwm_red, 0u); }
    if (white_q10k == 0u) { s40_br50_led_apply_ch(&g_led_pwm_white, 0u); }
    if (red_q10k != 0u)   { s40_br50_led_apply_ch(&g_led_pwm_red, red_q10k); }
    if (white_q10k != 0u) { s40_br50_led_apply_ch(&g_led_pwm_white, white_q10k); }
}

void s40_hal_led_set_raw(bool red_on, bool white_on)
{
    s40_hal_led_set_pwm(red_on ? S40_HAL_LED_PWM_MAX : 0u,
                        white_on ? S40_HAL_LED_PWM_MAX : 0u);
}
