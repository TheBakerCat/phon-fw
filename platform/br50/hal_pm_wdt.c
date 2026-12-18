/*
 * JL7083F6 (br50) PMU, DCDC, Safe <=20 mA Charger Guard, P11 HW WDT & MaskROM DFU HAL
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "phon/board/descriptor.h"
#include "phon/bsp/led_probe.h"
#include "phon/hal/types.h"
#include "phon/hal/gpio.h"
#include "phon/hal/led.h"
#include "phon/hal/os.h"
#include "phon/hal/pm.h"

#include "app_config.h"
#if PHON_ENABLE_ANC
#include "anc_backend.h"
#endif
#if PHON_ENABLE_BT
#include "a2dp_player.h"
#endif
#include "system/includes.h"
#include "clock.h"
#include "clock_manager.h"
#include "asm/gptimer_hw.h"
#include "asm/gpio_hw.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "power/power_wakeup.h"
#include "asm/charge.h"

#define PHON_P11_WDT_CON0_ADDR         0x00F2A800u
#define PHON_P11_WDT_INT_MODE_BIT      (1u << 6)
#define PHON_UPGRADE_USB_MASKROM_KEY   2u

static JL_PORT_TypeDef *phon_pm_port_reg(uint8_t pin)
{
    switch (pin / 16u) {
    case 0u: return JL_PORTA;
    case 1u: return JL_PORTB;
    case 2u: return JL_PORTC;
    case 3u: return JL_PORTD;
    default: return NULL;
    }
}

static enum gpio_port phon_pm_gpio_port_enum(uint8_t pin)
{
    switch (pin / 16u) {
    case 0u: return PORTA;
    case 1u: return PORTB;
    case 2u: return PORTC;
    case 3u: return PORTD;
    default: return PORTA;
    }
}

extern void phon_br50_sys_cfg_anchor(void);
extern void phon_br50_p11_set_sf_keep(bool keep_p11_alive);
extern int  phon_br50_p11_stage_wom(uint8_t wom_thr_mg, int detected_int_pin);
extern bool phon_br50_usb_is_host_online(void);
extern void phon_br50_usb_shutdown(void);
extern int phon_br50_audio_shutdown(void);
extern void phon_log(const char *fmt, ...);
extern void gpio_config_soft_poweroff(void);

extern unsigned long jiffies_msec(void);
extern void udelay(u32 us);
extern void mdelay(u32 ms);
extern void ram_protect_close(void) __attribute__((weak));
extern void nvram_set_boot_state(u32 state);

/* Earliest board_power_init() GPIO hook: keep both LEDs & mic pins strictly dark/High-Z */
int gpio_config_init(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_hal_gpio_configure(bd->pin_led_red, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_led_white, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_adc0_ff_p, PHON_GPIO_HIGHZ);
    phon_hal_gpio_configure(bd->pin_adc0_ff_n, PHON_GPIO_HIGHZ);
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

uint32_t phon_hal_uptime_ms(void)
{
    return (uint32_t)jiffies_msec();
}

void phon_hal_delay_us(uint32_t us)
{
    udelay(us);
}

void phon_hal_delay_ms(uint32_t ms)
{
    if (os_task_get_handle("app_core") != NULL && ms >= 10u) {
        os_time_dly((int)(ms / 10u));
    } else {
        mdelay(ms);
    }
}

void phon_hal_wdt_arm_hw_reset_8s(void)
{
    phon_br50_sys_cfg_anchor();
    /* wdt_init(WDT_8S) unlocks wdt_key_patch() and clears INT_MODE bit 6 -> HW reset */
    wdt_init(WDT_8S);
    wdt_enable();
    wdt_clear();
}

void phon_hal_wdt_kick(void)
{
    wdt_clear();
}

bool phon_hal_pm_is_vbus_present(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (phon_br50_usb_is_host_online() || phon_hal_gpio_read(bd->pin_ext_wakeup)) {
        return true;
    }
    return (LVCMP_DET_GET() != 0) || (LDO5V_DET_GET() != 0);
}

static void phon_p33_wake_cb(P33_IO_WKUP_EDGE edge)
{
    (void)edge;
}

static bool g_p33_wkup_inited;

void phon_br50_arm_soff_wakeups(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t adkey_pin = bd->pin_adkey;
    const uint8_t wake_pin  = bd->pin_ext_wakeup;
    JL_PORT_TypeDef *adkey_port = phon_pm_port_reg(adkey_pin);
    JL_PORT_TypeDef *wake_port  = phon_pm_port_reg(wake_pin);
    const u32 adkey_bit = BIT(adkey_pin % 16u);
    const u32 wake_bit  = BIT(wake_pin % 16u);

    /* Restore digital input buffers + pull resistors on ADKEY and external wake pin */
    if (adkey_port != NULL) {
        adkey_port->DIR  |= adkey_bit;
        adkey_port->PD0  &= ~adkey_bit;
        adkey_port->PD1  &= ~adkey_bit;
        adkey_port->PU1  &= ~adkey_bit;
        adkey_port->PU0  |= adkey_bit;
        adkey_port->DIE  |= adkey_bit;
        adkey_port->DIEH |= adkey_bit;
    }
    if (wake_port != NULL) {
        wake_port->DIR  |= wake_bit;
        wake_port->PU0  &= ~wake_bit;
        wake_port->PU1  &= ~wake_bit;
        wake_port->PD1  &= ~wake_bit;
        wake_port->PD0  |= wake_bit;
        wake_port->DIE  |= wake_bit;
        wake_port->DIEH |= wake_bit;
    }
    udelay(20u);

    if (!g_p33_wkup_inited) {
        g_p33_wkup_inited = true;
        static struct _p33_io_wakeup_config adkey_wk = {
            .pullup_down_mode = PORT_INPUT_PULLUP_10K,
            .filter           = PORT_FLT_4ms, /* BR50 P33 max HW filter (0x040760de); >4ms asserts p33_io_edge.c:206 */
            .edge             = FALLING_EDGE,
            .callback         = phon_p33_wake_cb,
        };
        static struct _p33_io_wakeup_config ext_wk = {
            .pullup_down_mode = PORT_INPUT_PULLDOWN_10K,
            .filter           = PORT_FLT_4ms, /* Must match shared pwk_hdl filter (p33_io_edge.c:183) */
            .edge             = RISING_EDGE,
            .callback         = phon_p33_wake_cb,
        };
        adkey_wk.gpio = (u32)adkey_pin;
        ext_wk.gpio   = (u32)wake_pin;
        p33_io_wakeup_port_init(&adkey_wk);
        p33_io_wakeup_port_init(&ext_wk);
    }
    const bool adkey_high = (gpio_read((u32)adkey_pin) != 0);
    const bool wake_low   = (gpio_read((u32)wake_pin) == 0);
    p33_io_wakeup_enable((u32)adkey_pin, adkey_high ? 1 : 0);
    p33_io_wakeup_enable((u32)wake_pin, wake_low ? 1 : 0);
    gpio_longpress_pin0_reset_config((u32)adkey_pin, 0, 8, 1, PORT_KEEP_STATE, 0);
}

int phon_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    /* Board safety invariant check (DCDC mode, <= safety charger mA / full_v) */
    if (dcdc_mode != bd->pmu_dcdc_type ||
        max_ma > bd->charger_safety_max_ma ||
        full_v_enum > bd->charger_safety_full_v_enum) {
        return PHON_ERR_ARG;
    }

    /* External charger IC handles LiPo charging; force dual-buck DCDC18+DCDC12 (mode 6) active */
    power_set_dcdc_type((enum POWER_DCDC_TYPE)dcdc_mode);
    power_set_mode(PWR_DCDC15);
    /* Keep NOR flash on VDDIO standby across pdown (eliminates cold flash tPUW spin on wake) */
    (void)power_control(PCONTROL_FLASH_PG_VDDIO, 1u);

    /* Arm PB01 button + PC04 charger wakeups once (prevents duplicate p33_io_edge.c:416 assert on power-off) */
    phon_br50_arm_soff_wakeups();
    return PHON_OK;
}

extern void phon_proto_kv_flush_now(void) __attribute__((weak));

void phon_hal_pm_reboot_system(void)
{
    if (phon_proto_kv_flush_now != NULL && !cpu_in_irq()) {
        phon_proto_kv_flush_now();
    }
    phon_hal_led_all_off();
#if PHON_APP_DOOM
    phon_br50_usb_shutdown();
    local_irq_disable();
    system_reset(UPDATE_FLAG);
#endif
    cpu_reset();
}

void phon_hal_pm_reboot_maskrom_dfu(void)
{
    local_irq_disable();
    if (ram_protect_close != NULL) {
        ram_protect_close();
    }
    nvram_set_boot_state(PHON_UPGRADE_USB_MASKROM_KEY);
    cpu_reset();
}

int phon_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin)
{
    return phon_br50_p11_stage_wom(wom_thr_mg, detected_int_pin);
}

static void phon_br50_wait_pb01_release(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t adkey_pin = bd->pin_adkey;
    JL_PORT_TypeDef *adkey_port = phon_pm_port_reg(adkey_pin);
    const u32 adkey_bit = BIT(adkey_pin % 16u);
    /* Wait until active-LOW Power button (ADKEY) is stably released (>=120 ms HIGH)
     * so release contact bounce cannot immediately wake soft-poweroff. Keep Red LED
     * solid ON while held so the user clearly sees power-off was accepted. */
    if (adkey_port != NULL) {
        adkey_port->DIR  |= adkey_bit;
        adkey_port->PD0  &= ~adkey_bit;
        adkey_port->PD1  &= ~adkey_bit;
        adkey_port->PU1  &= ~adkey_bit;
        adkey_port->PU0  |= adkey_bit;
        adkey_port->DIE  |= adkey_bit;
        adkey_port->DIEH |= adkey_bit;
    }

    uint32_t high_ms = 0u;
    uint32_t waited_ms = 0u;
    bool led_shown = false;
    while (high_ms < 160u && waited_ms < 6000u) {
        wdt_clear();
        if (gpio_read((u32)adkey_pin) != 0) {
            high_ms += 10u;
        } else {
            high_ms = 0u;
            if (!led_shown) {
                phon_hal_led_set_raw(true, false);
                led_shown = true;
            }
        }
        mdelay(10u);
        waited_ms += 10u;
    }
    phon_hal_led_set_raw(false, false);
    mdelay(10u);
}

void phon_hal_pm_enter_smart_soff(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
#if PHON_ENABLE_ANC
    phon_br50_anc_shutdown();
#endif
    phon_br50_usb_shutdown();
    phon_br50_p11_set_sf_keep(true);
    (void)power_control(PCONTROL_SF_VDDIO_KEEP, VDDIO_KEEP_TYPE_PG);
    (void)power_control(PCONTROL_SF_KEEP_LRC, 1u);
    (void)power_control(PCONTROL_SF_KEEP_NVDD, 1u);
    (void)power_control(PCONTROL_SF_KEEP_PVDD, 1u);
    if (g_p33_wkup_inited) {
        p33_io_wakeup_enable((u32)bd->pin_adkey, 0);
        p33_io_wakeup_enable((u32)bd->pin_ext_wakeup, 0);
    }
    /* power_set_soft_poweroff() calls gpio_config_soft_poweroff() -> phon_br50_arm_soff_wakeups()
     * once right before core shutdown and IRQ disable (prevents double-arming). */
    power_set_soft_poweroff();
}

extern bool phon_br50_p11_is_findmy_wake_armed(void);

void phon_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (g_p33_wkup_inited) {
        p33_io_wakeup_enable((u32)bd->pin_adkey, 0);
        p33_io_wakeup_enable((u32)bd->pin_ext_wakeup, 0);
    }
#if PHON_ENABLE_BT
    phon_hal_bt_prepare_poweroff();
#endif
    const int rc = phon_br50_audio_shutdown();
    phon_log("[PHON:DAC_OFF rc=%d]\n", rc);
    phon_br50_usb_shutdown();
    const bool keep_findmy = phon_br50_p11_is_findmy_wake_armed();
    phon_br50_p11_set_sf_keep(false);
    if (imu_pwr_pin != PHON_PIN_NONE) {
        phon_hal_gpio_configure(imu_pwr_pin, PHON_GPIO_OUT_LOW);
    }
    if (keep_findmy) {
        (void)power_control(PCONTROL_SF_VDDIO_KEEP, VDDIO_KEEP_TYPE_PG);
        (void)power_control(PCONTROL_SF_KEEP_LRC, 1u);
        (void)power_control(PCONTROL_SF_KEEP_NVDD, 1u);
        (void)power_control(PCONTROL_SF_KEEP_PVDD, 1u);
    } else {
        (void)power_control(PCONTROL_SF_KEEP_LRC, 0u);
        (void)power_control(PCONTROL_SF_KEEP_NVDD, 0u);
    }
    phon_br50_wait_pb01_release();
    if (hold_pin != PHON_PIN_NONE) {
        phon_hal_gpio_configure(hold_pin, PHON_GPIO_HIGHZ);
    }
    /* power_set_soft_poweroff() runs gpio_config_soft_poweroff() -> phon_br50_arm_soff_wakeups()
     * once cleanly after release settle and before __power_soff_down(). */
    power_set_soft_poweroff();
}

/* ---------------- HW-1 Silicon Diagnostic Ops (br50) ---------------- */

extern bool phon_br50_usb_is_active(void);
#if PHON_ENABLE_ANC
extern bool phon_br50_anc_dma_is_active(void);
#endif
#if PHON_ENABLE_BT
extern bool phon_br50_bt_sniff_requested(void);
#endif

#define PHON_BR50_PMU_DCDC_REG_ADDR    0x00FD0300u
#define PHON_BR50_M2P_PWR_MODE_ADDR    0x00F21F11u
#define PHON_BR50_DCDC18_CON1_ADDR     0x00F2C384u
#define PHON_BR50_DCDC12_CON1_ADDR     0x00F2C3A4u
#define PHON_BR50_LPCTMU_GPCNT_GUARD   200000u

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

static bool phon_br50_hw1_read_power_snap(phon_hw1_power_snap_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->sys_hz    = (uint32_t)clk_get("sys");
    out->lsb_hz    = (uint32_t)clk_get("lsb");
    out->hsb_sel   = (uint32_t)JL_HSBCLK->HSB_SEL;
    out->hsb_div   = (uint32_t)JL_HSBCLK->HSB_DIV;
    const uint32_t raw_dcdc = *(const volatile uint32_t *)(uintptr_t)PHON_BR50_PMU_DCDC_REG_ADDR;
    const uint32_t m2p_mode = (uint32_t)(*(const volatile uint8_t *)(uintptr_t)PHON_BR50_M2P_PWR_MODE_ADDR);
    const uint32_t d18_en   = ((*(const volatile uint32_t *)(uintptr_t)PHON_BR50_DCDC18_CON1_ADDR) & BIT(1)) ? 1u : 0u;
    const uint32_t d12_en   = ((*(const volatile uint32_t *)(uintptr_t)PHON_BR50_DCDC12_CON1_ADDR) & BIT(1)) ? 1u : 0u;
    out->dcdc_reg  = (raw_dcdc & 0xFFFFu) | ((m2p_mode & 0xFFu) << 16u) | (d18_en << 24u) | (d12_en << 25u);
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    out->dcdc_type = bd->pmu_dcdc_type;
    out->ana_read  = (uint8_t)P33_CON_GET(P3_ANA_READ);
    out->lp_sel    = (uint8_t)TCFG_LOWPOWER_LOWPOWER_SEL;

    if (phon_hal_pm_is_vbus_present())    { out->flags |= PHON_HW1_PWR_FLAG_VBUS; }
    if (phon_hal_gpio_read(bd->pin_ext_wakeup)) { out->flags |= PHON_HW1_PWR_FLAG_PC04; }
    if (phon_br50_usb_is_active())        { out->flags |= PHON_HW1_PWR_FLAG_USB_SIE; }
#if PHON_ENABLE_ANC
    if (phon_br50_anc_dma_is_active())    { out->flags |= PHON_HW1_PWR_FLAG_ANC_DMA; }
#endif
#if PHON_ENABLE_BT
    if (phon_br50_bt_sniff_requested())   { out->flags |= PHON_HW1_PWR_FLAG_SNIFF_REQ; }
#endif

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
static bool phon_br50_hw1_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    if (out_khz == NULL || (ch != 0u && ch != 4u)) {
        return false;
    }
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t pin = (ch == bd->touch_lpctm_ch) ? bd->pin_touch_right : bd->pin_led_white;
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

    phon_hal_gpio_configure(pin, PHON_GPIO_HIGHZ);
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

    uint32_t guard = PHON_BR50_LPCTMU_GPCNT_GUARD;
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

static void phon_br50_hw1_log_line(const char *msg)
{
    if (msg != NULL) {
        phon_log("%s", msg);
    }
}

static const phon_hw1_platform_ops_t k_br50_hw1_ops = {
    .read_power_snap = phon_br50_hw1_read_power_snap,
    .read_lpctmu_khz = phon_br50_hw1_read_lpctmu_khz,
    .log_line        = phon_br50_hw1_log_line,
};

void phon_br50_hw1_register_ops(void)
{
    phon_hw1_probe_register_ops(&k_br50_hw1_ops);
}

bool phon_hal_touch_read_lpctmu_khz(uint8_t ch, uint16_t *out_khz)
{
    return phon_br50_hw1_read_lpctmu_khz(ch, out_khz);
}

/* Direct crystal-clocked (STD12M, 2000 Hz, PRD=6000) JL_TIMER0/1 hardware PWM:
 * immune to 24..192 MHz CPU/LSB governor changes, zero gptimer.c.o bloat (~3.6 KB ROM
 * + 240 B BSS saved), glitch-free live PWM duty updates, and strict High-Z OFF. */
#define PHON_LED_PWM_PRD          6000u   /* 12 MHz STD12M / 2000 Hz = 6000 ticks */
#define PHON_LED_TIMER_CON_PCLR   (1u << 14)
#define PHON_LED_TIMER_CON_STD12M (5u << 10)
#define PHON_LED_TIMER_CON_PWM_EN (1u << 8)
#define PHON_LED_TIMER_CON_RUN    (1u << 0)

typedef struct {
    JL_TIMER_TypeDef *reg;
    enum OUTPUT_CH_SIGNAL och_sig;
    enum gpio_port    port;
    u16               pin_mask;
    uint8_t           hal_pin;
    bool              pwm_active;
    uint16_t          duty;
} phon_br50_led_pwm_ch_t;

static phon_br50_led_pwm_ch_t g_led_pwm_red = {
    .reg = JL_TIMER0, .och_sig = OUTPUT_CH_SIGNAL_TIMER0_PWM,
    .pwm_active = false, .duty = 0u
};
static phon_br50_led_pwm_ch_t g_led_pwm_white = {
    .reg = JL_TIMER1, .och_sig = OUTPUT_CH_SIGNAL_TIMER1_PWM,
    .pwm_active = false, .duty = 0u
};

static void phon_br50_led_sync_pins(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (g_led_pwm_red.pin_mask == 0u && bd->pin_led_red != PHON_PIN_NONE) {
        g_led_pwm_red.port     = phon_pm_gpio_port_enum(bd->pin_led_red);
        g_led_pwm_red.pin_mask = (u16)BIT(bd->pin_led_red % 16u);
        g_led_pwm_red.hal_pin  = bd->pin_led_red;
    }
    if (g_led_pwm_white.pin_mask == 0u && bd->pin_led_white != PHON_PIN_NONE) {
        g_led_pwm_white.port     = phon_pm_gpio_port_enum(bd->pin_led_white);
        g_led_pwm_white.pin_mask = (u16)BIT(bd->pin_led_white % 16u);
        g_led_pwm_white.hal_pin  = bd->pin_led_white;
    }
}

static void phon_br50_led_stop_pwm(phon_br50_led_pwm_ch_t *ch)
{
    if (!ch->pwm_active) {
        return;
    }
    ch->reg->CON &= ~PHON_LED_TIMER_CON_PWM_EN;
    ch->reg->CON  = PHON_LED_TIMER_CON_PCLR;
    ch->reg->CNT  = 0u;
    ch->reg->PRD  = 0u;
    ch->reg->PWM  = 0u;
    (void)gpio_och_disable_output_signal(ch->hal_pin, ch->och_sig);
    ch->pwm_active = false;
}

static void phon_br50_led_apply_ch(phon_br50_led_pwm_ch_t *ch, uint16_t q10k)
{
    if (ch->pin_mask == 0u) {
        return;
    }
    if (q10k > PHON_HAL_LED_PWM_MAX) {
        q10k = PHON_HAL_LED_PWM_MAX;
    }
    if (q10k == 0u) {
        phon_br50_led_stop_pwm(ch);
        ch->duty = 0u;
        phon_hal_gpio_configure(ch->hal_pin, PHON_GPIO_HIGHZ);
        return;
    }
    if (q10k >= PHON_HAL_LED_PWM_MAX) {
        phon_br50_led_stop_pwm(ch);
        ch->duty = PHON_HAL_LED_PWM_MAX;
        phon_hal_gpio_configure(ch->hal_pin, PHON_GPIO_OUT_HIGH);
        return;
    }
    const u32 pwm_ticks = ((u32)PHON_LED_PWM_PRD * (u32)q10k + 5000u) / 10000u;
    if (pwm_ticks == 0u) {
        phon_br50_led_stop_pwm(ch);
        ch->duty = 0u;
        phon_hal_gpio_configure(ch->hal_pin, PHON_GPIO_HIGHZ);
        return;
    }
    if (!ch->pwm_active) {
        ch->reg->CON = PHON_LED_TIMER_CON_PCLR;
        ch->reg->CNT = 0u;
        ch->reg->PRD = PHON_LED_PWM_PRD;
        ch->reg->PWM = pwm_ticks;
        ch->reg->CON = PHON_LED_TIMER_CON_STD12M | PHON_LED_TIMER_CON_PWM_EN;
        /* Configure GPIO output (DIR=0, DIE=1, PU/PD=0, 8 mA) before routing OCH PWM. */
        phon_hal_gpio_configure(ch->hal_pin, PHON_GPIO_OUT_LOW);
        (void)gpio_och_sel_output_signal(ch->hal_pin, ch->och_sig);
        ch->reg->CNT = 0u;
        ch->reg->CON = PHON_LED_TIMER_CON_PCLR | PHON_LED_TIMER_CON_STD12M |
                       PHON_LED_TIMER_CON_PWM_EN | PHON_LED_TIMER_CON_RUN;
        ch->pwm_active = true;
        ch->duty       = q10k;
        return;
    }
    if (ch->duty != q10k) {
        ch->reg->PWM = pwm_ticks;
        ch->duty     = q10k;
    }
}

void phon_hal_led_set_pwm(uint16_t red_q10k, uint16_t white_q10k)
{
    phon_br50_led_sync_pins();
    /* Turn OFF channels first so Red+White never briefly overlap into pink. */
    if (red_q10k == 0u)   { phon_br50_led_apply_ch(&g_led_pwm_red, 0u); }
    if (white_q10k == 0u) { phon_br50_led_apply_ch(&g_led_pwm_white, 0u); }
    if (red_q10k != 0u)   { phon_br50_led_apply_ch(&g_led_pwm_red, red_q10k); }
    if (white_q10k != 0u) { phon_br50_led_apply_ch(&g_led_pwm_white, white_q10k); }
}

void phon_hal_led_set_raw(bool red_on, bool white_on)
{
    phon_hal_led_set_pwm(red_on ? PHON_HAL_LED_PWM_MAX : 0u,
                        white_on ? PHON_HAL_LED_PWM_MAX : 0u);
}

int phon_hal_os_spawn_task(const char *name, phon_hal_task_fn_t fn, void *priv,
                           const phon_hal_task_cfg_t *cfg)
{
    if (name == NULL || fn == NULL) { return PHON_ERR_ARG; }
    if (cfg == NULL) {
        return (task_create(fn, priv, name) == 0) ? PHON_OK : PHON_ERR_IO;
    }
    const u8 prio = (cfg->priority >= PHON_TASK_PRIO_HIGH) ? 3u
                  : (cfg->priority == PHON_TASK_PRIO_NORMAL) ? 2u : 1u;
    const u32 stk = (cfg->stack_words > 0u) ? (u32)cfg->stack_words : 1024u;
    const int qsz = (cfg->queue_depth > 0u) ? (int)cfg->queue_depth : 64;
    int rc;
    if (cfg->core_hint >= 0) {
        rc = os_task_create_affinity_core(fn, priv, prio, stk, qsz, name, (u8)(cfg->core_hint & 1));
    } else {
        rc = os_task_create(fn, priv, prio, stk, qsz, name);
    }
    return (rc == 0) ? PHON_OK : PHON_ERR_IO;
}

void phon_hal_os_sleep_ms(uint32_t ms)
{
    if (ms == 0u) {
        (void)os_time_dly(0);
        return;
    }
    const int ticks = (int)((ms + 9u) / 10u);
    (void)os_time_dly(ticks > 0 ? ticks : 1);
}

void phon_hal_os_yield(void)
{
    (void)os_time_dly(0);
}

uint32_t phon_hal_os_core_id(void)
{
    return (uint32_t)core_num();
}

int phon_hal_pm_set_sys_clk_mhz(uint32_t mhz)
{
    if (mhz < 24u || mhz > 240u) { return PHON_ERR_ARG; }
    const uint32_t hz = mhz * 1000000u;
    clock_alloc("phon_app", hz);
    return (clk_set_api("sys", hz) == 0) ? PHON_OK : PHON_ERR_IO;
}

uint32_t phon_hal_pm_get_sys_clk_mhz(void)
{
    return (uint32_t)(clk_get("sys") / 1000000u);
}

uint32_t phon_hal_mem_free_bytes(void)
{
    return (uint32_t)memory_get_size(P_MEMORY_UNUSED);
}
