/*
 * JL7083F6 (br50) PMU, DCDC, Safe <=20 mA Charger Guard, P11 HW WDT & MaskROM DFU HAL
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s40/hal/types.h"
#include "s40/hal/gpio.h"
#include "s40/hal/pm.h"

#include "app_config.h"
#include "anc_backend.h"
#include "a2dp_player.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "asm/charge.h"

#define S40_P11_WDT_CON0_ADDR         0x00F2A800u
#define S40_P11_WDT_INT_MODE_BIT      (1u << 6)
#define S40_UPGRADE_USB_MASKROM_KEY   2u
#define S40_CHARGER_MAX_SAFE_MA       20u
#define S40_CHARGER_MAX_FULL_V_ENUM   8u /* CHARGE_FULL_V_4199 (<= 4.20 V) */
#define S40_BR50_PIN_POWER_HOLD_PC03  35u
#define S40_BR50_PIN_EXT_WAKEUP_PC04  36u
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

/* Earliest board_power_init() GPIO hook: latch PC03 HIGH before power_init() */
int gpio_config_init(void)
{
    s40_hal_gpio_configure(S40_BR50_PIN_POWER_HOLD_PC03, S40_GPIO_OUT_HIGH);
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

int s40_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum)
{
    /* CRITICAL HARDWARE SAFETY INVARIANT: S40 has no DCDC09 buck (must be 6), <= 20 mA / 4.20 V */
    if (dcdc_mode != 6u || max_ma > S40_CHARGER_MAX_SAFE_MA || full_v_enum > S40_CHARGER_MAX_FULL_V_ENUM) {
        return S40_ERR_ARG;
    }

    /* External charger IC handles LiPo charging; set dual-buck DCDC18+DCDC12 mode 6 */
    power_set_dcdc_type((enum POWER_DCDC_TYPE)dcdc_mode);
    return S40_OK;
}

void s40_hal_pm_reboot_system(void)
{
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

void s40_hal_pm_enter_smart_soff(void)
{
    s40_br50_anc_shutdown();
    s40_br50_usb_shutdown();
    s40_br50_p11_set_sf_keep(true);
    (void)power_control(PCONTROL_SF_VDDIO_KEEP, VDDIO_KEEP_TYPE_PG);
    (void)power_control(PCONTROL_SF_KEEP_LRC, 1u);
    (void)power_control(PCONTROL_SF_KEEP_NVDD, 1u);
    (void)power_control(PCONTROL_SF_KEEP_PVDD, 1u);
    gpio_config_soft_poweroff();
    power_set_soft_poweroff();
}

void s40_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin)
{
    s40_hal_bt_prepare_poweroff();
    const int rc = s40_br50_audio_shutdown();
    s40_log("[S40:DAC_OFF rc=%d]\n", rc);
    s40_br50_usb_shutdown();
    s40_br50_p11_set_sf_keep(false);
    s40_hal_gpio_configure(imu_pwr_pin, S40_GPIO_OUT_LOW);
    s40_hal_gpio_configure(hold_pin, S40_GPIO_OUT_LOW);
    (void)power_control(PCONTROL_SF_KEEP_LRC, 0u);
    (void)power_control(PCONTROL_SF_KEEP_NVDD, 0u);
    gpio_config_soft_poweroff();
    power_set_soft_poweroff();
}
