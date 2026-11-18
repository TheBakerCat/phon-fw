#ifndef S40_HAL_PM_H
#define S40_HAL_PM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t s40_hal_uptime_ms(void);
void s40_hal_delay_us(uint32_t us);
void s40_hal_delay_ms(uint32_t ms);
void s40_hal_wdt_arm_hw_reset_8s(void);
void s40_hal_wdt_kick(void);
bool s40_hal_pm_is_vbus_present(void);
int s40_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum);
void s40_hal_pm_reboot_system(void);
void s40_hal_pm_reboot_maskrom_dfu(void);
int s40_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin);
void s40_hal_pm_enter_smart_soff(void);
void s40_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_PM_H */
