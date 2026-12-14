#ifndef PHON_HAL_PM_H
#define PHON_HAL_PM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t phon_hal_uptime_ms(void);
void phon_hal_delay_us(uint32_t us);
void phon_hal_delay_ms(uint32_t ms);
void phon_hal_wdt_arm_hw_reset_8s(void);
void phon_hal_wdt_kick(void);
bool phon_hal_pm_is_vbus_present(void);
int phon_hal_pm_init_rails_and_charger(uint8_t dcdc_mode, uint16_t max_ma, uint8_t full_v_enum);
void phon_hal_pm_reboot_system(void);
void phon_hal_pm_reboot_maskrom_dfu(void);
int phon_hal_p11_stage_wom_watch(uint8_t wom_thr_mg, int detected_int_pin);
void phon_hal_pm_enter_smart_soff(void);
void phon_hal_pm_enter_hard_poweroff(uint8_t hold_pin, uint8_t imu_pwr_pin);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_PM_H */
