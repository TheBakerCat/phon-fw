#ifndef S40_HAL_ADC_H
#define S40_HAL_ADC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void s40_hal_adc_enable_pin(uint8_t pin);
uint16_t s40_hal_adc_read_adkey_raw(bool fresh);
uint16_t s40_hal_adc_read_vbat_raw(void);
uint16_t s40_hal_adc_read_vbg_raw(void);
uint16_t s40_hal_adc_read_hpvdd_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_ADC_H */
