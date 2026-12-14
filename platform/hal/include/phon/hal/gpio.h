#ifndef PHON_HAL_GPIO_H
#define PHON_HAL_GPIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/hal/led.h"
#include "phon/hal/touch.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PHON_GPIO_HIGHZ = 0,
    PHON_GPIO_IN_PU10K = 1,
    PHON_GPIO_IN_PD10K = 2,
    PHON_GPIO_OUT_LOW = 3,
    PHON_GPIO_OUT_HIGH = 4,
    PHON_GPIO_OUT_LOW_2MA4 = 5,
    PHON_GPIO_OUT_HIGH_2MA4 = 6
} phon_gpio_mode_t;

void phon_hal_gpio_configure(uint8_t pin, phon_gpio_mode_t mode);
void phon_hal_gpio_write(uint8_t pin, bool high);
bool phon_hal_gpio_read(uint8_t pin);
uint32_t phon_hal_gpio_read_port(uint8_t port_idx);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_GPIO_H */
