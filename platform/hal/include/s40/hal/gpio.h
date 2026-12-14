#ifndef S40_HAL_GPIO_H
#define S40_HAL_GPIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s40/hal/led.h"
#include "s40/hal/touch.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S40_GPIO_HIGHZ = 0,
    S40_GPIO_IN_PU10K = 1,
    S40_GPIO_IN_PD10K = 2,
    S40_GPIO_OUT_LOW = 3,
    S40_GPIO_OUT_HIGH = 4,
    S40_GPIO_OUT_LOW_2MA4 = 5,
    S40_GPIO_OUT_HIGH_2MA4 = 6
} s40_gpio_mode_t;

void s40_hal_gpio_configure(uint8_t pin, s40_gpio_mode_t mode);
void s40_hal_gpio_write(uint8_t pin, bool high);
bool s40_hal_gpio_read(uint8_t pin);
uint32_t s40_hal_gpio_read_port(uint8_t port_idx);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_GPIO_H */
