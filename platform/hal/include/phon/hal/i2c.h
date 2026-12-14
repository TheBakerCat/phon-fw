#ifndef PHON_HAL_I2C_H
#define PHON_HAL_I2C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int phon_hal_i2c_init(uint8_t scl_pin, uint8_t sda_pin);
int phon_hal_i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, size_t len);
int phon_hal_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_I2C_H */
