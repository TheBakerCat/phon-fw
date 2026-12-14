#ifndef S40_HAL_FLASH_H
#define S40_HAL_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t s40_hal_flash_active_bank_base(void);
int s40_hal_flash_read(uint32_t addr, uint8_t *out, size_t len);
int s40_hal_flash_erase_4k(uint32_t sector_addr);
int s40_hal_flash_write(uint32_t addr, const uint8_t *data, size_t len);
int s40_hal_flash_zero_xip_safe_32b(uint32_t addr);
void s40_hal_ota_job_init(void);
bool s40_hal_ota_job_lock(void);
void s40_hal_ota_job_unlock(void);
void s40_hal_proto_lock(void);
void s40_hal_proto_unlock(void);
const uint8_t *s40_hal_maskrom_ptr(size_t *out_size);
int s40_hal_ecdsa_p256_verify(const uint8_t pubkey64[64], const uint8_t hash32[32], const uint8_t sig64[64]);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_FLASH_H */
