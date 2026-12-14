#ifndef PHON_HAL_FLASH_H
#define PHON_HAL_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t phon_hal_flash_active_bank_base(void);
int phon_hal_flash_read(uint32_t addr, uint8_t *out, size_t len);
int phon_hal_flash_erase_4k(uint32_t sector_addr);
int phon_hal_flash_write(uint32_t addr, const uint8_t *data, size_t len);
int phon_hal_flash_zero_xip_safe_32b(uint32_t addr);
void phon_hal_ota_job_init(void);
bool phon_hal_ota_job_lock(void);
void phon_hal_ota_job_unlock(void);
void phon_hal_proto_lock(void);
void phon_hal_proto_unlock(void);
const uint8_t *phon_hal_maskrom_ptr(size_t *out_size);
int phon_hal_ecdsa_p256_verify(const uint8_t pubkey64[64], const uint8_t hash32[32], const uint8_t sig64[64]);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_FLASH_H */
