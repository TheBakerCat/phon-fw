/*
 * JL701N (br28) Platform Skeleton: SFC NOR Flash & Crypto HAL Stubs.
 */

#include "phon/hal/flash.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/types.h"
#include "phon/platform/br28_memmap.h"
#include "phon/util/crypto.h"

#include <string.h>

static bool g_br28_ota_locked;

uint32_t phon_hal_flash_active_bank_base(void)
{
    return PHON_FLASH_BANK1_BASE;
}

int phon_hal_flash_read(uint32_t addr, uint8_t *out, size_t len)
{
    (void)addr;
    if (out == NULL) {
        return PHON_ERR_ARG;
    }
    if (len > 0u) {
        memset(out, 0xFF, len);
    }
    return PHON_ERR_NOSUP;
}

int phon_hal_flash_erase_4k(uint32_t sector_addr)
{
    (void)sector_addr;
    return PHON_ERR_NOSUP;
}

int phon_hal_flash_write(uint32_t addr, const uint8_t *data, size_t len)
{
    (void)addr;
    (void)data;
    (void)len;
    return PHON_ERR_NOSUP;
}

int phon_hal_flash_zero_xip_safe_32b(uint32_t addr)
{
    (void)addr;
    return PHON_ERR_NOSUP;
}

void phon_hal_ota_job_init(void)
{
    g_br28_ota_locked = false;
}

bool phon_hal_ota_job_lock(void)
{
    if (g_br28_ota_locked) {
        return false;
    }
    g_br28_ota_locked = true;
    return true;
}

void phon_hal_ota_job_unlock(void)
{
    g_br28_ota_locked = false;
}

void phon_hal_proto_lock(void) {}
void phon_hal_proto_unlock(void) {}

const uint8_t *phon_hal_maskrom_ptr(size_t *out_size)
{
    if (out_size != NULL) {
        *out_size = PHON_BR28_MASK_MEM_SIZE;
    }
    return (const uint8_t *)(uintptr_t)PHON_BR28_MASK_MEM_BEGIN;
}

int phon_hal_ecdsa_p256_verify(const uint8_t pubkey64[64],
                              const uint8_t hash32[32],
                              const uint8_t sig64[64])
{
    if (pubkey64 == NULL || hash32 == NULL || sig64 == NULL) {
        return PHON_ERR_ARG;
    }
    return phon_p256_ecdsa_verify(pubkey64, hash32, sig64) ? PHON_OK : PHON_ERR_SIG;
}
