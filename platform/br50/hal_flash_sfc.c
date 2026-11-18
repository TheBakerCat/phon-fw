/*
 * JL7083F6 (br50) 2 MB SFC NOR Flash, XIP-Safe 32B Rollback Zeroing, MaskROM & uECC P-256 HAL
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s40/hal/types.h"
#include "s40/hal/flash.h"

#include "app_config.h"
#include "system/includes.h"
#include "boot.h"
#include "asm/sfc_norflash_api.h"

#define S40_BANK_A_BASE_ADDR       0x00001000u
#define S40_BANK_B_BASE_ADDR       0x000FB000u
#define S40_BANK_MAX_SIZE          0x000F8000u /* 0x0FB000 + 0x0F8000 = 0x1F3000 (leaves tentative + crash free) */
#define S40_WRITABLE_LAST_SECTOR   0x001F4000u /* Highest erasable 4 KB sector; >= 0x1F5000 VM/BTIF/ANCIF/MAC protected */
#define S40_WRITABLE_LAST_BYTE     0x001F4FFFu /* Highest writable byte; >= 0x1F5000 VM/BTIF/ANCIF/MAC protected */
#define S40_NOR_SECTOR_SIZE        4096u
#define S40_NOR_IOCTL_ERASE_4K     200u
#define S40_MASKROM_BASE_ADDR      0x000F0000u
#define S40_MASKROM_SIZE_BYTES     65536u

extern int norflash_origin_read(u8 *buf, u32 offset, u32 len);
extern int norflash_erase(u32 cmd, u32 addr);

/* crypto_toolbox_Osize.a NIST P-256 ECDSA entry points */
extern const void *uECC_secp256r1(void);
extern int uECC_verify(const uint8_t *public_key, const uint8_t *message_hash,
                       unsigned int hash_size, const uint8_t *signature, const void *curve);

uint32_t s40_hal_flash_active_bank_base(void)
{
    const BOOT_INFO *bi = get_boot_info();
    if (bi != NULL && bi->sfc.sfc_base_addr >= S40_BANK_B_BASE_ADDR) {
        return S40_BANK_B_BASE_ADDR;
    }
    return S40_BANK_A_BASE_ADDR;
}

int s40_hal_flash_read(uint32_t addr, uint8_t *out, size_t len)
{
    if (out == NULL && len > 0u) {
        return S40_ERR_ARG;
    }
    if (len == 0u) {
        return S40_OK;
    }
    if (addr >= 0x00200000u || len > (0x00200000u - addr)) {
        return S40_ERR_ARG;
    }
    int rc = norflash_origin_read(out, addr, (u32)len);
    return (rc >= 0) ? S40_OK : S40_ERR_IO;
}

int s40_hal_flash_erase_4k(uint32_t sector_addr)
{
    if ((sector_addr & (S40_NOR_SECTOR_SIZE - 1u)) != 0u ||
        sector_addr > S40_WRITABLE_LAST_SECTOR) {
        return S40_ERR_ARG;
    }
    /* Refuse erasing inside the currently executing XIP bank */
    const uint32_t active = s40_hal_flash_active_bank_base();
    if (sector_addr >= active && sector_addr < (active + S40_BANK_MAX_SIZE)) {
        return S40_ERR_STATE;
    }
    int rc = norflash_erase(S40_NOR_IOCTL_ERASE_4K, sector_addr);
    return (rc == 0) ? S40_OK : S40_ERR_IO;
}

int s40_hal_flash_write(uint32_t addr, const uint8_t *data, size_t len)
{
    if (data == NULL && len > 0u) {
        return S40_ERR_ARG;
    }
    if (len == 0u) {
        return S40_OK;
    }
    if (addr > S40_WRITABLE_LAST_BYTE || (len - 1u) > (S40_WRITABLE_LAST_BYTE - addr)) {
        return S40_ERR_ARG;
    }
    int rc = norflash_write(NULL, (void *)(uintptr_t)data, (u32)len, addr);
    return (rc >= 0) ? S40_OK : S40_ERR_IO;
}

__attribute__((section(".volatile_ram_code"), noinline))
int s40_hal_flash_zero_xip_safe_32b(uint32_t addr)
{
    if (addr > (S40_WRITABLE_LAST_BYTE - 31u)) {
        return S40_ERR_ARG;
    }
    uint8_t zeros[32];
    for (size_t i = 0u; i < sizeof(zeros); i++) {
        zeros[i] = 0x00u;
    }
    int rc = norflash_write(NULL, zeros, 32u, addr);
    return (rc >= 0) ? S40_OK : S40_ERR_IO;
}

const uint8_t *s40_hal_maskrom_ptr(size_t *out_size)
{
    if (out_size != NULL) {
        *out_size = S40_MASKROM_SIZE_BYTES;
    }
    return (const uint8_t *)(uintptr_t)S40_MASKROM_BASE_ADDR;
}

int s40_hal_ecdsa_p256_verify(const uint8_t pubkey64[64], const uint8_t hash32[32],
                              const uint8_t sig64[64])
{
    if (pubkey64 == NULL || hash32 == NULL || sig64 == NULL) {
        return S40_ERR_ARG;
    }
    const void *curve = uECC_secp256r1();
    if (curve == NULL) {
        return S40_ERR_IO;
    }
    const int ok = uECC_verify(pubkey64, hash32, 32u, sig64, curve);
    return (ok == 1) ? S40_OK : S40_ERR_SIG;
}
