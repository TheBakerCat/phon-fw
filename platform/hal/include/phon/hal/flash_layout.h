#ifndef PHON_HAL_FLASH_LAYOUT_H
#define PHON_HAL_FLASH_LAYOUT_H

/* Phon S40 2 MiB NOR layout shared by the target HAL and portable OTA. */
#define PHON_FLASH_SIZE_BYTES            0x00200000u
#define PHON_FLASH_SECTOR_SIZE           0x00001000u
#define PHON_CHIP_KEY                    0x3496u

#define PHON_FLASH_BANK1_BASE            0x00001000u
#define PHON_FLASH_BANK1_PAYLOAD_ADDR    0x00001020u
/* 8 KiB (2 x 4 KiB) ping-pong KV store in the unused gap between Bank 1 max & Bank 2 */
#define PHON_FLASH_KV_SECTOR_A_ADDR      0x000F9000u
#define PHON_FLASH_KV_SECTOR_B_ADDR      0x000FA000u
#define PHON_FLASH_BANK2_BASE            0x000FB000u
#define PHON_FLASH_BANK2_PAYLOAD_ADDR    0x000FB020u
#define PHON_FLASH_BANK_HDR_SIZE         0x00000020u
#define PHON_FLASH_BANK_MAX_PAYLOAD      0x000F7000u

#define PHON_FLASH_TENTATIVE_META_ADDR   0x001F3000u
#define PHON_FLASH_CRASH_SECTOR_ADDR     0x001F4000u
#define PHON_FLASH_VM_ADDR               0x001F5000u
#define PHON_FLASH_BTIF_ADDR             0x001FD000u
#define PHON_FLASH_ANCIF_ADDR            0x001FE000u
#define PHON_FLASH_ANCIF1_ADDR           0x001FE100u
#define PHON_FLASH_KEY_MAC_ADDR          0x001FF000u

_Static_assert(PHON_FLASH_BANK1_PAYLOAD_ADDR + PHON_FLASH_BANK_MAX_PAYLOAD <= PHON_FLASH_KV_SECTOR_A_ADDR,
               "Bank 1 payload must stop before KV sector A");
_Static_assert(PHON_FLASH_KV_SECTOR_A_ADDR + PHON_FLASH_SECTOR_SIZE == PHON_FLASH_KV_SECTOR_B_ADDR,
               "KV sector A must immediately precede KV sector B");
_Static_assert(PHON_FLASH_KV_SECTOR_B_ADDR + PHON_FLASH_SECTOR_SIZE == PHON_FLASH_BANK2_BASE,
               "KV sector B must stop before bank 2");
_Static_assert(PHON_FLASH_BANK2_PAYLOAD_ADDR + PHON_FLASH_BANK_MAX_PAYLOAD <= PHON_FLASH_TENTATIVE_META_ADDR,
               "Bank 2 payload must stop before the tentative boot sector");
_Static_assert(PHON_FLASH_TENTATIVE_META_ADDR + PHON_FLASH_SECTOR_SIZE == PHON_FLASH_CRASH_SECTOR_ADDR,
               "Tentative boot sector must precede the crash sector");
_Static_assert(PHON_FLASH_CRASH_SECTOR_ADDR + PHON_FLASH_SECTOR_SIZE == PHON_FLASH_VM_ADDR,
               "Crash sector must stop before factory VM");

#endif /* PHON_HAL_FLASH_LAYOUT_H */
