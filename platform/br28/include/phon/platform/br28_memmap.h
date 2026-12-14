#ifndef PHON_PLATFORM_BR28_MEMMAP_H
#define PHON_PLATFORM_BR28_MEMMAP_H

/*
 * JieLi JL701N (br28) Silicon Memory Map & Peripheral SFR Constants
 *
 * Verified against the read-only JL701N LE Audio SDK (cpu/br28/sdk_ld.c,
 * cpu/br28/maskrom_stubs.ld, interface/driver/cpu/br28/asm/br28.h):
 *   - ISA       : Dual-core 32-bit q32DSP (pi32v2 -mcpu=r3 +fprev1)
 *   - SRAM      : 640 KB physical RAM (0x00100000 .. 0x001A0000)
 *   - XIP Flash : 0x06000120 code origin
 *   - ANC Core  : up to 20 biquad sections per channel (vs 10 on br50)
 *   - Accelerators: JL_EQ (EQ_CORE_V1), JL_FFT (FFT_EXT), JL_SRC, JL_ANC
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Physical SRAM (640 KB: 0x00100000 .. 0x001A0000) */
#define PHON_BR28_SRAM_BASE          0x00100000u
#define PHON_BR28_SRAM_END           0x001A0000u
#define PHON_BR28_SRAM_TOTAL_BYTES   (PHON_BR28_SRAM_END - PHON_BR28_SRAM_BASE)

/* MaskROM & Bootloader reserved top-of-SRAM regions */
#define PHON_BR28_MASK_MEM_BEGIN     0x0019FC00u
#define PHON_BR28_MASK_MEM_SIZE      0x000001A4u
#define PHON_BR28_IRQ_MEM_ADDR       0x0019FE00u
#define PHON_BR28_UPDATA_SIZE        0x00000080u
#define PHON_BR28_UPDATA_BEG         (PHON_BR28_MASK_MEM_BEGIN - PHON_BR28_UPDATA_SIZE)
#define PHON_BR28_RAM0_SIZE          (PHON_BR28_UPDATA_BEG - PHON_BR28_SRAM_BASE)

/* XIP SPI Flash & Optional PSRAM windows */
#define PHON_BR28_XIP_CODE_BASE      0x06000120u
#define PHON_BR28_PSRAM_BASE         0x02000000u

/* High-speed & Low-speed SFR address space */
#define PHON_BR28_HS_SFR_BASE        0x00FE0000u
#define PHON_BR28_LS_SFR_BASE        0x00FD0000u
#define PHON_BR28_MAP_ADR(grp, adr)  ((uint32_t)((64u * (grp) + (adr)) * 4u))

/* High-speed peripheral bases (br28.h) */
#define PHON_BR28_SFC1_BASE          (PHON_BR28_HS_SFR_BASE + PHON_BR28_MAP_ADR(0x01u, 0x00u))
#define PHON_BR28_SFC_BASE           (PHON_BR28_HS_SFR_BASE + PHON_BR28_MAP_ADR(0x02u, 0x00u))
#define PHON_BR28_ANC_BASE           (PHON_BR28_HS_SFR_BASE + PHON_BR28_MAP_ADR(0x04u, 0x00u))
#define PHON_BR28_AUDIO_BASE         (PHON_BR28_HS_SFR_BASE + PHON_BR28_MAP_ADR(0x05u, 0x00u))
#define PHON_BR28_EQ_BASE            (PHON_BR28_HS_SFR_BASE + PHON_BR28_MAP_ADR(0x15u, 0x00u))
#define PHON_BR28_SRC_BASE           (PHON_BR28_HS_SFR_BASE + PHON_BR28_MAP_ADR(0x16u, 0x00u))

/* Low-speed peripheral bases (br28.h) */
#define PHON_BR28_RST_BASE           (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x00u, 0x00u))
#define PHON_BR28_USB_BASE           (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x18u, 0x00u))
#define PHON_BR28_ADC_BASE           (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x31u, 0x00u))
#define PHON_BR28_PORTA_BASE         (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x50u, 0x00u))
#define PHON_BR28_PORTB_BASE         (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x51u, 0x00u))
#define PHON_BR28_PORTC_BASE         (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x52u, 0x00u))
#define PHON_BR28_PORTD_BASE         (PHON_BR28_LS_SFR_BASE + PHON_BR28_MAP_ADR(0x53u, 0x00u))

/* Verified MaskROM jump table entries (cpu/br28/maskrom_stubs.ld) */
#define PHON_BR28_ROM_SFC_DROP_CACHE 0x0001FDCCu
#define PHON_BR28_ROM_CHIP_RESET     0x0001FDF4u
#define PHON_BR28_ROM_USB_SLAVE_MODE 0x0001FE24u
#define PHON_BR28_ROM_BOOT_STATE     0x0001FDF0u

/* Hardware capability constants */
#define PHON_BR28_ANC_MAX_ORDER      20u

_Static_assert(PHON_BR28_SRAM_TOTAL_BYTES == (640u * 1024u),
               "JL701N (br28) physical SRAM span must be 640 KB (0x100000..0x1A0000)");
_Static_assert(PHON_BR28_XIP_CODE_BASE == 0x06000120u,
               "JL701N (br28) XIP code base must match sdk_ld.c (0x6000120)");

#ifdef __cplusplus
}
#endif

#endif /* PHON_PLATFORM_BR28_MEMMAP_H */
