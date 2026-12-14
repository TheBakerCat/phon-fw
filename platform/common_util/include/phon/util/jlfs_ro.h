#ifndef PHON_UTIL_JLFS_RO_H
#define PHON_UTIL_JLFS_RO_H

/*
 * R1 Open Read-Only JieLi SDFILE / JLFS Directory Parser
 *
 * Pure freestanding C11 (zero heap, zero static BSS, zero SDK headers).
 * Parses 32-byte jl_crypt(0xFFFF)-encrypted SDFILE_FILE_HEAD entries located
 * in NOR flash (app_area / reserved partitions) to resolve p11_code.bin,
 * stream.bin, tone_en, config.dat, cfg_tool.bin, ANCIF, and ANCIF1 with
 * strict CRC16-XMODEM header validation.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_JLFS_HEAD_SIZE      32u
#define PHON_JLFS_NAME_MAX       16u
#define PHON_JLFS_MAX_ENTRIES    64u

typedef struct {
    uint16_t head_crc;
    uint16_t data_crc;
    uint32_t addr;     /* Flash offset relative to bank/base */
    uint32_t len;      /* Payload size in bytes */
    uint8_t  attr;     /* Bit 0x80 = dir/reserved, 0x02 = reg file */
    uint8_t  res;
    uint16_t index;
    char     name[PHON_JLFS_NAME_MAX + 1u];
} phon_jlfs_entry_t;

/* Abstract read-only byte reader (NOR flash, XIP memory, or host buffer). */
typedef int (*phon_jlfs_read_fn)(void *ctx, uint32_t addr, uint8_t *out, size_t len);

/*
 * Applies JieLi's symmetric 16-bit LFSR stream cipher (seed = 0xFFFF for SDFILE
 * directory headers) in-place over `buf[0..len-1]`.
 */
void phon_jlfs_crypt_16(uint8_t *buf, size_t len, uint16_t seed);

/*
 * Computes CRC16-XMODEM (poly 0x1021, init 0x0000) matching JieLi SDFILE
 * head_crc (over bytes [2..31]) and data_crc.
 */
uint16_t phon_jlfs_crc16(const uint8_t *buf, size_t len);

/*
 * Decodes and validates a single 32-byte encrypted SDFILE_FILE_HEAD block.
 * Returns true if CRC16-XMODEM over decrypted bytes [2..31] matches head_crc
 * and the name is non-empty.
 */
bool phon_jlfs_decode_head(const uint8_t enc_head[PHON_JLFS_HEAD_SIZE],
                          phon_jlfs_entry_t *out);

/*
 * Scans a contiguous SDFILE directory table starting at `dir_addr` and finds
 * `target_name` (case-insensitive, ignoring leading '/' or "mnt/sdfile/res/"
 * path prefixes). Returns 0 on match, -1 on arg error, -2 if not found.
 */
int phon_jlfs_find_file(phon_jlfs_read_fn read_fn, void *ctx,
                       uint32_t dir_addr, const char *target_name,
                       phon_jlfs_entry_t *out);

/*
 * Converts between NOR flash offset and XIP CPU address given the active
 * memory-map base (e.g. BR50 XIP base 0x04000000, bank base 0x00001000).
 */
uint32_t phon_jlfs_flash_to_xip(uint32_t flash_addr, uint32_t bank_flash_base,
                               uint32_t xip_base);
uint32_t phon_jlfs_xip_to_flash(uint32_t cpu_addr, uint32_t bank_flash_base,
                               uint32_t xip_base);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_JLFS_RO_H */
