#ifndef PHON_UTIL_CRC32_H
#define PHON_UTIL_CRC32_H

/*
 * Portable IEEE 802.3 CRC-32 (polynomial 0xEDB88320 reflected).
 * Compact bit-wise implementation (~40 B code, 0 B table ROM).
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t phon_crc32_update(uint32_t crc_state, const uint8_t *data, size_t len);
uint32_t phon_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_CRC32_H */
