/*
 * Portable IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320).
 */

#include "phon/util/crc32.h"

uint32_t phon_crc32_update(uint32_t crc_state, const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u) {
        return crc_state;
    }
    uint32_t crc = ~crc_state;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            const uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

uint32_t phon_crc32(const uint8_t *data, size_t len)
{
    return phon_crc32_update(0u, data, len);
}
