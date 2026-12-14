#ifndef PHON_UTIL_BITS_H
#define PHON_UTIL_BITS_H

/*
 * Portable pure-C11 bit, endianness, clamping, and ASCII helpers.
 * Zero SDK dependencies; shared across core, boards, sim, br50, and br28.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_ARRAY_SIZE(arr) (sizeof(arr) / sizeof((arr)[0]))

static inline uint32_t phon_u32_min(uint32_t a, uint32_t b)
{
    return (a < b) ? a : b;
}

static inline uint32_t phon_u32_max(uint32_t a, uint32_t b)
{
    return (a > b) ? a : b;
}

static inline uint32_t phon_u32_clamp(uint32_t v, uint32_t lo, uint32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline uint16_t phon_le16_read(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void phon_le16_write(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline uint32_t phon_le32_read(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void phon_le32_write(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline char phon_ascii_tolower(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return (char)(c + ('a' - 'A'));
    }
    return c;
}

static inline bool phon_ascii_ieq(const char *a, const char *b, size_t n)
{
    if (a == NULL || b == NULL) {
        return false;
    }
    for (size_t i = 0u; i < n; ++i) {
        if (phon_ascii_tolower(a[i]) != phon_ascii_tolower(b[i])) {
            return false;
        }
        if (a[i] == '\0') {
            return true;
        }
    }
    return true;
}

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_BITS_H */
