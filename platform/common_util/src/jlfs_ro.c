/*
 * R1 Open Read-Only JieLi SDFILE / JLFS Directory Parser
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/jlfs_ro.h"

#include <string.h>

void phon_jlfs_crypt_16(uint8_t *buf, size_t len, uint16_t seed)
{
    if (buf == NULL) {
        return;
    }
    uint16_t crc = seed;
    for (size_t i = 0u; i < len; ++i) {
        buf[i] ^= (uint8_t)(crc & 0xFFu);
        /* JieLi CRC16-based PRNG step (matches tools/verify_phon_ufw.py jl_crypt) */
        crc = (uint16_t)((crc << 1u) ^ (((crc & 0x8000u) != 0u) ? 0x1021u : 0x0000u));
    }
}

uint16_t phon_jlfs_crc16(const uint8_t *buf, size_t len)
{
    uint16_t crc = 0u;
    if (buf == NULL) {
        return 0u;
    }
    for (size_t i = 0u; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)buf[i] << 8u);
        for (unsigned b = 0u; b < 8u; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1u) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }
    return crc;
}

static uint16_t jlfs_rd16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
}

static uint32_t jlfs_rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) |
           ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}

static char jlfs_upper(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - ('a' - 'A')) : c;
}

static const char *jlfs_basename(const char *path)
{
    const char *base = path;
    for (const char *p = path; *p != '\0'; ++p) {
        if (*p == '/' || *p == '\\') {
            base = p + 1;
        }
    }
    return base;
}

static bool jlfs_name_eq_ci(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (jlfs_upper(*a) != jlfs_upper(*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return (*a == '\0' && *b == '\0');
}

void phon_jlfs_str_to_upper(char *str, size_t len)
{
    if (str == NULL) {
        return;
    }
    for (size_t i = 0u; i < len; ++i) {
        str[i] = jlfs_upper(str[i]);
    }
}

int phon_jlfs_strcase_cmp(const char *str1, const char *str2)
{
    if (str1 == NULL || str2 == NULL) {
        return -1;
    }

    char buf1[PHON_JLFS_NAME_MAX + 1u];
    char buf2[PHON_JLFS_NAME_MAX + 1u];
    size_t n1 = 0u;
    size_t n2 = 0u;

    while (n1 < PHON_JLFS_NAME_MAX && str1[n1] != '\0') {
        buf1[n1] = jlfs_upper(str1[n1]);
        ++n1;
    }
    buf1[n1] = '\0';

    while (n2 < PHON_JLFS_NAME_MAX && str2[n2] != '\0') {
        buf2[n2] = jlfs_upper(str2[n2]);
        ++n2;
    }
    buf2[n2] = '\0';

    const char *s1 = buf1;
    const char *s2 = buf2;
    const char *star_s2 = NULL;
    const char *star_s1 = NULL;

    while (*s1 != '\0') {
        if (*s2 == '*') {
            star_s2 = s2++;
            star_s1 = s1;
        } else if (*s2 == '?' || *s1 == *s2) {
            ++s1;
            ++s2;
        } else if (star_s2 != NULL && *star_s1 != '.') {
            s2 = star_s2 + 1;
            s1 = ++star_s1;
        } else {
            return -1;
        }
    }
    while (*s2 == '*') {
        ++s2;
    }
    return (*s2 == '\0') ? 0 : -1;
}

const char *phon_jlfs_path_next_segment(const char *path, char *out_upper,
                                        size_t out_size)
{
    if (path == NULL) {
        if (out_upper != NULL && out_size > 0u) {
            out_upper[0] = '\0';
        }
        return NULL;
    }
    if (*path == '/') {
        ++path;
    }

    size_t n = 0u;
    const size_t max_copy = (out_size > 0u) ? (out_size - 1u) : 0u;
    while (*path != '\0' && *path != '/') {
        if (out_upper != NULL && n < max_copy) {
            out_upper[n++] = jlfs_upper(*path);
        }
        ++path;
    }
    if (out_upper != NULL && out_size > 0u) {
        out_upper[n] = '\0';
    }
    if (*path == '/') {
        ++path;
    }
    return path;
}

bool phon_jlfs_decode_plain_head(const uint8_t plain_head[PHON_JLFS_HEAD_SIZE],
                                phon_jlfs_entry_t *out)
{
    if (plain_head == NULL || out == NULL) {
        return false;
    }

    const uint16_t stored_crc = jlfs_rd16(plain_head + 0u);
    const uint16_t calc_crc   = phon_jlfs_crc16(plain_head + 2u, PHON_JLFS_HEAD_SIZE - 2u);
    if (stored_crc != calc_crc) {
        return false;
    }
    /* Reject erased 0xFF or empty names */
    if (plain_head[16] == 0x00u || plain_head[16] == 0xFFu) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->head_crc = stored_crc;
    out->data_crc = jlfs_rd16(plain_head + 2u);
    out->addr     = jlfs_rd32(plain_head + 4u);
    out->len      = jlfs_rd32(plain_head + 8u);
    out->attr     = plain_head[12];
    out->res      = plain_head[13];
    out->index    = jlfs_rd16(plain_head + 14u);

    size_t n = 0u;
    while (n < PHON_JLFS_NAME_MAX && plain_head[16u + n] != 0x00u && plain_head[16u + n] != 0xFFu) {
        out->name[n] = (char)plain_head[16u + n];
        ++n;
    }
    out->name[n] = '\0';
    return (n > 0u);
}

bool phon_jlfs_decode_head(const uint8_t enc_head[PHON_JLFS_HEAD_SIZE],
                          phon_jlfs_entry_t *out)
{
    if (enc_head == NULL || out == NULL) {
        return false;
    }
    uint8_t dec[PHON_JLFS_HEAD_SIZE];
    memcpy(dec, enc_head, sizeof(dec));
    phon_jlfs_crypt_16(dec, sizeof(dec), 0xFFFFu);
    return phon_jlfs_decode_plain_head(dec, out);
}

int phon_jlfs_find_file(phon_jlfs_read_fn read_fn, void *ctx,
                       uint32_t dir_addr, const char *target_name,
                       phon_jlfs_entry_t *out)
{
    if (read_fn == NULL || target_name == NULL || target_name[0] == '\0' || out == NULL) {
        return -1;
    }
    const char *needle = jlfs_basename(target_name);
    if (needle[0] == '\0') {
        return -1;
    }

    uint8_t raw[PHON_JLFS_HEAD_SIZE];
    phon_jlfs_entry_t cur;
    for (uint32_t i = 0u; i < PHON_JLFS_MAX_ENTRIES; ++i) {
        const uint32_t off = dir_addr + (i * PHON_JLFS_HEAD_SIZE);
        if (read_fn(ctx, off, raw, sizeof(raw)) != 0) {
            return -1;
        }
        /* Stop cleanly on erased 0xFF / all-zero sentinel */
        bool all_ff = true, all_00 = true;
        for (size_t b = 0u; b < sizeof(raw); ++b) {
            if (raw[b] != 0xFFu) { all_ff = false; }
            if (raw[b] != 0x00u) { all_00 = false; }
        }
        if (all_ff || all_00) {
            break;
        }
        if (!phon_jlfs_decode_head(raw, &cur)) {
            break;
        }
        if (jlfs_name_eq_ci(cur.name, needle)) {
            *out = cur;
            return 0;
        }
    }
    return -2;
}

uint32_t phon_jlfs_flash_to_xip(uint32_t flash_addr, uint32_t bank_flash_base,
                               uint32_t xip_base)
{
    if (flash_addr < bank_flash_base) {
        return 0u;
    }
    return xip_base + (flash_addr - bank_flash_base);
}

uint32_t phon_jlfs_xip_to_flash(uint32_t cpu_addr, uint32_t bank_flash_base,
                               uint32_t xip_base)
{
    if (cpu_addr < xip_base) {
        return 0u;
    }
    return bank_flash_base + (cpu_addr - xip_base);
}
