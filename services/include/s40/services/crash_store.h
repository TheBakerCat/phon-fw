/*
 * Haylou S40 Clean-Slate Open Firmware — Append-Only Crash Store (@ 0x1F4000)
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_SERVICES_CRASH_STORE_H
#define S40_SERVICES_CRASH_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_CRASH_MAGIC                 0x53343021u /* "S40!" */
#define S40_CRASH_RECORD_VERSION        1u
#define S40_CRASH_SLOTS_PER_SECTOR      32u         /* 4096 / 128 */

typedef struct __attribute__((packed)) {
    uint32_t magic;            /* +0x00: S40_CRASH_MAGIC ("S40!") */
    uint16_t version;          /* +0x04: S40_CRASH_RECORD_VERSION (1) */
    uint16_t crc16;            /* +0x06: crc16_xmodem over bytes [0x08..0x7F] */
    uint32_t active_bank_base; /* +0x08: 0x00001000 or 0x000FB000 */
    uint32_t uptime_ms;        /* +0x0C: milliseconds since boot */
    uint32_t regs[16];         /* +0x10..0x4F: R0..R15 */
    uint32_t reti;             /* +0x50: faulting PC (RETI) */
    uint32_t rets;             /* +0x54: leaf return address (RETS) */
    uint32_t psr;              /* +0x58: processor status / ICFG */
    char     last_log[36];     /* +0x5C..0x7F: recent log tail NUL-terminated */
} s40_crash_record_t;

_Static_assert(sizeof(s40_crash_record_t) == 128u,
               "s40_crash_record_t must be 128 bytes");

int s40_crash_record_save(const uint32_t regs[16], uint32_t reti,
                          uint32_t rets, uint32_t psr);
int s40_crash_record_save_tagged(const uint32_t regs[16], uint32_t reti,
                                 uint32_t rets, uint32_t psr,
                                 uint32_t uptime_ms, const char *tag_log);
int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len);
uint8_t s40_crash_slot_count(void);
int s40_crash_read_slot(uint8_t valid_index, uint8_t *out_buf, uint32_t max_len);
int s40_crash_read_all(uint8_t *out_buf, uint32_t max_len,
                       uint32_t offset_bytes, uint32_t *out_total_bytes);
void s40_crash_clear(void);
bool s40_crash_has_unread(void);
void s40_crash_mark_read(void);
void s40_crash_set_silent_boot(bool silent);
bool s40_crash_is_silent_boot(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_CRASH_STORE_H */
