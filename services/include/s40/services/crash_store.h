/*
 * Phon S40 Firmware — Append-Only Crash Store (@ 0x1F4000)
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef S40_SERVICES_CRASH_STORE_H
#define S40_SERVICES_CRASH_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/proto/crash_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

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
