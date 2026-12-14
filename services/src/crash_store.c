/*
 * Phon S40 Firmware — Append-Only Crash Store (@ 0x1F4000)
 *
 * Persists 128-byte "S40!" exception records (32 slots per 4 KB NOR sector)
 * including CPU registers, RETI/RETS/PSR, active bank, and recent log tail.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/services/crash_store.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/usb_console.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

static bool g_crash_unread_init = false;
static bool g_crash_unread      = false;
static bool g_crash_silent_boot = false;

static bool crash_slot_valid(const phon_crash_record_t *rec)
{
    if (rec->magic != PHON_CRASH_MAGIC || rec->version != PHON_CRASH_RECORD_VERSION) {
        return false;
    }
    const uint8_t *raw = (const uint8_t *)rec;
    return s40_crc16_xmodem(&raw[8], sizeof(*rec) - 8u) == rec->crc16;
}

int s40_crash_record_save_tagged(const uint32_t regs[16], uint32_t reti,
                                 uint32_t rets, uint32_t psr,
                                 uint32_t uptime_ms, const char *tag_log)
{
    phon_crash_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic            = PHON_CRASH_MAGIC;
    rec.version          = PHON_CRASH_RECORD_VERSION;
    rec.active_bank_base = s40_ota_get_active_bank_base();
    rec.uptime_ms        = (uptime_ms != 0u) ? uptime_ms : s40_hal_uptime_ms();
    if (regs != NULL) {
        memcpy(rec.regs, regs, sizeof(rec.regs));
    }
    rec.reti = reti;
    rec.rets = rets;
    rec.psr  = psr;
    if (tag_log != NULL && tag_log[0] != '\0') {
        size_t n = 0u;
        while (tag_log[n] != '\0' && (n + 1u) < sizeof(rec.last_log)) {
            rec.last_log[n] = tag_log[n];
            n++;
        }
        rec.last_log[n] = '\0';
    } else {
        (void)s40_log_peek_tail(rec.last_log, sizeof(rec.last_log));
    }

    const uint8_t *raw = (const uint8_t *)&rec;
    rec.crc16 = s40_crc16_xmodem(&raw[8], sizeof(rec) - 8u);

    uint32_t slot_addr = 0u;
    bool found_free = false;
    for (uint32_t i = 0u; i < PHON_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t candidate = S40_FLASH_CRASH_SECTOR_ADDR +
                             i * (uint32_t)sizeof(phon_crash_record_t);
        uint32_t magic_word = 0u;
        if (s40_hal_flash_read(candidate, (uint8_t *)&magic_word,
                               sizeof(magic_word)) == 0 &&
            magic_word == 0xFFFFFFFFu) {
            slot_addr = candidate;
            found_free = true;
            break;
        }
    }

    if (!found_free) {
        if (s40_hal_flash_erase_4k(S40_FLASH_CRASH_SECTOR_ADDR) != 0) {
            return S40_ERR_IO;
        }
        slot_addr = S40_FLASH_CRASH_SECTOR_ADDR;
    }

    if (s40_hal_flash_write(slot_addr, (const uint8_t *)&rec, sizeof(rec)) != 0) {
        return S40_ERR_IO;
    }
    g_crash_unread_init = true;
    g_crash_unread = true;
    return S40_OK;
}

int s40_crash_record_save(const uint32_t regs[16], uint32_t reti,
                          uint32_t rets, uint32_t psr)
{
    return s40_crash_record_save_tagged(regs, reti, rets, psr, 0u, NULL);
}

uint8_t s40_crash_slot_count(void)
{
    uint8_t count = 0u;
    for (uint32_t i = 0u; i < PHON_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t addr = S40_FLASH_CRASH_SECTOR_ADDR +
                        i * (uint32_t)sizeof(phon_crash_record_t);
        phon_crash_record_t cur;
        if (s40_hal_flash_read(addr, (uint8_t *)&cur, sizeof(cur)) != 0) {
            break;
        }
        if (cur.magic == 0xFFFFFFFFu) {
            break;
        }
        if (crash_slot_valid(&cur)) {
            count++;
        }
    }
    return count;
}

int s40_crash_read_slot(uint8_t valid_index, uint8_t *out_buf, uint32_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return S40_ERR_ARG;
    }
    uint8_t seen = 0u;
    for (uint32_t i = 0u; i < PHON_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t addr = S40_FLASH_CRASH_SECTOR_ADDR +
                        i * (uint32_t)sizeof(phon_crash_record_t);
        phon_crash_record_t cur;
        if (s40_hal_flash_read(addr, (uint8_t *)&cur, sizeof(cur)) != 0) {
            break;
        }
        if (cur.magic == 0xFFFFFFFFu) {
            break;
        }
        if (crash_slot_valid(&cur)) {
            if (seen == valid_index) {
                uint32_t copy_len = (max_len < (uint32_t)sizeof(cur))
                                        ? max_len
                                        : (uint32_t)sizeof(cur);
                memcpy(out_buf, &cur, copy_len);
                return (int)copy_len;
            }
            seen++;
        }
    }
    return 0;
}

int s40_crash_read_all(uint8_t *out_buf, uint32_t max_len,
                       uint32_t offset_bytes, uint32_t *out_total_bytes)
{
    const uint32_t rec_sz = (uint32_t)sizeof(phon_crash_record_t);
    uint32_t total = 0u;
    uint32_t written = 0u;

    for (uint32_t i = 0u; i < PHON_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t addr = S40_FLASH_CRASH_SECTOR_ADDR + i * rec_sz;
        phon_crash_record_t cur;
        if (s40_hal_flash_read(addr, (uint8_t *)&cur, sizeof(cur)) != 0) {
            break;
        }
        if (cur.magic == 0xFFFFFFFFu) {
            break;
        }
        if (!crash_slot_valid(&cur)) {
            continue;
        }
        const uint32_t rec_start = total;
        const uint32_t rec_end = total + rec_sz;
        total = rec_end;

        if (out_buf == NULL || max_len == 0u || written >= max_len) {
            continue;
        }
        const uint32_t req_start = offset_bytes + written;
        if (req_start >= rec_start && req_start < rec_end) {
            const uint32_t in_off = req_start - rec_start;
            uint32_t take = rec_sz - in_off;
            if (take > (max_len - written)) {
                take = max_len - written;
            }
            memcpy(&out_buf[written], ((const uint8_t *)&cur) + in_off, take);
            written += take;
        }
    }

    if (out_total_bytes != NULL) {
        *out_total_bytes = total;
    }
    return (int)written;
}

int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return S40_ERR_ARG;
    }

    phon_crash_record_t last_valid;
    bool have_valid = false;

    for (uint32_t i = 0u; i < PHON_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t addr = S40_FLASH_CRASH_SECTOR_ADDR +
                        i * (uint32_t)sizeof(phon_crash_record_t);
        phon_crash_record_t cur;
        if (s40_hal_flash_read(addr, (uint8_t *)&cur, sizeof(cur)) != 0) {
            break;
        }
        if (cur.magic == 0xFFFFFFFFu) {
            break;
        }
        if (crash_slot_valid(&cur)) {
            last_valid = cur;
            have_valid = true;
        }
    }

    if (!have_valid) {
        return 0;
    }

    uint32_t copy_len = (max_len < (uint32_t)sizeof(last_valid))
                            ? max_len
                            : (uint32_t)sizeof(last_valid);
    memcpy(out_buf, &last_valid, copy_len);
    return (int)copy_len;
}

void s40_crash_clear(void)
{
    (void)s40_hal_flash_erase_4k(S40_FLASH_CRASH_SECTOR_ADDR);
    g_crash_unread_init = true;
    g_crash_unread = false;
}

bool s40_crash_has_unread(void)
{
    if (!g_crash_unread_init) {
        g_crash_unread_init = true;
        g_crash_unread = (s40_crash_slot_count() > 0u);
    }
    return g_crash_unread;
}

void s40_crash_mark_read(void)
{
    g_crash_unread_init = true;
    g_crash_unread = false;
}

void s40_crash_set_silent_boot(bool silent)
{
    g_crash_silent_boot = silent;
}

bool s40_crash_is_silent_boot(void)
{
    return g_crash_silent_boot;
}
