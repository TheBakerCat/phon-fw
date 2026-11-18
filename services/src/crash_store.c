/*
 * Haylou S40 Clean-Slate Open Firmware — Append-Only Crash Store (@ 0x1F4000)
 *
 * Persists 128-byte "S40!" exception records (32 slots per 4 KB NOR sector)
 * including CPU registers, RETI/RETS/PSR, active bank, and recent log tail.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/crash_store.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/usb_console.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <string.h>

int s40_crash_record_save(const uint32_t regs[16], uint32_t reti,
                          uint32_t rets, uint32_t psr)
{
    s40_crash_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic            = S40_CRASH_MAGIC;
    rec.version          = S40_CRASH_RECORD_VERSION;
    rec.active_bank_base = s40_ota_get_active_bank_base();
    rec.uptime_ms        = s40_hal_uptime_ms();
    if (regs != NULL) {
        memcpy(rec.regs, regs, sizeof(rec.regs));
    }
    rec.reti = reti;
    rec.rets = rets;
    rec.psr  = psr;
    (void)s40_log_peek_tail(rec.last_log, sizeof(rec.last_log));

    const uint8_t *raw = (const uint8_t *)&rec;
    rec.crc16 = s40_crc16_xmodem(&raw[8], sizeof(rec) - 8u);

    uint32_t slot_addr = 0u;
    bool found_free = false;
    for (uint32_t i = 0u; i < S40_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t candidate = S40_FLASH_CRASH_SECTOR_ADDR +
                             i * (uint32_t)sizeof(s40_crash_record_t);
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

    return (s40_hal_flash_write(slot_addr, (const uint8_t *)&rec,
                                sizeof(rec)) == 0)
               ? S40_OK
               : S40_ERR_IO;
}

int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return S40_ERR_ARG;
    }

    s40_crash_record_t last_valid;
    bool have_valid = false;

    for (uint32_t i = 0u; i < S40_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t addr = S40_FLASH_CRASH_SECTOR_ADDR +
                        i * (uint32_t)sizeof(s40_crash_record_t);
        s40_crash_record_t cur;
        if (s40_hal_flash_read(addr, (uint8_t *)&cur, sizeof(cur)) != 0) {
            break;
        }
        if (cur.magic == 0xFFFFFFFFu) {
            break;
        }
        if (cur.magic == S40_CRASH_MAGIC && cur.version == S40_CRASH_RECORD_VERSION) {
            const uint8_t *raw = (const uint8_t *)&cur;
            if (s40_crc16_xmodem(&raw[8], sizeof(cur) - 8u) == cur.crc16) {
                last_valid = cur;
                have_valid = true;
            }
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
}
