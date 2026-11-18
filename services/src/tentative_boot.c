/*
 * Haylou S40 Clean-Slate Open Firmware — Tentative Boot Guard & XIP-Safe Rollback
 *
 * Manages 4 KB NOR sector 0x1F5000 1->0 state transitions (0xFF -> 0xFE -> 0x00)
 * with a 15-second confirmation window, and performs XIP-safe rollback via
 * s40_hal_flash_zero_xip_safe_32b (0x00*32 -> jl_crypt(0xFFFF) eh=0xDFFF != 0xAC87).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/ota_dualbank.h"
#include "s40/services/usb_console.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <stddef.h>
#include <string.h>

static bool s40_read_tentative_meta(s40_tentative_meta_t *out)
{
    if (s40_hal_flash_read(S40_FLASH_TENTATIVE_META_ADDR,
                           (uint8_t *)out, sizeof(*out)) != 0) {
        return false;
    }
    if (out->magic != S40_TENTATIVE_MAGIC) {
        return false;
    }
    return out->header_crc16 == s40_crc16_xmodem((const uint8_t *)out, 10u);
}

int s40_tentative_arm_post_ota(uint32_t target_bank_base, uint16_t target_seq)
{
    if (s40_hal_flash_erase_4k(S40_FLASH_TENTATIVE_META_ADDR) != 0) {
        return S40_ERR_IO;
    }

    s40_tentative_meta_t meta;
    memset(&meta, 0xFF, sizeof(meta));
    meta.magic            = S40_TENTATIVE_MAGIC;
    meta.target_bank_base = target_bank_base;
    meta.target_seq       = target_seq;
    meta.header_crc16     = s40_crc16_xmodem((const uint8_t *)&meta, 10u);
    meta.timeout_ms       = S40_TENTATIVE_TIMEOUT_MS;
    meta.state_bits       = S40_TENTATIVE_STATE_ARMED;

    return (s40_hal_flash_write(S40_FLASH_TENTATIVE_META_ADDR,
                                (const uint8_t *)&meta, sizeof(meta)) == 0)
               ? S40_OK
               : S40_ERR_IO;
}

bool s40_tentative_is_pending(void)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta)) {
        return false;
    }
    if (meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return false;
    }
    return meta.state_bits != S40_TENTATIVE_STATE_CONFIRMED &&
           meta.state_bits != S40_TENTATIVE_STATE_ROLLED_BACK;
}

int s40_tentative_confirm_running_bank(void)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta)) {
        return S40_OK;
    }
    if (meta.target_bank_base != s40_ota_get_active_bank_base() ||
        meta.state_bits == S40_TENTATIVE_STATE_CONFIRMED) {
        return S40_OK;
    }

    uint8_t confirmed_byte = S40_TENTATIVE_STATE_CONFIRMED;
    uint32_t state_addr = S40_FLASH_TENTATIVE_META_ADDR +
                          (uint32_t)offsetof(s40_tentative_meta_t, state_bits);
    if (s40_hal_flash_write(state_addr, &confirmed_byte, 1u) != 0) {
        return S40_ERR_IO;
    }
    s40_log("[OTA] Running bank 0x%06x confirmed healthy\n",
            (unsigned)meta.target_bank_base);
    return S40_OK;
}

int s40_ota_force_rollback(void)
{
    uint32_t active_base  = s40_ota_get_active_bank_base();
    uint32_t passive_base = s40_ota_get_passive_bank_base();

    if (!s40_ota_read_and_validate_h1000(passive_base, NULL)) {
        return S40_ERR_STATE;
    }

    s40_tentative_meta_t meta;
    if (s40_read_tentative_meta(&meta) && meta.target_bank_base == active_base) {
        uint8_t rb_state = S40_TENTATIVE_STATE_ROLLED_BACK;
        uint32_t state_addr = S40_FLASH_TENTATIVE_META_ADDR +
                              (uint32_t)offsetof(s40_tentative_meta_t, state_bits);
        (void)s40_hal_flash_write(state_addr, &rb_state, 1u);
    }

    if (s40_hal_flash_zero_xip_safe_32b(active_base) != 0) {
        return S40_ERR_IO;
    }

    s40_hal_pm_reboot_system();
    return S40_OK;
}

int s40_tentative_early_boot_guard(void)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta) ||
        meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return S40_OK;
    }
    if (meta.state_bits == S40_TENTATIVE_STATE_CONFIRMED ||
        meta.state_bits == S40_TENTATIVE_STATE_ROLLED_BACK) {
        return S40_OK;
    }
    if (meta.state_bits == S40_TENTATIVE_STATE_ARMED) {
        uint8_t booting_state = S40_TENTATIVE_STATE_BOOTING;
        uint32_t state_addr = S40_FLASH_TENTATIVE_META_ADDR +
                              (uint32_t)offsetof(s40_tentative_meta_t, state_bits);
        return (s40_hal_flash_write(state_addr, &booting_state, 1u) == 0)
                   ? S40_OK
                   : S40_ERR_IO;
    }
    return s40_ota_force_rollback();
}

int s40_tentative_check_timeout(uint32_t elapsed_boot_ms)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta) ||
        meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return S40_OK;
    }
    if (meta.state_bits == S40_TENTATIVE_STATE_CONFIRMED ||
        meta.state_bits == S40_TENTATIVE_STATE_ROLLED_BACK) {
        return S40_OK;
    }

    uint32_t limit_ms = (meta.timeout_ms > 0u) ? meta.timeout_ms : S40_TENTATIVE_TIMEOUT_MS;
    if (elapsed_boot_ms >= limit_ms) {
        s40_log("[OTA] Tentative boot %u ms expired -> rolling back\n",
                (unsigned)limit_ms);
        return s40_ota_force_rollback();
    }
    return S40_OK;
}
