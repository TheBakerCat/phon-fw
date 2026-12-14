/*
 * Phon S40 Firmware — Tentative Boot Guard & XIP-Safe Rollback
 *
 * Manages 4 KB NOR sector 0x1F3000 1->0 state transitions (0xFF -> 0xFE -> 0x00)
 * with a 15-second confirmation window, and performs XIP-safe rollback via
 * s40_hal_flash_zero_xip_safe_32b (0x00*32 -> jl_crypt(0xFFFF) eh=0xDFFF != 0xAC87).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/services/ota_dualbank.h"
#include "s40/services/usb_console.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#include <stddef.h>
#include <string.h>

/* Only app_core owns the deadline. At expiry it checks the durable flash state. */
static uint32_t g_next_tentative_check_ms;
static volatile uint8_t g_tentative_window_active;

bool s40_tentative_boot_in_window(void)
{
    return g_tentative_window_active != 0u;
}

static int s40_load_tentative_meta(phon_tentative_meta_t *out)
{
    if (s40_hal_flash_read(S40_FLASH_TENTATIVE_META_ADDR,
                           (uint8_t *)out, sizeof(*out)) != 0) {
        return S40_ERR_IO;
    }
    return out->magic == PHON_TENTATIVE_MAGIC &&
           out->header_crc16 == s40_crc16_xmodem((const uint8_t *)out, 10u)
               ? S40_OK : S40_ERR_CRC;
}

static bool s40_read_tentative_meta(phon_tentative_meta_t *out)
{
    return s40_load_tentative_meta(out) == S40_OK;
}

static uint32_t tentative_limit_ms(const phon_tentative_meta_t *meta)
{
    return meta->timeout_ms > 0u ? meta->timeout_ms : PHON_TENTATIVE_TIMEOUT_MS;
}

static int s40_write_tentative_state(uint8_t state)
{
    const uint32_t address = S40_FLASH_TENTATIVE_META_ADDR +
                             (uint32_t)offsetof(phon_tentative_meta_t, state_bits);
    uint8_t written;
    if (s40_hal_flash_write(address, &state, sizeof(state)) != S40_OK ||
        s40_hal_flash_read(address, &written, sizeof(written)) != S40_OK ||
        written != state) {
        return S40_ERR_IO;
    }
    return S40_OK;
}

int s40_tentative_arm_post_ota(uint32_t target_bank_base, uint16_t target_seq)
{
    if (s40_hal_flash_erase_4k(S40_FLASH_TENTATIVE_META_ADDR) != 0) {
        return S40_ERR_IO;
    }

    phon_tentative_meta_t meta;
    memset(&meta, 0xFF, sizeof(meta));
    meta.magic            = PHON_TENTATIVE_MAGIC;
    meta.target_bank_base = target_bank_base;
    meta.target_seq       = target_seq;
    meta.header_crc16     = s40_crc16_xmodem((const uint8_t *)&meta, 10u);
    meta.timeout_ms       = PHON_TENTATIVE_TIMEOUT_MS;
    meta.state_bits       = PHON_TENTATIVE_STATE_ARMED;

    phon_tentative_meta_t written;
    if (s40_hal_flash_write(S40_FLASH_TENTATIVE_META_ADDR,
                            (const uint8_t *)&meta, sizeof(meta)) != S40_OK ||
        !s40_read_tentative_meta(&written) ||
        memcmp(&meta, &written, sizeof(meta)) != 0) {
        return S40_ERR_IO;
    }
    return S40_OK;
}

int s40_tentative_check_ota_allowed(void)
{
    phon_tentative_meta_t meta;
    const int rc = s40_load_tentative_meta(&meta);
    if (rc == S40_ERR_IO) { return rc; }
    if (rc != S40_OK || meta.target_bank_base != s40_ota_get_active_bank_base() ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return S40_OK;
    }
    return S40_ERR_STATE;
}

bool s40_tentative_is_pending(void)
{
    return s40_tentative_check_ota_allowed() == S40_ERR_STATE;
}

int s40_tentative_confirm_running_bank(void)
{
    phon_tentative_meta_t meta;
    const int rc = s40_load_tentative_meta(&meta);
    if (rc != S40_OK) {
        return rc == S40_ERR_IO ? rc : S40_OK;
    }
    if (meta.target_bank_base != s40_ota_get_active_bank_base() ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return S40_OK;
    }
    if (meta.state_bits == PHON_TENTATIVE_STATE_ROLLED_BACK ||
        s40_hal_uptime_ms() >= tentative_limit_ms(&meta)) { return S40_ERR_STATE; }

    if (s40_write_tentative_state(PHON_TENTATIVE_STATE_CONFIRMED) != S40_OK) {
        return S40_ERR_IO;
    }
    g_tentative_window_active = 0u;
    s40_log("[OTA] Running bank 0x%06x confirmed healthy\n",
            (unsigned)meta.target_bank_base);
    return S40_OK;
}

static int s40_ota_invalidate_running_bank(void)
{
    uint32_t active_base  = s40_ota_get_active_bank_base();
    uint32_t passive_base = s40_ota_get_passive_bank_base();

    if (!s40_ota_validate_rollback_bank(passive_base)) {
        return S40_ERR_STATE;
    }

    const uint8_t zeros[S40_FLASH_BANK_HDR_SIZE] = {0};
    uint8_t header[S40_FLASH_BANK_HDR_SIZE];
    if (s40_hal_flash_zero_xip_safe_32b(active_base) != S40_OK ||
        s40_hal_flash_read(active_base, header, sizeof(header)) != S40_OK ||
        memcmp(header, zeros, sizeof(header)) != 0) {
        return S40_ERR_IO;
    }

    phon_tentative_meta_t meta;
    if (s40_read_tentative_meta(&meta) && meta.target_bank_base == active_base) {
        (void)s40_write_tentative_state(PHON_TENTATIVE_STATE_ROLLED_BACK);
    }

    return S40_OK;
}

int s40_ota_force_rollback(void)
{
    int rc = s40_ota_reserve_rollback();
    if (rc != S40_OK) { return rc; }
    rc = s40_ota_invalidate_running_bank();
    if (rc == S40_OK) {
        s40_hal_pm_reboot_system();
    }
    s40_ota_release_bank();
    return rc;
}

int s40_tentative_early_boot_guard(void)
{
    g_next_tentative_check_ms = 0u;
    g_tentative_window_active = 0u;
    phon_tentative_meta_t meta;
    const int rc = s40_load_tentative_meta(&meta);
    if (rc == S40_ERR_IO) {
        g_next_tentative_check_ms = PHON_TENTATIVE_TIMEOUT_MS;
        return rc;
    }
    if (rc != S40_OK || meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return S40_OK;
    }
    if (meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return S40_OK;
    }
    g_next_tentative_check_ms = tentative_limit_ms(&meta);
    if (meta.state_bits == PHON_TENTATIVE_STATE_ARMED) {
        g_tentative_window_active = 1u;
        return s40_write_tentative_state(PHON_TENTATIVE_STATE_BOOTING);
    }
    return s40_ota_force_rollback();
}

int s40_tentative_check_timeout(uint32_t elapsed_boot_ms)
{
    if (g_next_tentative_check_ms == 0u || elapsed_boot_ms < g_next_tentative_check_ms) {
        return S40_OK;
    }
    phon_tentative_meta_t meta;
    const int rc = s40_load_tentative_meta(&meta);
    if (rc == S40_ERR_IO) {
        g_next_tentative_check_ms = elapsed_boot_ms + 1000u;
        return rc;
    }
    if (rc != S40_OK || meta.target_bank_base != s40_ota_get_active_bank_base() ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        g_next_tentative_check_ms = 0u;
        return S40_OK;
    }

    const uint32_t limit_ms = tentative_limit_ms(&meta);
    if (elapsed_boot_ms >= limit_ms) {
        g_next_tentative_check_ms = elapsed_boot_ms + 1000u;
        s40_log("[OTA] Tentative boot %u ms expired -> rolling back\n",
                (unsigned)limit_ms);
        return s40_ota_force_rollback();
    }
    g_next_tentative_check_ms = limit_ms;
    return S40_OK;
}

int s40_tentative_clear_stale_for_bank(uint32_t target_bank_base)
{
    phon_tentative_meta_t meta;
    const int rc = s40_load_tentative_meta(&meta);
    if (rc == S40_ERR_IO) {
        return rc;
    }
    if (rc != S40_OK || meta.target_bank_base != target_bank_base ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return S40_OK;
    }
    return s40_write_tentative_state(PHON_TENTATIVE_STATE_CONFIRMED);
}
