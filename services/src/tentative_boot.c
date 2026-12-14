/*
 * Phon S40 Firmware — Tentative Boot Guard & XIP-Safe Rollback
 *
 * Manages 4 KB NOR sector 0x1F3000 1->0 state transitions (0xFF -> 0xFE -> 0x00)
 * with a 15-second confirmation window, and performs XIP-safe rollback via
 * phon_hal_flash_zero_xip_safe_32b (0x00*32 -> jl_crypt(0xFFFF) eh=0xDFFF != 0xAC87).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/ota_dualbank.h"
#include "phon/services/usb_console.h"
#include "phon/bsp/board_pins.h"
#include "phon/hal/flash.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <stddef.h>
#include <string.h>

/* Only app_core owns the deadline. At expiry it checks the durable flash state. */
static uint32_t g_next_tentative_check_ms;
static volatile uint8_t g_tentative_window_active;

bool phon_tentative_boot_in_window(void)
{
    return g_tentative_window_active != 0u;
}

static int phon_load_tentative_meta(phon_tentative_meta_t *out)
{
    if (phon_hal_flash_read(PHON_FLASH_TENTATIVE_META_ADDR,
                           (uint8_t *)out, sizeof(*out)) != 0) {
        return PHON_ERR_IO;
    }
    return out->magic == PHON_TENTATIVE_MAGIC &&
           out->header_crc16 == phon_crc16_xmodem((const uint8_t *)out, 10u)
               ? PHON_OK : PHON_ERR_CRC;
}

static bool phon_read_tentative_meta(phon_tentative_meta_t *out)
{
    return phon_load_tentative_meta(out) == PHON_OK;
}

static uint32_t tentative_limit_ms(const phon_tentative_meta_t *meta)
{
    return meta->timeout_ms > 0u ? meta->timeout_ms : PHON_TENTATIVE_TIMEOUT_MS;
}

static int phon_write_tentative_state(uint8_t state)
{
    const uint32_t address = PHON_FLASH_TENTATIVE_META_ADDR +
                             (uint32_t)offsetof(phon_tentative_meta_t, state_bits);
    uint8_t written;
    if (phon_hal_flash_write(address, &state, sizeof(state)) != PHON_OK ||
        phon_hal_flash_read(address, &written, sizeof(written)) != PHON_OK ||
        written != state) {
        return PHON_ERR_IO;
    }
    return PHON_OK;
}

int phon_tentative_arm_post_ota(uint32_t target_bank_base, uint16_t target_seq)
{
    if (phon_hal_flash_erase_4k(PHON_FLASH_TENTATIVE_META_ADDR) != 0) {
        return PHON_ERR_IO;
    }

    phon_tentative_meta_t meta;
    memset(&meta, 0xFF, sizeof(meta));
    meta.magic            = PHON_TENTATIVE_MAGIC;
    meta.target_bank_base = target_bank_base;
    meta.target_seq       = target_seq;
    meta.header_crc16     = phon_crc16_xmodem((const uint8_t *)&meta, 10u);
    meta.timeout_ms       = PHON_TENTATIVE_TIMEOUT_MS;
    meta.state_bits       = PHON_TENTATIVE_STATE_ARMED;

    phon_tentative_meta_t written;
    if (phon_hal_flash_write(PHON_FLASH_TENTATIVE_META_ADDR,
                            (const uint8_t *)&meta, sizeof(meta)) != PHON_OK ||
        !phon_read_tentative_meta(&written) ||
        memcmp(&meta, &written, sizeof(meta)) != 0) {
        return PHON_ERR_IO;
    }
    return PHON_OK;
}

int phon_tentative_check_ota_allowed(void)
{
    phon_tentative_meta_t meta;
    const int rc = phon_load_tentative_meta(&meta);
    if (rc == PHON_ERR_IO) { return rc; }
    if (rc != PHON_OK || meta.target_bank_base != phon_ota_get_active_bank_base() ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return PHON_OK;
    }
    return PHON_ERR_STATE;
}

bool phon_tentative_is_pending(void)
{
    return phon_tentative_check_ota_allowed() == PHON_ERR_STATE;
}

int phon_tentative_confirm_running_bank(void)
{
    phon_tentative_meta_t meta;
    const int rc = phon_load_tentative_meta(&meta);
    if (rc != PHON_OK) {
        return rc == PHON_ERR_IO ? rc : PHON_OK;
    }
    if (meta.target_bank_base != phon_ota_get_active_bank_base() ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return PHON_OK;
    }
    if (meta.state_bits == PHON_TENTATIVE_STATE_ROLLED_BACK ||
        phon_hal_uptime_ms() >= tentative_limit_ms(&meta)) { return PHON_ERR_STATE; }

    if (phon_write_tentative_state(PHON_TENTATIVE_STATE_CONFIRMED) != PHON_OK) {
        return PHON_ERR_IO;
    }
    g_tentative_window_active = 0u;
    phon_log("[OTA] Running bank 0x%06x confirmed healthy\n",
            (unsigned)meta.target_bank_base);
    return PHON_OK;
}

static int phon_ota_invalidate_running_bank(void)
{
    uint32_t active_base  = phon_ota_get_active_bank_base();
    uint32_t passive_base = phon_ota_get_passive_bank_base();

    if (!phon_ota_validate_rollback_bank(passive_base)) {
        return PHON_ERR_STATE;
    }

    const uint8_t zeros[PHON_FLASH_BANK_HDR_SIZE] = {0};
    uint8_t header[PHON_FLASH_BANK_HDR_SIZE];
    if (phon_hal_flash_zero_xip_safe_32b(active_base) != PHON_OK ||
        phon_hal_flash_read(active_base, header, sizeof(header)) != PHON_OK ||
        memcmp(header, zeros, sizeof(header)) != 0) {
        return PHON_ERR_IO;
    }

    phon_tentative_meta_t meta;
    if (phon_read_tentative_meta(&meta) && meta.target_bank_base == active_base) {
        (void)phon_write_tentative_state(PHON_TENTATIVE_STATE_ROLLED_BACK);
    }

    return PHON_OK;
}

int phon_ota_force_rollback(void)
{
    int rc = phon_ota_reserve_rollback();
    if (rc != PHON_OK) { return rc; }
    rc = phon_ota_invalidate_running_bank();
    if (rc == PHON_OK) {
        phon_hal_pm_reboot_system();
    }
    phon_ota_release_bank();
    return rc;
}

int phon_tentative_early_boot_guard(void)
{
    g_next_tentative_check_ms = 0u;
    g_tentative_window_active = 0u;
    phon_tentative_meta_t meta;
    const int rc = phon_load_tentative_meta(&meta);
    if (rc == PHON_ERR_IO) {
        g_next_tentative_check_ms = PHON_TENTATIVE_TIMEOUT_MS;
        return rc;
    }
    if (rc != PHON_OK || meta.target_bank_base != phon_ota_get_active_bank_base()) {
        return PHON_OK;
    }
    if (meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return PHON_OK;
    }
    g_next_tentative_check_ms = tentative_limit_ms(&meta);
    if (meta.state_bits == PHON_TENTATIVE_STATE_ARMED) {
        g_tentative_window_active = 1u;
        return phon_write_tentative_state(PHON_TENTATIVE_STATE_BOOTING);
    }
    return phon_ota_force_rollback();
}

int phon_tentative_check_timeout(uint32_t elapsed_boot_ms)
{
    if (g_next_tentative_check_ms == 0u || elapsed_boot_ms < g_next_tentative_check_ms) {
        return PHON_OK;
    }
    phon_tentative_meta_t meta;
    const int rc = phon_load_tentative_meta(&meta);
    if (rc == PHON_ERR_IO) {
        g_next_tentative_check_ms = elapsed_boot_ms + 1000u;
        return rc;
    }
    if (rc != PHON_OK || meta.target_bank_base != phon_ota_get_active_bank_base() ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        g_next_tentative_check_ms = 0u;
        return PHON_OK;
    }

    const uint32_t limit_ms = tentative_limit_ms(&meta);
    if (elapsed_boot_ms >= limit_ms) {
        g_next_tentative_check_ms = elapsed_boot_ms + 1000u;
        phon_log("[OTA] Tentative boot %u ms expired -> rolling back\n",
                (unsigned)limit_ms);
        return phon_ota_force_rollback();
    }
    g_next_tentative_check_ms = limit_ms;
    return PHON_OK;
}

int phon_tentative_clear_stale_for_bank(uint32_t target_bank_base)
{
    phon_tentative_meta_t meta;
    const int rc = phon_load_tentative_meta(&meta);
    if (rc == PHON_ERR_IO) {
        return rc;
    }
    if (rc != PHON_OK || meta.target_bank_base != target_bank_base ||
        meta.state_bits == PHON_TENTATIVE_STATE_CONFIRMED) {
        return PHON_OK;
    }
    return phon_write_tentative_state(PHON_TENTATIVE_STATE_CONFIRMED);
}
