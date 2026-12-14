/*
 * Phon S40 Firmware — Deblobbed Dual-Bank NOR OTA Engine
 *
 * Streams ciphertext into passive bank (+32B past h1000), performs incremental
 * and full TOCTOU-free NOR readback CRC16-XMODEM + SHA-256 + ECDSA P-256
 * verification, arms 0x1F3000 tentative guard, and commits jl_crypt(0xFFFF) h1000.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/ota_dualbank.h"
#include "phon/services/usb_console.h"
#include "phon/bsp/board_pins.h"
#include "phon/hal/flash.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#include <string.h>

typedef struct {
    bool             active;
    bool             has_sig;
    uint32_t         passive_bank_base;
    uint32_t         image_size;
    uint16_t         expected_crc16;
    uint8_t          expected_sha256[32];
    uint8_t          expected_sig[64];
    uint32_t         written_offset;
    uint32_t         erased_end_addr;
    uint16_t         running_crc16;
    phon_sha256_ctx_t running_sha256;
} phon_ota_session_t;

static phon_ota_session_t g_ota;

typedef enum {
    PHON_BANK_JOB_IDLE,
    PHON_BANK_JOB_PREPARE,
    PHON_BANK_JOB_ROLLBACK,
    PHON_BANK_JOB_SWITCH,
} phon_bank_job_t;

static phon_bank_job_t g_bank_job;

typedef enum {
    PHON_VERIFY_FLUSH,
    PHON_VERIFY_PASSIVE,
    PHON_VERIFY_SIGNATURE,
    PHON_VERIFY_ACTIVE_HEADER,
    PHON_VERIFY_ACTIVE,
    PHON_VERIFY_COMMIT,
} phon_ota_verify_phase_t;

/* The command task hands the frozen session to app_core via g_finalize_result. */
static volatile int g_finalize_result = PHON_ERR_STATE;
static struct {
    phon_ota_verify_phase_t phase;
    uint32_t offset;
    uint16_t raw_crc;
    uint16_t plain_crc;
    uint16_t active_crc;
    phon_h1000_hdr_t active_header;
    phon_sha256_ctx_t sha;
} g_verify;
#define PHON_OTA_VERIFY_CHUNK_BYTES 2048u
#define PHON_OTA_STAGE_CAP          8192u
#define PHON_OTA_POLL_WRITE_BYTES   2048u
static struct {
    bool     enabled;
    bool     draining;
    uint32_t head;
    uint32_t used;
    uint32_t flushed_offset;
    int      error;
    _Alignas(4) uint8_t buf[PHON_OTA_STAGE_CAP];
    _Alignas(4) uint8_t drain[PHON_OTA_POLL_WRITE_BYTES];
} g_stage;
_Static_assert(PHON_OTA_STAGE_CAP >= PHON_FLASH_SECTOR_SIZE, "stage buf covers 4KB readback");
_Static_assert(PHON_OTA_STAGE_CAP >= PHON_OTA_VERIFY_CHUNK_BYTES, "stage buf covers verify chunk");

uint32_t phon_ota_get_active_bank_base(void)
{
    uint32_t base = phon_hal_flash_active_bank_base();
    return (base >= PHON_FLASH_BANK2_BASE) ? PHON_FLASH_BANK2_BASE : PHON_FLASH_BANK1_BASE;
}

uint32_t phon_ota_get_passive_bank_base(void)
{
    return (phon_ota_get_active_bank_base() == PHON_FLASH_BANK1_BASE)
               ? PHON_FLASH_BANK2_BASE
               : PHON_FLASH_BANK1_BASE;
}

static int phon_erase_passive_sector_checked(uint32_t sector_addr)
{
    uint32_t active_base = phon_ota_get_active_bank_base();
    if ((sector_addr & (PHON_FLASH_SECTOR_SIZE - 1u)) != 0u ||
        sector_addr >= PHON_FLASH_TENTATIVE_META_ADDR) {
        return PHON_ERR_IO;
    }
    if (sector_addr >= active_base &&
        sector_addr < active_base + PHON_FLASH_BANK_HDR_SIZE + PHON_FLASH_BANK_MAX_PAYLOAD) {
        return PHON_ERR_IO;
    }
    return (phon_hal_flash_erase_4k(sector_addr) == 0) ? PHON_OK : PHON_ERR_IO;
}

static bool phon_first_sector_is_erased(uint32_t addr)
{
    /* Runs inside phon_ota_prepare before g_stage holds staged data. */
    if (phon_hal_flash_read(addr, g_stage.buf, PHON_FLASH_SECTOR_SIZE) != PHON_OK) {
        return false;
    }
    for (size_t i = 0u; i < PHON_FLASH_SECTOR_SIZE; ++i) {
        if (g_stage.buf[i] != 0xffu) { return false; }
    }
    return true;
}

int phon_ota_read_h1000_header(uint32_t bank_base, phon_h1000_hdr_t *hdr)
{
    if (hdr == NULL) { return PHON_ERR_ARG; }
    uint8_t enc_raw[32];
    if (phon_hal_flash_read(bank_base, enc_raw, 32u) != 0) {
        return PHON_ERR_IO;
    }
    uint8_t *plain = (uint8_t *)hdr;
    phon_jl_crypt(plain, enc_raw, sizeof(enc_raw), PHON_H1000_JL_CRYPT_KEY);
    return hdr->eh == phon_crc16_xmodem(&plain[2], 30u) &&
           hdr->el != 0u && hdr->el <= PHON_FLASH_BANK_MAX_PAYLOAD ? PHON_OK : PHON_ERR_CRC;
}

static bool phon_ota_validate_bank(uint32_t bank_base, phon_h1000_hdr_t *out_dec_hdr, bool paced)
{
    phon_h1000_hdr_t hdr;
    const int rc = phon_ota_read_h1000_header(bank_base, &hdr);
    if (rc == PHON_ERR_IO) { return false; }
    if (out_dec_hdr != NULL) {
        *out_dec_hdr = hdr;
    }
    if (rc != PHON_OK) { return false; }

    uint16_t crc = 0x0000u;
    uint32_t rem = hdr.el;
    uint32_t off = bank_base + PHON_FLASH_BANK_HDR_SIZE;
    while (rem > 0u) {
        uint32_t take = (rem > PHON_OTA_VERIFY_CHUNK_BYTES) ? PHON_OTA_VERIFY_CHUNK_BYTES : rem;
        phon_hal_wdt_kick();
        if (!phon_hal_ota_job_lock()) {
            return false;
        }
        if (g_stage.used != 0u || g_stage.draining) {
            phon_hal_ota_job_unlock();
            return false;
        }
        const int read_rc = phon_hal_flash_read(off, g_stage.buf, take);
        if (read_rc == PHON_OK) {
            crc = phon_crc16_xmodem_update(crc, g_stage.buf, take);
        }
        phon_hal_ota_job_unlock();
        if (read_rc != PHON_OK) {
            return false;
        }
        off += take;
        rem -= take;
        if (paced && rem != 0u) {
            phon_hal_delay_ms(10u);
        }
    }
    return crc == hdr.ecrc;
}

bool phon_ota_read_and_validate_h1000(uint32_t bank_base, phon_h1000_hdr_t *out_dec_hdr)
{
    return phon_ota_validate_bank(bank_base, out_dec_hdr, false);
}

bool phon_ota_validate_rollback_bank(uint32_t bank_base)
{
    return phon_ota_validate_bank(bank_base, NULL, true);
}

void phon_ota_get_bank_status(uint8_t *out_active_bank, bool *out_b1_valid, bool *out_b2_valid,
                             uint16_t *out_b1_seq, uint16_t *out_b2_seq)
{
    const uint8_t active = (phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE) ? 2u : 1u;
    phon_h1000_hdr_t h1;
    phon_h1000_hdr_t h2;
    const bool v1 = (phon_ota_read_h1000_header(PHON_FLASH_BANK1_BASE, &h1) == PHON_OK);
    const bool v2 = (phon_ota_read_h1000_header(PHON_FLASH_BANK2_BASE, &h2) == PHON_OK);
    if (out_active_bank != NULL) { *out_active_bank = active; }
    if (out_b1_valid != NULL) { *out_b1_valid = v1; }
    if (out_b2_valid != NULL) { *out_b2_valid = v2; }
    if (out_b1_seq != NULL) { *out_b1_seq = v1 ? h1.seq : 0u; }
    if (out_b2_seq != NULL) { *out_b2_seq = v2 ? h2.seq : 0u; }
}

int phon_ota_switch_to_bank(uint8_t target_bank)
{
    if (target_bank != 1u && target_bank != 2u) {
        return PHON_ERR_ARG;
    }
    if (phon_tentative_is_pending()) {
        return PHON_ERR_STATE;
    }

    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    if (g_bank_job != PHON_BANK_JOB_IDLE || g_finalize_result == PHON_ERR_BUSY ||
        g_stage.draining || g_stage.used != 0u || g_ota.active) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_STATE;
    }
    g_bank_job = PHON_BANK_JOB_SWITCH;
    phon_hal_ota_job_unlock();

    const uint32_t active_base = phon_ota_get_active_bank_base();
    const uint8_t active_bank = (active_base == PHON_FLASH_BANK2_BASE) ? 2u : 1u;
    if (target_bank == active_bank) {
        phon_ota_release_bank();
        return PHON_OK;
    }

    const uint32_t passive_base = (target_bank == 2u) ? PHON_FLASH_BANK2_BASE : PHON_FLASH_BANK1_BASE;
    phon_h1000_hdr_t active_hdr;
    int rc = phon_ota_read_h1000_header(active_base, &active_hdr);
    if (rc != PHON_OK || active_hdr.seq >= 0xFFFFu) {
        phon_ota_release_bank();
        return (rc == PHON_ERR_IO) ? PHON_ERR_IO : PHON_ERR_STATE;
    }

    phon_h1000_hdr_t target_hdr;
    if (!phon_ota_validate_bank(passive_base, &target_hdr, true)) {
        phon_ota_release_bank();
        return PHON_ERR_STATE;
    }

    if (!phon_hal_ota_job_lock()) {
        phon_ota_release_bank();
        return PHON_ERR_IO;
    }
    if (g_stage.used != 0u || g_stage.draining) {
        phon_hal_ota_job_unlock();
        phon_ota_release_bank();
        return PHON_ERR_STATE;
    }

    rc = phon_hal_flash_read(passive_base, g_stage.buf, PHON_FLASH_SECTOR_SIZE);
    if (rc == PHON_OK) {
        const uint16_t old_seq = target_hdr.seq;
        target_hdr.seq = (uint16_t)(active_hdr.seq + 1u);
        uint8_t *plain = (uint8_t *)&target_hdr;
        target_hdr.eh = phon_crc16_xmodem(&plain[2], 30u);
        phon_jl_crypt(g_stage.buf, plain, PHON_H1000_HDR_BYTES, PHON_H1000_JL_CRYPT_KEY);

        rc = phon_erase_passive_sector_checked(passive_base);
        if (rc == PHON_OK) {
            rc = phon_hal_flash_write(passive_base, g_stage.buf, PHON_FLASH_SECTOR_SIZE);
        }
        if (rc == PHON_OK) {
            for (uint32_t off = 0u; off < PHON_FLASH_SECTOR_SIZE; off += PHON_OTA_POLL_WRITE_BYTES) {
                if (phon_hal_flash_read(passive_base + off, g_stage.drain,
                                       PHON_OTA_POLL_WRITE_BYTES) != PHON_OK ||
                    memcmp(&g_stage.buf[off], g_stage.drain, PHON_OTA_POLL_WRITE_BYTES) != 0) {
                    rc = PHON_ERR_IO;
                    break;
                }
            }
        }
        if (rc == PHON_OK) {
            phon_log("[OTA] Switch bank %u (0x%06x) seq %u->%u\n",
                    (unsigned)target_bank, (unsigned)passive_base,
                    (unsigned)old_seq, (unsigned)target_hdr.seq);
        }
    }
    phon_hal_ota_job_unlock();

    if (rc == PHON_OK) {
        rc = phon_tentative_clear_stale_for_bank(passive_base);
    }
    phon_ota_release_bank();
    return rc;
}

/* Reserve bank mutations without holding the state mutex during NOR or crypto. */
static int phon_ota_reserve_bank(phon_bank_job_t job)
{
    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    if (g_bank_job != PHON_BANK_JOB_IDLE || g_finalize_result == PHON_ERR_BUSY ||
        g_stage.draining) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_BUSY;
    }
    g_bank_job = job;
    if (job == PHON_BANK_JOB_PREPARE) {
        g_finalize_result = PHON_ERR_STATE;
    }
    phon_hal_ota_job_unlock();
    return PHON_OK;
}

int phon_ota_reserve_rollback(void)
{
    return phon_ota_reserve_bank(PHON_BANK_JOB_ROLLBACK);
}

void phon_ota_release_bank(void)
{
    if (phon_hal_ota_job_lock()) {
        g_bank_job = PHON_BANK_JOB_IDLE;
        phon_hal_ota_job_unlock();
    }
}

static int phon_ota_prepare_bank(uint32_t image_size, uint32_t expected_crc16,
                                const uint8_t sha256[32], const uint8_t ecdsa_sig[64])
{
    memset(&g_ota, 0, sizeof(g_ota));
    memset(&g_stage, 0, sizeof(g_stage));
    if (image_size == 0u || image_size > PHON_FLASH_BANK_MAX_PAYLOAD ||
        sha256 == NULL || expected_crc16 > 0xFFFFu) {
        return PHON_ERR_ARG;
    }

    bool sig_present = phon_ota_sig_has_nonzero(ecdsa_sig);
    if (phon_ota_is_signature_required() && !sig_present) {
        return PHON_ERR_SIG;
    }
    if (sig_present) {
        if (phon_ota_verify_signature(sha256, ecdsa_sig) != PHON_OK) {
            return PHON_ERR_SIG;
        }
        memcpy(g_ota.expected_sig, ecdsa_sig, 64u);
        g_ota.has_sig = true;
    }

    int rc = phon_tentative_check_ota_allowed();
    if (rc != PHON_OK) { return rc; }

    uint32_t passive_base = phon_ota_get_passive_bank_base();
    rc = phon_erase_passive_sector_checked(passive_base);
    if (rc != PHON_OK) {
        phon_log("[OTA] First passive sector erase failed (%d)\n", rc);
        return rc;
    }
    if (!phon_first_sector_is_erased(passive_base)) {
        phon_log("[OTA] First passive sector is not erased after SFC command\n");
        return PHON_ERR_IO;
    }

    g_ota.active            = true;
    g_ota.passive_bank_base = passive_base;
    g_ota.image_size        = image_size;
    g_ota.expected_crc16    = (uint16_t)expected_crc16;
    memcpy(g_ota.expected_sha256, sha256, 32u);
    g_ota.erased_end_addr   = passive_base + PHON_FLASH_SECTOR_SIZE;
    phon_sha256_init(&g_ota.running_sha256);

    phon_log("[OTA] Begin: passive=0x%06x size=%u crc16=0x%04x sig=%u\n",
            (unsigned)passive_base, (unsigned)image_size,
            (unsigned)expected_crc16, (unsigned)g_ota.has_sig);
    return PHON_OK;
}

int phon_ota_begin(uint32_t image_size, uint32_t expected_crc16,
                  const uint8_t sha256[32], const uint8_t ecdsa_sig[64])
{
    int rc = phon_ota_reserve_bank(PHON_BANK_JOB_PREPARE);
    if (rc != PHON_OK) { return rc; }
    rc = phon_ota_prepare_bank(image_size, expected_crc16, sha256, ecdsa_sig);
    phon_ota_release_bank();
    return rc;
}

static int phon_write_passive_range(uint32_t offset, const uint8_t *data, uint32_t len)
{
    const uint32_t dst_addr = g_ota.passive_bank_base + PHON_FLASH_BANK_HDR_SIZE + offset;
    const uint32_t end_addr = dst_addr + len;
    while (g_ota.erased_end_addr < end_addr) {
        const int rc = phon_erase_passive_sector_checked(g_ota.erased_end_addr);
        if (rc != PHON_OK) {
            return rc;
        }
        g_ota.erased_end_addr += PHON_FLASH_SECTOR_SIZE;
    }
    if (dst_addr >= PHON_FLASH_TENTATIVE_META_ADDR ||
        dst_addr >= PHON_FLASH_VM_ADDR ||
        len > PHON_FLASH_TENTATIVE_META_ADDR - dst_addr ||
        phon_hal_flash_write(dst_addr, data, len) != 0) {
        return PHON_ERR_IO;
    }
    return PHON_OK;
}

static void phon_stage_push(const uint8_t *data, uint32_t len)
{
    const uint32_t tail = (g_stage.head + g_stage.used) % PHON_OTA_STAGE_CAP;
    const uint32_t first = (tail + len <= PHON_OTA_STAGE_CAP) ? len : (PHON_OTA_STAGE_CAP - tail);
    memcpy(&g_stage.buf[tail], data, first);
    if (len > first) {
        memcpy(g_stage.buf, data + first, len - first);
    }
    g_stage.used += len;
}

static uint32_t phon_stage_pop(uint8_t *out, uint32_t max_len)
{
    const uint32_t take = g_stage.used < max_len ? g_stage.used : max_len;
    const uint32_t first = (g_stage.head + take <= PHON_OTA_STAGE_CAP)
                               ? take
                               : (PHON_OTA_STAGE_CAP - g_stage.head);
    memcpy(out, &g_stage.buf[g_stage.head], first);
    if (take > first) {
        memcpy(out + first, g_stage.buf, take - first);
    }
    g_stage.head = (g_stage.head + take) % PHON_OTA_STAGE_CAP;
    g_stage.used -= take;
    return take;
}

void phon_ota_set_staged_writes(bool enabled)
{
    if (phon_hal_ota_job_lock()) {
        g_stage.enabled = enabled;
        phon_hal_ota_job_unlock();
    }
}

int phon_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    if (!g_ota.active) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_STATE;
    }
    if (g_stage.error != PHON_OK) {
        const int err = g_stage.error;
        g_ota.active = false;
        phon_hal_ota_job_unlock();
        return err;
    }
    if (len == 0u) {
        phon_hal_ota_job_unlock();
        return PHON_OK;
    }
    if (data == NULL || len > g_ota.image_size - g_ota.written_offset) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_ARG;
    }
    if (offset != g_ota.written_offset) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_STATE;
    }

    int rc = PHON_OK;
    if (g_stage.enabled) {
        if (len > PHON_OTA_STAGE_CAP - g_stage.used) {
            phon_hal_ota_job_unlock();
            return PHON_ERR_BUSY;
        }
        phon_stage_push(data, len);
    } else {
        rc = phon_write_passive_range(offset, data, len);
        if (rc != PHON_OK) {
            g_ota.active = false;
            phon_hal_ota_job_unlock();
            return rc;
        }
    }

    g_ota.running_crc16 = phon_crc16_xmodem_update(g_ota.running_crc16, data, len);
    phon_sha256_update(&g_ota.running_sha256, data, len);
    g_ota.written_offset += len;
    phon_hal_ota_job_unlock();
    return PHON_OK;
}

int phon_ota_data_poll(void)
{
    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    if (g_stage.error != PHON_OK) {
        const int err = g_stage.error;
        phon_hal_ota_job_unlock();
        return err;
    }
    if (g_stage.used == 0u || g_stage.draining) {
        phon_hal_ota_job_unlock();
        return PHON_OK;
    }
    const uint32_t take = phon_stage_pop(g_stage.drain, PHON_OTA_POLL_WRITE_BYTES);
    const uint32_t off = g_stage.flushed_offset;
    g_stage.flushed_offset += take;
    g_stage.draining = true;
    phon_hal_ota_job_unlock();

    /* Run SFC erase/write on app_core without blocking BLE ATT writers. */
    const int rc = phon_write_passive_range(off, g_stage.drain, take);

    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    g_stage.draining = false;
    if (rc != PHON_OK) {
        g_stage.error = rc;
        g_ota.active = false;
    }
    phon_hal_ota_job_unlock();
    return rc;
}

int phon_ota_finalize_start(void)
{
    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    if (g_bank_job != PHON_BANK_JOB_IDLE || g_finalize_result == PHON_ERR_BUSY) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_BUSY;
    }
    if (g_stage.error != PHON_OK) {
        const int err = g_stage.error;
        g_ota.active = false;
        g_finalize_result = err;
        phon_hal_ota_job_unlock();
        return err;
    }
    if (!g_ota.active || g_ota.written_offset != g_ota.image_size) {
        phon_hal_ota_job_unlock();
        return PHON_ERR_STATE;
    }

    g_ota.active = false;
    uint8_t digest[32];
    phon_sha256_final(&g_ota.running_sha256, digest);
    if (g_ota.running_crc16 != g_ota.expected_crc16 ||
        memcmp(digest, g_ota.expected_sha256, sizeof(digest)) != 0) {
        g_finalize_result = PHON_ERR_CRC;
        phon_hal_ota_job_unlock();
        return PHON_ERR_CRC;
    }

    memset(&g_verify, 0, sizeof(g_verify));
    phon_sha256_init(&g_verify.sha);
    g_verify.phase = (g_stage.used > 0u || g_stage.draining)
                         ? PHON_VERIFY_FLUSH
                         : PHON_VERIFY_PASSIVE;
    g_finalize_result = PHON_ERR_BUSY;
    phon_hal_ota_job_unlock();
    return PHON_OK;
}

int phon_ota_finalize_status(void)
{
    if (!phon_hal_ota_job_lock()) { return PHON_ERR_IO; }
    const int result = g_finalize_result;
    phon_hal_ota_job_unlock();
    return result;
}

bool phon_ota_finalize_is_busy_irqsafe(void)
{
    return g_finalize_result == PHON_ERR_BUSY;
}

static void phon_ota_finish(int result)
{
    if (result != PHON_OK) {
        phon_log("[OTA] Finalize failed phase=%u rc=%d\n", (unsigned)g_verify.phase, result);
    }
    if (phon_hal_ota_job_lock()) {
        g_finalize_result = result;
        phon_hal_ota_job_unlock();
    }
}

static uint32_t phon_ota_readback_chunk(uint32_t bank_base, uint32_t image_size)
{
    /* Strictly runs after PHON_VERIFY_FLUSH confirms g_stage.used == 0 && !g_stage.draining. */
    const uint32_t remaining = image_size - g_verify.offset;
    const uint32_t take = remaining > PHON_OTA_VERIFY_CHUNK_BYTES ? PHON_OTA_VERIFY_CHUNK_BYTES : remaining;
    const uint32_t address = bank_base + PHON_FLASH_BANK_HDR_SIZE + g_verify.offset;
    return phon_hal_flash_read(address, g_stage.buf, take) == PHON_OK ? take : 0u;
}

static void phon_ota_verify_passive_chunk(void)
{
    const uint32_t take = phon_ota_readback_chunk(g_ota.passive_bank_base, g_ota.image_size);
    if (take == 0u) {
        phon_ota_finish(PHON_ERR_IO);
        return;
    }

    g_verify.raw_crc = phon_crc16_xmodem_update(g_verify.raw_crc, g_stage.buf, take);
    phon_sha256_update(&g_verify.sha, g_stage.buf, take);

    /* Payload encryption restarts every 32 bytes, relative to bank data. */
    for (uint32_t block = 0u; block < take; block += 32u) {
        const uint32_t count = take - block > 32u ? 32u : take - block;
        const uint32_t offset = g_verify.offset + block;
        const uint16_t key = (uint16_t)(PHON_CHIP_KEY ^ ((offset >> 2u) & 0xffffu));
        phon_jl_crypt(&g_stage.buf[block], &g_stage.buf[block], count, key);
        g_verify.plain_crc = phon_crc16_xmodem_update(g_verify.plain_crc, &g_stage.buf[block], count);
    }
    g_verify.offset += take;
    if (g_verify.offset == g_ota.image_size) {
        g_verify.phase = PHON_VERIFY_SIGNATURE;
    }
}

static int phon_ota_commit_verified_bank(void)
{
    const uint16_t next_seq = (uint16_t)(g_verify.active_header.seq + 1u);
    int rc = phon_tentative_arm_post_ota(g_ota.passive_bank_base, next_seq);
    if (rc != PHON_OK) {
        return rc;
    }

    phon_h1000_hdr_t new_hdr;
    memset(&new_hdr, 0xFF, sizeof(new_hdr));
    new_hdr.ecrc = g_ota.expected_crc16;
    new_hdr.seq = next_seq;
    new_hdr.el = g_ota.image_size;
    new_hdr.ed = g_verify.plain_crc;
    const uint8_t *plain = (const uint8_t *)&new_hdr;
    new_hdr.eh = phon_crc16_xmodem(&plain[2], 30u);

    uint8_t enc_h1000[32];
    uint8_t read_h1000[32];
    phon_jl_crypt(enc_h1000, plain, sizeof(enc_h1000), PHON_H1000_JL_CRYPT_KEY);
    if (phon_hal_flash_write(g_ota.passive_bank_base, enc_h1000, sizeof(enc_h1000)) != PHON_OK ||
        phon_hal_flash_read(g_ota.passive_bank_base, read_h1000, sizeof(read_h1000)) != PHON_OK ||
        memcmp(enc_h1000, read_h1000, sizeof(enc_h1000)) != 0) {
        return PHON_ERR_IO;
    }

    phon_log("[OTA] Committed h1000 @0x%06x seq=%u eh=0x%04x\n",
            (unsigned)g_ota.passive_bank_base, (unsigned)next_seq, (unsigned)new_hdr.eh);
    return PHON_OK;
}

void phon_ota_finalize_poll(void)
{
    if (phon_ota_finalize_status() != PHON_ERR_BUSY) { return; }

    switch (g_verify.phase) {
    case PHON_VERIFY_FLUSH: {
        const int rc = phon_ota_data_poll();
        if (rc != PHON_OK) {
            phon_ota_finish(rc);
            break;
        }
        if (!phon_hal_ota_job_lock()) {
            phon_ota_finish(PHON_ERR_IO);
            break;
        }
        const bool flushed = (g_stage.used == 0u && !g_stage.draining);
        const int err = g_stage.error;
        phon_hal_ota_job_unlock();
        if (err != PHON_OK) {
            phon_ota_finish(err);
        } else if (flushed) {
            g_verify.phase = PHON_VERIFY_PASSIVE;
        }
        break;
    }

    case PHON_VERIFY_PASSIVE:
        phon_ota_verify_passive_chunk();
        break;

    case PHON_VERIFY_SIGNATURE: {
        uint8_t digest[32];
        phon_sha256_final(&g_verify.sha, digest);
        if (g_verify.raw_crc != g_ota.expected_crc16 ||
            memcmp(digest, g_ota.expected_sha256, sizeof(digest)) != 0) {
            phon_ota_finish(PHON_ERR_CRC);
        } else if (g_ota.has_sig && phon_ota_verify_signature(digest, g_ota.expected_sig) != PHON_OK) {
            phon_ota_finish(PHON_ERR_SIG);
        } else {
            g_verify.phase = PHON_VERIFY_ACTIVE_HEADER;
        }
        break;
    }

    case PHON_VERIFY_ACTIVE_HEADER: {
        const int rc = phon_ota_read_h1000_header(phon_ota_get_active_bank_base(), &g_verify.active_header);
        if (rc != PHON_OK || g_verify.active_header.seq == UINT16_MAX) {
            phon_ota_finish(rc == PHON_OK ? PHON_ERR_STATE : rc);
            break;
        }
        g_verify.offset = 0u;
        g_verify.phase = PHON_VERIFY_ACTIVE;
        break;
    }

    case PHON_VERIFY_ACTIVE: {
        const uint32_t take = phon_ota_readback_chunk(phon_ota_get_active_bank_base(),
                                                    g_verify.active_header.el);
        if (take == 0u) {
            phon_ota_finish(PHON_ERR_IO);
            break;
        }
        g_verify.active_crc = phon_crc16_xmodem_update(g_verify.active_crc, g_stage.buf, take);
        g_verify.offset += take;
        if (g_verify.offset == g_verify.active_header.el) {
            if (g_verify.active_crc != g_verify.active_header.ecrc) {
                phon_ota_finish(PHON_ERR_CRC);
                break;
            }
            g_verify.phase = PHON_VERIFY_COMMIT;
        }
        break;
    }

    case PHON_VERIFY_COMMIT:
        phon_ota_finish(phon_ota_commit_verified_bank());
        break;
    }
}

int phon_ota_finalize_and_arm_tentative(void)
{
    int rc = phon_ota_finalize_start();
    if (rc != PHON_OK) { return rc; }
    do {
        phon_ota_finalize_poll();
        rc = phon_ota_finalize_status();
    } while (rc == PHON_ERR_BUSY);
    return rc;
}
