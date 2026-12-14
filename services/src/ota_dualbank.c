/*
 * Phon S40 Firmware — Deblobbed Dual-Bank NOR OTA Engine
 *
 * Streams ciphertext into passive bank (+32B past h1000), performs incremental
 * and full TOCTOU-free NOR readback CRC16-XMODEM + SHA-256 + ECDSA P-256
 * verification, arms 0x1F3000 tentative guard, and commits jl_crypt(0xFFFF) h1000.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "s40/services/ota_dualbank.h"
#include "s40/services/usb_console.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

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
    s40_sha256_ctx_t running_sha256;
} s40_ota_session_t;

static s40_ota_session_t g_ota;

typedef enum {
    S40_BANK_JOB_IDLE,
    S40_BANK_JOB_PREPARE,
    S40_BANK_JOB_ROLLBACK,
    S40_BANK_JOB_SWITCH,
} s40_bank_job_t;

static s40_bank_job_t g_bank_job;

typedef enum {
    S40_VERIFY_FLUSH,
    S40_VERIFY_PASSIVE,
    S40_VERIFY_SIGNATURE,
    S40_VERIFY_ACTIVE_HEADER,
    S40_VERIFY_ACTIVE,
    S40_VERIFY_COMMIT,
} s40_ota_verify_phase_t;

/* The command task hands the frozen session to app_core via g_finalize_result. */
static volatile int g_finalize_result = S40_ERR_STATE;
static struct {
    s40_ota_verify_phase_t phase;
    uint32_t offset;
    uint16_t raw_crc;
    uint16_t plain_crc;
    uint16_t active_crc;
    phon_h1000_hdr_t active_header;
    s40_sha256_ctx_t sha;
} g_verify;
#define S40_OTA_VERIFY_CHUNK_BYTES 2048u
#define S40_OTA_STAGE_CAP          8192u
#define S40_OTA_POLL_WRITE_BYTES   2048u
static struct {
    bool     enabled;
    bool     draining;
    uint32_t head;
    uint32_t used;
    uint32_t flushed_offset;
    int      error;
    _Alignas(4) uint8_t buf[S40_OTA_STAGE_CAP];
    _Alignas(4) uint8_t drain[S40_OTA_POLL_WRITE_BYTES];
} g_stage;
_Static_assert(S40_OTA_STAGE_CAP >= S40_FLASH_SECTOR_SIZE, "stage buf covers 4KB readback");
_Static_assert(S40_OTA_STAGE_CAP >= S40_OTA_VERIFY_CHUNK_BYTES, "stage buf covers verify chunk");

uint32_t s40_ota_get_active_bank_base(void)
{
    uint32_t base = s40_hal_flash_active_bank_base();
    return (base >= S40_FLASH_BANK2_BASE) ? S40_FLASH_BANK2_BASE : S40_FLASH_BANK1_BASE;
}

uint32_t s40_ota_get_passive_bank_base(void)
{
    return (s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE)
               ? S40_FLASH_BANK2_BASE
               : S40_FLASH_BANK1_BASE;
}

static int s40_erase_passive_sector_checked(uint32_t sector_addr)
{
    uint32_t active_base = s40_ota_get_active_bank_base();
    if ((sector_addr & (S40_FLASH_SECTOR_SIZE - 1u)) != 0u ||
        sector_addr >= S40_FLASH_TENTATIVE_META_ADDR) {
        return S40_ERR_IO;
    }
    if (sector_addr >= active_base &&
        sector_addr < active_base + S40_FLASH_BANK_HDR_SIZE + S40_FLASH_BANK_MAX_PAYLOAD) {
        return S40_ERR_IO;
    }
    return (s40_hal_flash_erase_4k(sector_addr) == 0) ? S40_OK : S40_ERR_IO;
}

static bool s40_first_sector_is_erased(uint32_t addr)
{
    /* Runs inside s40_ota_prepare before g_stage holds staged data. */
    if (s40_hal_flash_read(addr, g_stage.buf, S40_FLASH_SECTOR_SIZE) != S40_OK) {
        return false;
    }
    for (size_t i = 0u; i < S40_FLASH_SECTOR_SIZE; ++i) {
        if (g_stage.buf[i] != 0xffu) { return false; }
    }
    return true;
}

int s40_ota_read_h1000_header(uint32_t bank_base, phon_h1000_hdr_t *hdr)
{
    if (hdr == NULL) { return S40_ERR_ARG; }
    uint8_t enc_raw[32];
    if (s40_hal_flash_read(bank_base, enc_raw, 32u) != 0) {
        return S40_ERR_IO;
    }
    uint8_t *plain = (uint8_t *)hdr;
    s40_jl_crypt(plain, enc_raw, sizeof(enc_raw), PHON_H1000_JL_CRYPT_KEY);
    return hdr->eh == s40_crc16_xmodem(&plain[2], 30u) &&
           hdr->el != 0u && hdr->el <= S40_FLASH_BANK_MAX_PAYLOAD ? S40_OK : S40_ERR_CRC;
}

static bool s40_ota_validate_bank(uint32_t bank_base, phon_h1000_hdr_t *out_dec_hdr, bool paced)
{
    phon_h1000_hdr_t hdr;
    const int rc = s40_ota_read_h1000_header(bank_base, &hdr);
    if (rc == S40_ERR_IO) { return false; }
    if (out_dec_hdr != NULL) {
        *out_dec_hdr = hdr;
    }
    if (rc != S40_OK) { return false; }

    uint16_t crc = 0x0000u;
    uint32_t rem = hdr.el;
    uint32_t off = bank_base + S40_FLASH_BANK_HDR_SIZE;
    while (rem > 0u) {
        uint32_t take = (rem > S40_OTA_VERIFY_CHUNK_BYTES) ? S40_OTA_VERIFY_CHUNK_BYTES : rem;
        s40_hal_wdt_kick();
        if (!s40_hal_ota_job_lock()) {
            return false;
        }
        if (g_stage.used != 0u || g_stage.draining) {
            s40_hal_ota_job_unlock();
            return false;
        }
        const int read_rc = s40_hal_flash_read(off, g_stage.buf, take);
        if (read_rc == S40_OK) {
            crc = s40_crc16_xmodem_update(crc, g_stage.buf, take);
        }
        s40_hal_ota_job_unlock();
        if (read_rc != S40_OK) {
            return false;
        }
        off += take;
        rem -= take;
        if (paced && rem != 0u) {
            s40_hal_delay_ms(10u);
        }
    }
    return crc == hdr.ecrc;
}

bool s40_ota_read_and_validate_h1000(uint32_t bank_base, phon_h1000_hdr_t *out_dec_hdr)
{
    return s40_ota_validate_bank(bank_base, out_dec_hdr, false);
}

bool s40_ota_validate_rollback_bank(uint32_t bank_base)
{
    return s40_ota_validate_bank(bank_base, NULL, true);
}

void s40_ota_get_bank_status(uint8_t *out_active_bank, bool *out_b1_valid, bool *out_b2_valid,
                             uint16_t *out_b1_seq, uint16_t *out_b2_seq)
{
    const uint8_t active = (s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE) ? 2u : 1u;
    phon_h1000_hdr_t h1;
    phon_h1000_hdr_t h2;
    const bool v1 = (s40_ota_read_h1000_header(S40_FLASH_BANK1_BASE, &h1) == S40_OK);
    const bool v2 = (s40_ota_read_h1000_header(S40_FLASH_BANK2_BASE, &h2) == S40_OK);
    if (out_active_bank != NULL) { *out_active_bank = active; }
    if (out_b1_valid != NULL) { *out_b1_valid = v1; }
    if (out_b2_valid != NULL) { *out_b2_valid = v2; }
    if (out_b1_seq != NULL) { *out_b1_seq = v1 ? h1.seq : 0u; }
    if (out_b2_seq != NULL) { *out_b2_seq = v2 ? h2.seq : 0u; }
}

int s40_ota_switch_to_bank(uint8_t target_bank)
{
    if (target_bank != 1u && target_bank != 2u) {
        return S40_ERR_ARG;
    }
    if (s40_tentative_is_pending()) {
        return S40_ERR_STATE;
    }

    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    if (g_bank_job != S40_BANK_JOB_IDLE || g_finalize_result == S40_ERR_BUSY ||
        g_stage.draining || g_stage.used != 0u || g_ota.active) {
        s40_hal_ota_job_unlock();
        return S40_ERR_STATE;
    }
    g_bank_job = S40_BANK_JOB_SWITCH;
    s40_hal_ota_job_unlock();

    const uint32_t active_base = s40_ota_get_active_bank_base();
    const uint8_t active_bank = (active_base == S40_FLASH_BANK2_BASE) ? 2u : 1u;
    if (target_bank == active_bank) {
        s40_ota_release_bank();
        return S40_OK;
    }

    const uint32_t passive_base = (target_bank == 2u) ? S40_FLASH_BANK2_BASE : S40_FLASH_BANK1_BASE;
    phon_h1000_hdr_t active_hdr;
    int rc = s40_ota_read_h1000_header(active_base, &active_hdr);
    if (rc != S40_OK || active_hdr.seq >= 0xFFFFu) {
        s40_ota_release_bank();
        return (rc == S40_ERR_IO) ? S40_ERR_IO : S40_ERR_STATE;
    }

    phon_h1000_hdr_t target_hdr;
    if (!s40_ota_validate_bank(passive_base, &target_hdr, true)) {
        s40_ota_release_bank();
        return S40_ERR_STATE;
    }

    if (!s40_hal_ota_job_lock()) {
        s40_ota_release_bank();
        return S40_ERR_IO;
    }
    if (g_stage.used != 0u || g_stage.draining) {
        s40_hal_ota_job_unlock();
        s40_ota_release_bank();
        return S40_ERR_STATE;
    }

    rc = s40_hal_flash_read(passive_base, g_stage.buf, S40_FLASH_SECTOR_SIZE);
    if (rc == S40_OK) {
        const uint16_t old_seq = target_hdr.seq;
        target_hdr.seq = (uint16_t)(active_hdr.seq + 1u);
        uint8_t *plain = (uint8_t *)&target_hdr;
        target_hdr.eh = s40_crc16_xmodem(&plain[2], 30u);
        s40_jl_crypt(g_stage.buf, plain, PHON_H1000_HDR_BYTES, PHON_H1000_JL_CRYPT_KEY);

        rc = s40_erase_passive_sector_checked(passive_base);
        if (rc == S40_OK) {
            rc = s40_hal_flash_write(passive_base, g_stage.buf, S40_FLASH_SECTOR_SIZE);
        }
        if (rc == S40_OK) {
            for (uint32_t off = 0u; off < S40_FLASH_SECTOR_SIZE; off += S40_OTA_POLL_WRITE_BYTES) {
                if (s40_hal_flash_read(passive_base + off, g_stage.drain,
                                       S40_OTA_POLL_WRITE_BYTES) != S40_OK ||
                    memcmp(&g_stage.buf[off], g_stage.drain, S40_OTA_POLL_WRITE_BYTES) != 0) {
                    rc = S40_ERR_IO;
                    break;
                }
            }
        }
        if (rc == S40_OK) {
            s40_log("[OTA] Switch bank %u (0x%06x) seq %u->%u\n",
                    (unsigned)target_bank, (unsigned)passive_base,
                    (unsigned)old_seq, (unsigned)target_hdr.seq);
        }
    }
    s40_hal_ota_job_unlock();

    if (rc == S40_OK) {
        rc = s40_tentative_clear_stale_for_bank(passive_base);
    }
    s40_ota_release_bank();
    return rc;
}

/* Reserve bank mutations without holding the state mutex during NOR or crypto. */
static int s40_ota_reserve_bank(s40_bank_job_t job)
{
    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    if (g_bank_job != S40_BANK_JOB_IDLE || g_finalize_result == S40_ERR_BUSY ||
        g_stage.draining) {
        s40_hal_ota_job_unlock();
        return S40_ERR_BUSY;
    }
    g_bank_job = job;
    if (job == S40_BANK_JOB_PREPARE) {
        g_finalize_result = S40_ERR_STATE;
    }
    s40_hal_ota_job_unlock();
    return S40_OK;
}

int s40_ota_reserve_rollback(void)
{
    return s40_ota_reserve_bank(S40_BANK_JOB_ROLLBACK);
}

void s40_ota_release_bank(void)
{
    if (s40_hal_ota_job_lock()) {
        g_bank_job = S40_BANK_JOB_IDLE;
        s40_hal_ota_job_unlock();
    }
}

static int s40_ota_prepare_bank(uint32_t image_size, uint32_t expected_crc16,
                                const uint8_t sha256[32], const uint8_t ecdsa_sig[64])
{
    memset(&g_ota, 0, sizeof(g_ota));
    memset(&g_stage, 0, sizeof(g_stage));
    if (image_size == 0u || image_size > S40_FLASH_BANK_MAX_PAYLOAD ||
        sha256 == NULL || expected_crc16 > 0xFFFFu) {
        return S40_ERR_ARG;
    }

    bool sig_present = s40_ota_sig_has_nonzero(ecdsa_sig);
    if (s40_ota_is_signature_required() && !sig_present) {
        return S40_ERR_SIG;
    }
    if (sig_present) {
        if (s40_ota_verify_signature(sha256, ecdsa_sig) != S40_OK) {
            return S40_ERR_SIG;
        }
        memcpy(g_ota.expected_sig, ecdsa_sig, 64u);
        g_ota.has_sig = true;
    }

    int rc = s40_tentative_check_ota_allowed();
    if (rc != S40_OK) { return rc; }

    uint32_t passive_base = s40_ota_get_passive_bank_base();
    rc = s40_erase_passive_sector_checked(passive_base);
    if (rc != S40_OK) {
        s40_log("[OTA] First passive sector erase failed (%d)\n", rc);
        return rc;
    }
    if (!s40_first_sector_is_erased(passive_base)) {
        s40_log("[OTA] First passive sector is not erased after SFC command\n");
        return S40_ERR_IO;
    }

    g_ota.active            = true;
    g_ota.passive_bank_base = passive_base;
    g_ota.image_size        = image_size;
    g_ota.expected_crc16    = (uint16_t)expected_crc16;
    memcpy(g_ota.expected_sha256, sha256, 32u);
    g_ota.erased_end_addr   = passive_base + S40_FLASH_SECTOR_SIZE;
    s40_sha256_init(&g_ota.running_sha256);

    s40_log("[OTA] Begin: passive=0x%06x size=%u crc16=0x%04x sig=%u\n",
            (unsigned)passive_base, (unsigned)image_size,
            (unsigned)expected_crc16, (unsigned)g_ota.has_sig);
    return S40_OK;
}

int s40_ota_begin(uint32_t image_size, uint32_t expected_crc16,
                  const uint8_t sha256[32], const uint8_t ecdsa_sig[64])
{
    int rc = s40_ota_reserve_bank(S40_BANK_JOB_PREPARE);
    if (rc != S40_OK) { return rc; }
    rc = s40_ota_prepare_bank(image_size, expected_crc16, sha256, ecdsa_sig);
    s40_ota_release_bank();
    return rc;
}

static int s40_write_passive_range(uint32_t offset, const uint8_t *data, uint32_t len)
{
    const uint32_t dst_addr = g_ota.passive_bank_base + S40_FLASH_BANK_HDR_SIZE + offset;
    const uint32_t end_addr = dst_addr + len;
    while (g_ota.erased_end_addr < end_addr) {
        const int rc = s40_erase_passive_sector_checked(g_ota.erased_end_addr);
        if (rc != S40_OK) {
            return rc;
        }
        g_ota.erased_end_addr += S40_FLASH_SECTOR_SIZE;
    }
    if (dst_addr >= S40_FLASH_TENTATIVE_META_ADDR ||
        dst_addr >= S40_FLASH_VM_ADDR ||
        len > S40_FLASH_TENTATIVE_META_ADDR - dst_addr ||
        s40_hal_flash_write(dst_addr, data, len) != 0) {
        return S40_ERR_IO;
    }
    return S40_OK;
}

static void s40_stage_push(const uint8_t *data, uint32_t len)
{
    const uint32_t tail = (g_stage.head + g_stage.used) % S40_OTA_STAGE_CAP;
    const uint32_t first = (tail + len <= S40_OTA_STAGE_CAP) ? len : (S40_OTA_STAGE_CAP - tail);
    memcpy(&g_stage.buf[tail], data, first);
    if (len > first) {
        memcpy(g_stage.buf, data + first, len - first);
    }
    g_stage.used += len;
}

static uint32_t s40_stage_pop(uint8_t *out, uint32_t max_len)
{
    const uint32_t take = g_stage.used < max_len ? g_stage.used : max_len;
    const uint32_t first = (g_stage.head + take <= S40_OTA_STAGE_CAP)
                               ? take
                               : (S40_OTA_STAGE_CAP - g_stage.head);
    memcpy(out, &g_stage.buf[g_stage.head], first);
    if (take > first) {
        memcpy(out + first, g_stage.buf, take - first);
    }
    g_stage.head = (g_stage.head + take) % S40_OTA_STAGE_CAP;
    g_stage.used -= take;
    return take;
}

void s40_ota_set_staged_writes(bool enabled)
{
    if (s40_hal_ota_job_lock()) {
        g_stage.enabled = enabled;
        s40_hal_ota_job_unlock();
    }
}

int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    if (!g_ota.active) {
        s40_hal_ota_job_unlock();
        return S40_ERR_STATE;
    }
    if (g_stage.error != S40_OK) {
        const int err = g_stage.error;
        g_ota.active = false;
        s40_hal_ota_job_unlock();
        return err;
    }
    if (len == 0u) {
        s40_hal_ota_job_unlock();
        return S40_OK;
    }
    if (data == NULL || len > g_ota.image_size - g_ota.written_offset) {
        s40_hal_ota_job_unlock();
        return S40_ERR_ARG;
    }
    if (offset != g_ota.written_offset) {
        s40_hal_ota_job_unlock();
        return S40_ERR_STATE;
    }

    int rc = S40_OK;
    if (g_stage.enabled) {
        if (len > S40_OTA_STAGE_CAP - g_stage.used) {
            s40_hal_ota_job_unlock();
            return S40_ERR_BUSY;
        }
        s40_stage_push(data, len);
    } else {
        rc = s40_write_passive_range(offset, data, len);
        if (rc != S40_OK) {
            g_ota.active = false;
            s40_hal_ota_job_unlock();
            return rc;
        }
    }

    g_ota.running_crc16 = s40_crc16_xmodem_update(g_ota.running_crc16, data, len);
    s40_sha256_update(&g_ota.running_sha256, data, len);
    g_ota.written_offset += len;
    s40_hal_ota_job_unlock();
    return S40_OK;
}

int s40_ota_data_poll(void)
{
    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    if (g_stage.error != S40_OK) {
        const int err = g_stage.error;
        s40_hal_ota_job_unlock();
        return err;
    }
    if (g_stage.used == 0u || g_stage.draining) {
        s40_hal_ota_job_unlock();
        return S40_OK;
    }
    const uint32_t take = s40_stage_pop(g_stage.drain, S40_OTA_POLL_WRITE_BYTES);
    const uint32_t off = g_stage.flushed_offset;
    g_stage.flushed_offset += take;
    g_stage.draining = true;
    s40_hal_ota_job_unlock();

    /* Run SFC erase/write on app_core without blocking BLE ATT writers. */
    const int rc = s40_write_passive_range(off, g_stage.drain, take);

    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    g_stage.draining = false;
    if (rc != S40_OK) {
        g_stage.error = rc;
        g_ota.active = false;
    }
    s40_hal_ota_job_unlock();
    return rc;
}

int s40_ota_finalize_start(void)
{
    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    if (g_bank_job != S40_BANK_JOB_IDLE || g_finalize_result == S40_ERR_BUSY) {
        s40_hal_ota_job_unlock();
        return S40_ERR_BUSY;
    }
    if (g_stage.error != S40_OK) {
        const int err = g_stage.error;
        g_ota.active = false;
        g_finalize_result = err;
        s40_hal_ota_job_unlock();
        return err;
    }
    if (!g_ota.active || g_ota.written_offset != g_ota.image_size) {
        s40_hal_ota_job_unlock();
        return S40_ERR_STATE;
    }

    g_ota.active = false;
    uint8_t digest[32];
    s40_sha256_final(&g_ota.running_sha256, digest);
    if (g_ota.running_crc16 != g_ota.expected_crc16 ||
        memcmp(digest, g_ota.expected_sha256, sizeof(digest)) != 0) {
        g_finalize_result = S40_ERR_CRC;
        s40_hal_ota_job_unlock();
        return S40_ERR_CRC;
    }

    memset(&g_verify, 0, sizeof(g_verify));
    s40_sha256_init(&g_verify.sha);
    g_verify.phase = (g_stage.used > 0u || g_stage.draining)
                         ? S40_VERIFY_FLUSH
                         : S40_VERIFY_PASSIVE;
    g_finalize_result = S40_ERR_BUSY;
    s40_hal_ota_job_unlock();
    return S40_OK;
}

int s40_ota_finalize_status(void)
{
    if (!s40_hal_ota_job_lock()) { return S40_ERR_IO; }
    const int result = g_finalize_result;
    s40_hal_ota_job_unlock();
    return result;
}

bool s40_ota_finalize_is_busy_irqsafe(void)
{
    return g_finalize_result == S40_ERR_BUSY;
}

static void s40_ota_finish(int result)
{
    if (result != S40_OK) {
        s40_log("[OTA] Finalize failed phase=%u rc=%d\n", (unsigned)g_verify.phase, result);
    }
    if (s40_hal_ota_job_lock()) {
        g_finalize_result = result;
        s40_hal_ota_job_unlock();
    }
}

static uint32_t s40_ota_readback_chunk(uint32_t bank_base, uint32_t image_size)
{
    /* Strictly runs after S40_VERIFY_FLUSH confirms g_stage.used == 0 && !g_stage.draining. */
    const uint32_t remaining = image_size - g_verify.offset;
    const uint32_t take = remaining > S40_OTA_VERIFY_CHUNK_BYTES ? S40_OTA_VERIFY_CHUNK_BYTES : remaining;
    const uint32_t address = bank_base + S40_FLASH_BANK_HDR_SIZE + g_verify.offset;
    return s40_hal_flash_read(address, g_stage.buf, take) == S40_OK ? take : 0u;
}

static void s40_ota_verify_passive_chunk(void)
{
    const uint32_t take = s40_ota_readback_chunk(g_ota.passive_bank_base, g_ota.image_size);
    if (take == 0u) {
        s40_ota_finish(S40_ERR_IO);
        return;
    }

    g_verify.raw_crc = s40_crc16_xmodem_update(g_verify.raw_crc, g_stage.buf, take);
    s40_sha256_update(&g_verify.sha, g_stage.buf, take);

    /* Payload encryption restarts every 32 bytes, relative to bank data. */
    for (uint32_t block = 0u; block < take; block += 32u) {
        const uint32_t count = take - block > 32u ? 32u : take - block;
        const uint32_t offset = g_verify.offset + block;
        const uint16_t key = (uint16_t)(S40_CHIP_KEY ^ ((offset >> 2u) & 0xffffu));
        s40_jl_crypt(&g_stage.buf[block], &g_stage.buf[block], count, key);
        g_verify.plain_crc = s40_crc16_xmodem_update(g_verify.plain_crc, &g_stage.buf[block], count);
    }
    g_verify.offset += take;
    if (g_verify.offset == g_ota.image_size) {
        g_verify.phase = S40_VERIFY_SIGNATURE;
    }
}

static int s40_ota_commit_verified_bank(void)
{
    const uint16_t next_seq = (uint16_t)(g_verify.active_header.seq + 1u);
    int rc = s40_tentative_arm_post_ota(g_ota.passive_bank_base, next_seq);
    if (rc != S40_OK) {
        return rc;
    }

    phon_h1000_hdr_t new_hdr;
    memset(&new_hdr, 0xFF, sizeof(new_hdr));
    new_hdr.ecrc = g_ota.expected_crc16;
    new_hdr.seq = next_seq;
    new_hdr.el = g_ota.image_size;
    new_hdr.ed = g_verify.plain_crc;
    const uint8_t *plain = (const uint8_t *)&new_hdr;
    new_hdr.eh = s40_crc16_xmodem(&plain[2], 30u);

    uint8_t enc_h1000[32];
    uint8_t read_h1000[32];
    s40_jl_crypt(enc_h1000, plain, sizeof(enc_h1000), PHON_H1000_JL_CRYPT_KEY);
    if (s40_hal_flash_write(g_ota.passive_bank_base, enc_h1000, sizeof(enc_h1000)) != S40_OK ||
        s40_hal_flash_read(g_ota.passive_bank_base, read_h1000, sizeof(read_h1000)) != S40_OK ||
        memcmp(enc_h1000, read_h1000, sizeof(enc_h1000)) != 0) {
        return S40_ERR_IO;
    }

    s40_log("[OTA] Committed h1000 @0x%06x seq=%u eh=0x%04x\n",
            (unsigned)g_ota.passive_bank_base, (unsigned)next_seq, (unsigned)new_hdr.eh);
    return S40_OK;
}

void s40_ota_finalize_poll(void)
{
    if (s40_ota_finalize_status() != S40_ERR_BUSY) { return; }

    switch (g_verify.phase) {
    case S40_VERIFY_FLUSH: {
        const int rc = s40_ota_data_poll();
        if (rc != S40_OK) {
            s40_ota_finish(rc);
            break;
        }
        if (!s40_hal_ota_job_lock()) {
            s40_ota_finish(S40_ERR_IO);
            break;
        }
        const bool flushed = (g_stage.used == 0u && !g_stage.draining);
        const int err = g_stage.error;
        s40_hal_ota_job_unlock();
        if (err != S40_OK) {
            s40_ota_finish(err);
        } else if (flushed) {
            g_verify.phase = S40_VERIFY_PASSIVE;
        }
        break;
    }

    case S40_VERIFY_PASSIVE:
        s40_ota_verify_passive_chunk();
        break;

    case S40_VERIFY_SIGNATURE: {
        uint8_t digest[32];
        s40_sha256_final(&g_verify.sha, digest);
        if (g_verify.raw_crc != g_ota.expected_crc16 ||
            memcmp(digest, g_ota.expected_sha256, sizeof(digest)) != 0) {
            s40_ota_finish(S40_ERR_CRC);
        } else if (g_ota.has_sig && s40_ota_verify_signature(digest, g_ota.expected_sig) != S40_OK) {
            s40_ota_finish(S40_ERR_SIG);
        } else {
            g_verify.phase = S40_VERIFY_ACTIVE_HEADER;
        }
        break;
    }

    case S40_VERIFY_ACTIVE_HEADER: {
        const int rc = s40_ota_read_h1000_header(s40_ota_get_active_bank_base(), &g_verify.active_header);
        if (rc != S40_OK || g_verify.active_header.seq == UINT16_MAX) {
            s40_ota_finish(rc == S40_OK ? S40_ERR_STATE : rc);
            break;
        }
        g_verify.offset = 0u;
        g_verify.phase = S40_VERIFY_ACTIVE;
        break;
    }

    case S40_VERIFY_ACTIVE: {
        const uint32_t take = s40_ota_readback_chunk(s40_ota_get_active_bank_base(),
                                                    g_verify.active_header.el);
        if (take == 0u) {
            s40_ota_finish(S40_ERR_IO);
            break;
        }
        g_verify.active_crc = s40_crc16_xmodem_update(g_verify.active_crc, g_stage.buf, take);
        g_verify.offset += take;
        if (g_verify.offset == g_verify.active_header.el) {
            if (g_verify.active_crc != g_verify.active_header.ecrc) {
                s40_ota_finish(S40_ERR_CRC);
                break;
            }
            g_verify.phase = S40_VERIFY_COMMIT;
        }
        break;
    }

    case S40_VERIFY_COMMIT:
        s40_ota_finish(s40_ota_commit_verified_bank());
        break;
    }
}

int s40_ota_finalize_and_arm_tentative(void)
{
    int rc = s40_ota_finalize_start();
    if (rc != S40_OK) { return rc; }
    do {
        s40_ota_finalize_poll();
        rc = s40_ota_finalize_status();
    } while (rc == S40_ERR_BUSY);
    return rc;
}
