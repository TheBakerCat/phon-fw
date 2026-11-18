/*
 * Haylou S40 Clean-Slate Open Firmware — Deblobbed Dual-Bank NOR OTA Engine
 *
 * Streams ciphertext into passive bank (+32B past h1000), performs incremental
 * and full TOCTOU-free NOR readback CRC16-XMODEM + SHA-256 + ECDSA P-256
 * verification, arms 0x1F3000 tentative guard, and commits jl_crypt(0xFFFF) h1000.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/ota_dualbank.h"
#include "s40/services/usb_console.h"
#include "s40/bsp/board_pins.h"
#include "s40/hal/flash.h"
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

bool s40_ota_read_and_validate_h1000(uint32_t bank_base, s40_h1000_hdr_t *out_dec_hdr)
{
    uint8_t enc_raw[32];
    uint8_t dec_raw[32];
    if (s40_hal_flash_read(bank_base, enc_raw, 32u) != 0) {
        return false;
    }

    s40_jl_crypt(dec_raw, enc_raw, 32u, S40_H1000_JL_CRYPT_KEY);
    s40_h1000_hdr_t hdr;
    memcpy(&hdr, dec_raw, sizeof(hdr));
    if (out_dec_hdr != NULL) {
        *out_dec_hdr = hdr;
    }

    if (hdr.eh != s40_crc16_xmodem(&dec_raw[2], 30u)) {
        return false;
    }
    if (hdr.el == 0u || hdr.el > S40_FLASH_BANK_MAX_PAYLOAD) {
        return false;
    }

    uint16_t crc = 0x0000u;
    uint32_t rem = hdr.el;
    uint32_t off = bank_base + S40_FLASH_BANK_HDR_SIZE;
    static uint8_t s_verify_chunk[256];
    while (rem > 0u) {
        uint32_t take = (rem > sizeof(s_verify_chunk)) ? (uint32_t)sizeof(s_verify_chunk) : rem;
        if (s40_hal_flash_read(off, s_verify_chunk, take) != 0) {
            return false;
        }
        crc = s40_crc16_xmodem_update(crc, s_verify_chunk, take);
        off += take;
        rem -= take;
    }
    return crc == hdr.ecrc;
}

int s40_ota_begin(uint32_t image_size, uint32_t expected_crc16,
                  const uint8_t sha256[32], const uint8_t ecdsa_sig[64])
{
    memset(&g_ota, 0, sizeof(g_ota));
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

    uint32_t passive_base = s40_ota_get_passive_bank_base();
    int rc = s40_erase_passive_sector_checked(passive_base);
    if (rc != S40_OK) {
        return rc;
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

int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (!g_ota.active) {
        return S40_ERR_STATE;
    }
    if (len == 0u) {
        return S40_OK;
    }
    if (data == NULL || len > g_ota.image_size - g_ota.written_offset) {
        return S40_ERR_ARG;
    }
    if (offset != g_ota.written_offset) {
        return S40_ERR_STATE;
    }

    uint32_t dst_addr = g_ota.passive_bank_base + S40_FLASH_BANK_HDR_SIZE + offset;
    uint32_t end_addr = dst_addr + len;
    while (g_ota.erased_end_addr < end_addr) {
        int rc = s40_erase_passive_sector_checked(g_ota.erased_end_addr);
        if (rc != S40_OK) {
            g_ota.active = false;
            return rc;
        }
        g_ota.erased_end_addr += S40_FLASH_SECTOR_SIZE;
    }

    if (dst_addr >= S40_FLASH_TENTATIVE_META_ADDR ||
        len > S40_FLASH_TENTATIVE_META_ADDR - dst_addr ||
        s40_hal_flash_write(dst_addr, data, len) != 0) {
        g_ota.active = false;
        return S40_ERR_IO;
    }

    g_ota.running_crc16 = s40_crc16_xmodem_update(g_ota.running_crc16, data, len);
    s40_sha256_update(&g_ota.running_sha256, data, len);
    g_ota.written_offset += len;
    return S40_OK;
}

int s40_ota_finalize_and_arm_tentative(void)
{
    if (!g_ota.active || g_ota.written_offset != g_ota.image_size) {
        return S40_ERR_STATE;
    }

    uint8_t stream_sha256[32];
    s40_sha256_ctx_t stream_ctx = g_ota.running_sha256;
    s40_sha256_final(&stream_ctx, stream_sha256);
    if (g_ota.running_crc16 != g_ota.expected_crc16 ||
        memcmp(stream_sha256, g_ota.expected_sha256, 32u) != 0) {
        g_ota.active = false;
        return S40_ERR_CRC;
    }

    uint16_t rb_crc16 = 0x0000u;
    static s40_sha256_ctx_t s_rb_sha;
    s40_sha256_init(&s_rb_sha);
    static uint8_t s_rb_buf[256];
    uint32_t rem = g_ota.image_size;
    uint32_t addr = g_ota.passive_bank_base + S40_FLASH_BANK_HDR_SIZE;
    while (rem > 0u) {
        uint32_t take = (rem > sizeof(s_rb_buf)) ? (uint32_t)sizeof(s_rb_buf) : rem;
        if (s40_hal_flash_read(addr, s_rb_buf, take) != 0) {
            g_ota.active = false;
            return S40_ERR_IO;
        }
        rb_crc16 = s40_crc16_xmodem_update(rb_crc16, s_rb_buf, take);
        s40_sha256_update(&s_rb_sha, s_rb_buf, take);
        addr += take;
        rem -= take;
    }

    uint8_t rb_sha256[32];
    s40_sha256_final(&s_rb_sha, rb_sha256);
    if (rb_crc16 != g_ota.expected_crc16 ||
        memcmp(rb_sha256, g_ota.expected_sha256, 32u) != 0) {
        g_ota.active = false;
        return S40_ERR_CRC;
    }
    if (g_ota.has_sig && s40_ota_verify_signature(rb_sha256, g_ota.expected_sig) != S40_OK) {
        g_ota.active = false;
        return S40_ERR_SIG;
    }

    s40_h1000_hdr_t active_hdr;
    uint16_t active_seq = s40_ota_read_and_validate_h1000(s40_ota_get_active_bank_base(), &active_hdr)
                              ? active_hdr.seq
                              : 0u;
    uint16_t next_seq = (uint16_t)(active_seq + 1u);

    int trc = s40_tentative_arm_post_ota(g_ota.passive_bank_base, next_seq);
    if (trc != S40_OK) {
        g_ota.active = false;
        return trc;
    }

    s40_h1000_hdr_t new_hdr;
    memset(&new_hdr, 0xFF, sizeof(new_hdr));
    new_hdr.ecrc = g_ota.expected_crc16;
    new_hdr.seq  = next_seq;
    new_hdr.el   = g_ota.image_size;
    const uint8_t *plain = (const uint8_t *)&new_hdr;
    new_hdr.ed = s40_crc16_xmodem(&plain[4], 28u);
    new_hdr.eh = s40_crc16_xmodem(&plain[2], 30u);

    uint8_t enc_h1000[32];
    s40_jl_crypt(enc_h1000, plain, 32u, S40_H1000_JL_CRYPT_KEY);
    int hrc = s40_hal_flash_write(g_ota.passive_bank_base, enc_h1000, 32u);
    g_ota.active = false;
    if (hrc != 0) {
        return S40_ERR_IO;
    }

    s40_log("[OTA] Committed h1000 @0x%06x seq=%u eh=0x%04x\n",
            (unsigned)g_ota.passive_bank_base, (unsigned)next_seq, (unsigned)new_hdr.eh);
    return S40_OK;
}
