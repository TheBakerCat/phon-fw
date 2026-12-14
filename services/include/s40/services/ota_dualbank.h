/*
 * Phon S40 Firmware — Dual-Bank NOR OTA & Tentative Boot
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef S40_SERVICES_OTA_DUALBANK_H
#define S40_SERVICES_OTA_DUALBANK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/proto/ota_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Streaming FIPS 180-4 SHA-256 context */
typedef struct {
    uint32_t state[8];
    uint64_t total_bits;
    uint8_t  buf[64];
    uint32_t buf_len;
} s40_sha256_ctx_t;

/* Cipher, CRC16-XMODEM, SHA-256 & ECDSA P-256 helpers (ota_crypto.c) */
uint16_t s40_crc16_xmodem_update(uint16_t crc, const uint8_t *data, size_t len);
uint16_t s40_crc16_xmodem(const uint8_t *data, size_t len);
void s40_jl_crypt(uint8_t *out, const uint8_t *in, size_t len, uint16_t key);
void s40_sha256_init(s40_sha256_ctx_t *ctx);
void s40_sha256_update(s40_sha256_ctx_t *ctx, const uint8_t *data, size_t len);
void s40_sha256_final(s40_sha256_ctx_t *ctx, uint8_t out_digest[32]);
void s40_sha256_compute(const uint8_t *data, size_t len, uint8_t out_digest[32]);
/* OTA rejects signatures until a trusted P-256 public key is configured.
 * The packer's published development key is not a trusted release key. */
void s40_ota_set_public_key(const uint8_t pubkey_xy[64]);
/* Unsigned updates are disabled by default; opt-out is for development only. */
void s40_ota_set_require_signature(bool require_sig);
bool s40_ota_is_signature_required(void);
bool s40_ota_sig_has_nonzero(const uint8_t sig64[64]);
int s40_ota_verify_signature(const uint8_t hash32[32], const uint8_t sig64[64]);

/* Dual-Bank NOR OTA Engine (ota_dualbank.c) */
uint32_t s40_ota_get_active_bank_base(void);
uint32_t s40_ota_get_passive_bank_base(void);
void s40_ota_get_bank_status(uint8_t *out_active_bank, bool *out_b1_valid, bool *out_b2_valid,
                             uint16_t *out_b1_seq, uint16_t *out_b2_seq);
int s40_ota_switch_to_bank(uint8_t target_bank);
int s40_ota_read_h1000_header(uint32_t bank_base, phon_h1000_hdr_t *out_dec_hdr);
bool s40_ota_read_and_validate_h1000(uint32_t bank_base, phon_h1000_hdr_t *out_dec_hdr);
bool s40_ota_validate_rollback_bank(uint32_t bank_base);
int s40_ota_reserve_rollback(void);
void s40_ota_release_bank(void);
int s40_ota_begin(uint32_t image_size, uint32_t expected_crc16,
                  const uint8_t sha256[32], const uint8_t ecdsa_sig[64]);
void s40_ota_set_staged_writes(bool enabled);
int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len);
int s40_ota_data_poll(void);
int s40_ota_finalize_start(void);
int s40_ota_finalize_status(void);
bool s40_ota_finalize_is_busy_irqsafe(void);
void s40_ota_finalize_poll(void);
/* Synchronous compatibility entry point for callers outside the BLE task. */
int s40_ota_finalize_and_arm_tentative(void);

/* Tentative Boot Guard & XIP-Safe Rollback (tentative_boot.c) */
int s40_tentative_arm_post_ota(uint32_t target_bank_base, uint16_t target_seq);
bool s40_tentative_is_pending(void);
bool s40_tentative_boot_in_window(void);
int s40_tentative_check_ota_allowed(void);
int s40_tentative_confirm_running_bank(void);
int s40_tentative_early_boot_guard(void);
int s40_tentative_check_timeout(uint32_t elapsed_boot_ms);
int s40_tentative_clear_stale_for_bank(uint32_t target_bank_base);
int s40_ota_force_rollback(void);

#ifdef __cplusplus
}
#endif

#endif /* S40_SERVICES_OTA_DUALBANK_H */
