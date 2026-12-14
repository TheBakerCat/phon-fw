#ifndef PHON_UTIL_CRYPTO_H
#define PHON_UTIL_CRYPTO_H

/*
 * R5a Open Freestanding C11 Cryptographic Primitives
 *
 * Zero SDK headers, zero heap, zero static .bss, stack < 384 B on pi32v2.
 * Provides:
 *   - AES-128 block cipher (FIPS 197)
 *   - AES-128-CMAC (RFC 4493 / Bluetooth Core Spec)
 *   - AES-128-CCM AEAD (RFC 3610 / Bluetooth Core Spec)
 *   - SHA-256 (FIPS 180-4) & HMAC-SHA-256 (RFC 4231)
 *   - NIST P-256 (secp256r1) public key validation, keygen, ECDH & ECDSA verify
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t rk[176]; /* 11 round keys * 16 bytes */
} phon_aes128_ctx_t;

void phon_aes128_init(phon_aes128_ctx_t *ctx, const uint8_t key[16]);
void phon_aes128_encrypt_block(const phon_aes128_ctx_t *ctx,
                              const uint8_t in[16],
                              uint8_t out[16]);
void phon_aes128_decrypt_block(const phon_aes128_ctx_t *ctx,
                              const uint8_t in[16],
                              uint8_t out[16]);

void phon_aes128_cmac(const uint8_t key[16],
                     const uint8_t *msg,
                     size_t msg_len,
                     uint8_t out_mac[16]);

/*
 * AES-128-CCM (RFC 3610):
 *   nonce_len: 7..13 bytes (typically 13 for Bluetooth LE / 12 for general AEAD)
 *   tag_len:   4, 6, 8, 10, 12, 14, or 16 bytes
 *   Returns 0 on success, -1 on invalid arguments or authentication tag mismatch.
 */
int phon_aes128_ccm_encrypt(const uint8_t key[16],
                           const uint8_t *nonce, size_t nonce_len,
                           const uint8_t *aad, size_t aad_len,
                           const uint8_t *plain, size_t len,
                           uint8_t *cipher,
                           uint8_t *tag, size_t tag_len);

int phon_aes128_ccm_decrypt(const uint8_t key[16],
                           const uint8_t *nonce, size_t nonce_len,
                           const uint8_t *aad, size_t aad_len,
                           const uint8_t *cipher, size_t len,
                           const uint8_t *tag, size_t tag_len,
                           uint8_t *plain);

/*
 * Bluetooth LE Link-Layer AES-128-CCM (Bluetooth Core Spec Vol 6 Part E §2.1):
 *   ble_key:    16-byte session key SK in BLE LSB-first order (key[0]=LSO .. key[15]=MSO)
 *   nonce:      13-byte CCM nonce (pktCtr[0..3], pktCtr[4]|(dir<<7), IV[0..7])
 *   header:     optional AAD bytes (1-byte masked LL header when header_len==1)
 *   in / out:   len payload bytes (may be NULL when len==0)
 *   tag_out:    16-byte full CBC-MAC ^ S0 output (BLE 4-byte MIC is tag_out[0..3])
 *   decrypt:    false = encrypt (in=pt -> out=ct), true = decrypt (in=ct -> out=pt)
 *   Returns 0 on success, -1 on invalid parameters.
 */
int phon_aes128_ccm_ble(const uint8_t ble_key[16],
                       const uint8_t nonce[13],
                       const uint8_t *header, size_t header_len,
                       const uint8_t *in, uint8_t *out, size_t len,
                       uint8_t tag_out[16], size_t tag_len,
                       bool decrypt);

typedef struct {
    uint32_t state[8];
    uint64_t total_bits;
    uint8_t  buf[64];
    size_t   buf_len;
} phon_crypto_sha256_ctx_t;

void phon_crypto_sha256_init(phon_crypto_sha256_ctx_t *ctx);
void phon_crypto_sha256_update(phon_crypto_sha256_ctx_t *ctx, const uint8_t *data, size_t len);
void phon_crypto_sha256_final(phon_crypto_sha256_ctx_t *ctx, uint8_t digest[32]);
void phon_crypto_sha256_compute(const uint8_t *data, size_t len, uint8_t digest[32]);

void phon_hmac_sha256(const uint8_t *key, size_t key_len,
                     const uint8_t *msg, size_t msg_len,
                     uint8_t out_mac[32]);

/*
 * NIST P-256 (secp256r1) — big-endian byte arrays (pubkey64 = X[32] || Y[32],
 * sig64 = r[32] || s[32], priv32 = d[32]).
 * Returns true on success / valid signature, false otherwise.
 */
bool phon_p256_valid_pubkey(const uint8_t pubkey64[64]);
bool phon_p256_compute_pubkey(const uint8_t priv32[32], uint8_t out_pub64[64]);
bool phon_p256_ecdh(const uint8_t peer_pub64[64],
                   const uint8_t priv32[32],
                   uint8_t out_secret32[32]);
bool phon_p256_ecdsa_verify(const uint8_t pubkey64[64],
                           const uint8_t hash32[32],
                           const uint8_t sig64[64]);

/*
 * NIST P-192 (secp192r1) — big-endian byte arrays (pubkey48 = X[24] || Y[24],
 * priv24 = d[24]). Returns true on success / valid point.
 */
bool phon_p192_valid_pubkey(const uint8_t pubkey48[48]);
bool phon_p192_compute_pubkey(const uint8_t priv24[24], uint8_t out_pub48[48]);
bool phon_p192_ecdh(const uint8_t peer_pub48[48],
                   const uint8_t priv24[24],
                   uint8_t out_secret24[24]);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_CRYPTO_H */
