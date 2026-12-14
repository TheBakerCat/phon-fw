/*
 * R5a Open Freestanding C11 Cryptographic Primitives
 * AES-128 / CMAC / CCM, SHA-256 / HMAC-SHA-256, NIST P-256 ECDH & ECDSA Verify
 */

#include "phon/util/crypto.h"

#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define PHON_CRYPTO_NOINLINE __attribute__((noinline))
#else
#define PHON_CRYPTO_NOINLINE
#endif

/* =========================================================================
 * 1. AES-128 (FIPS 197)
 * ========================================================================= */

static const uint8_t k_sbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static const uint8_t k_inv_sbox[256] = {
    0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
    0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
    0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
    0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
    0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
    0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
    0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
    0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
    0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
    0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
    0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
    0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
    0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
    0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
    0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
    0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d
};

static const uint8_t k_rcon[10] = {
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1b, 0x36
};

static inline uint8_t gf_xtime(uint8_t x)
{
    return (uint8_t)((x << 1) ^ ((x & 0x80u) ? 0x1bu : 0x00u));
}

static inline uint8_t gf_mul(uint8_t a, uint8_t b)
{
    uint8_t p = 0u;
    for (int i = 0; i < 8; i++) {
        if (b & 1u) { p ^= a; }
        a = gf_xtime(a);
        b >>= 1;
    }
    return p;
}

void phon_aes128_init(phon_aes128_ctx_t *ctx, const uint8_t key[16])
{
    memcpy(ctx->rk, key, 16u);
    for (uint32_t r = 0u; r < 10u; r++) {
        const uint8_t *prev = &ctx->rk[r * 16u];
        uint8_t *cur = &ctx->rk[(r + 1u) * 16u];
        cur[0] = (uint8_t)(prev[0] ^ k_sbox[prev[13]] ^ k_rcon[r]);
        cur[1] = (uint8_t)(prev[1] ^ k_sbox[prev[14]]);
        cur[2] = (uint8_t)(prev[2] ^ k_sbox[prev[15]]);
        cur[3] = (uint8_t)(prev[3] ^ k_sbox[prev[12]]);
        for (uint32_t i = 4u; i < 16u; i++) {
            cur[i] = (uint8_t)(prev[i] ^ cur[i - 4u]);
        }
    }
}

static void add_round_key(uint8_t s[16], const uint8_t *rk)
{
    for (uint32_t i = 0u; i < 16u; i++) {
        s[i] ^= rk[i];
    }
}

void phon_aes128_encrypt_block(const phon_aes128_ctx_t *ctx,
                              const uint8_t in[16],
                              uint8_t out[16])
{
    uint8_t s[16];
    memcpy(s, in, 16u);
    add_round_key(s, &ctx->rk[0]);

    for (uint32_t r = 1u; r <= 10u; r++) {
        for (uint32_t i = 0u; i < 16u; i++) { s[i] = k_sbox[s[i]]; }
        /* ShiftRows */
        uint8_t t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t;
        t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;

        if (r < 10u) {
            for (uint32_t c = 0u; c < 16u; c += 4u) {
                uint8_t a0 = s[c], a1 = s[c + 1u], a2 = s[c + 2u], a3 = s[c + 3u];
                uint8_t xr = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
                s[c]      ^= (uint8_t)(xr ^ gf_xtime((uint8_t)(a0 ^ a1)));
                s[c + 1u] ^= (uint8_t)(xr ^ gf_xtime((uint8_t)(a1 ^ a2)));
                s[c + 2u] ^= (uint8_t)(xr ^ gf_xtime((uint8_t)(a2 ^ a3)));
                s[c + 3u] ^= (uint8_t)(xr ^ gf_xtime((uint8_t)(a3 ^ a0)));
            }
        }
        add_round_key(s, &ctx->rk[r * 16u]);
    }
    memcpy(out, s, 16u);
}

void phon_aes128_decrypt_block(const phon_aes128_ctx_t *ctx,
                              const uint8_t in[16],
                              uint8_t out[16])
{
    uint8_t s[16];
    memcpy(s, in, 16u);
    add_round_key(s, &ctx->rk[160]);

    for (int r = 9; r >= 0; r--) {
        /* InvShiftRows */
        uint8_t t = s[13]; s[13] = s[9]; s[9] = s[5]; s[5] = s[1]; s[1] = t;
        t = s[2]; s[2] = s[10]; s[10] = t;
        t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[3]; s[3] = s[7]; s[7] = s[11]; s[11] = s[15]; s[15] = t;

        for (uint32_t i = 0u; i < 16u; i++) { s[i] = k_inv_sbox[s[i]]; }
        add_round_key(s, &ctx->rk[(uint32_t)r * 16u]);

        if (r > 0) {
            for (uint32_t c = 0u; c < 16u; c += 4u) {
                uint8_t a0 = s[c], a1 = s[c + 1u], a2 = s[c + 2u], a3 = s[c + 3u];
                s[c]      = (uint8_t)(gf_mul(a0, 14u) ^ gf_mul(a1, 11u) ^ gf_mul(a2, 13u) ^ gf_mul(a3, 9u));
                s[c + 1u] = (uint8_t)(gf_mul(a0, 9u)  ^ gf_mul(a1, 14u) ^ gf_mul(a2, 11u) ^ gf_mul(a3, 13u));
                s[c + 2u] = (uint8_t)(gf_mul(a0, 13u) ^ gf_mul(a1, 9u)  ^ gf_mul(a2, 14u) ^ gf_mul(a3, 11u));
                s[c + 3u] = (uint8_t)(gf_mul(a0, 11u) ^ gf_mul(a1, 13u) ^ gf_mul(a2, 9u)  ^ gf_mul(a3, 14u));
            }
        }
    }
    memcpy(out, s, 16u);
}

/* =========================================================================
 * 2. AES-128-CMAC (RFC 4493)
 * ========================================================================= */

static void cmac_left_shift(const uint8_t in[16], uint8_t out[16])
{
    uint8_t carry = 0u;
    for (int i = 15; i >= 0; i--) {
        uint8_t b = in[i];
        out[i] = (uint8_t)((b << 1) | carry);
        carry = (uint8_t)((b >> 7) & 1u);
    }
}

void phon_aes128_cmac(const uint8_t key[16],
                     const uint8_t *msg,
                     size_t msg_len,
                     uint8_t out_mac[16])
{
    phon_aes128_ctx_t aes;
    phon_aes128_init(&aes, key);

    uint8_t zero[16] = {0};
    uint8_t l[16], k1[16], k2[16];
    phon_aes128_encrypt_block(&aes, zero, l);

    cmac_left_shift(l, k1);
    if (l[0] & 0x80u) { k1[15] ^= 0x87u; }
    cmac_left_shift(k1, k2);
    if (k1[0] & 0x80u) { k2[15] ^= 0x87u; }

    size_t n_blocks = (msg_len + 15u) / 16u;
    bool complete = (msg_len > 0u) && ((msg_len & 15u) == 0u);
    if (n_blocks == 0u) {
        n_blocks = 1u;
        complete = false;
    }

    uint8_t x[16] = {0};
    uint8_t y[16];
    for (size_t b = 0u; b + 1u < n_blocks; b++) {
        for (size_t i = 0u; i < 16u; i++) { y[i] = (uint8_t)(x[i] ^ msg[(b * 16u) + i]); }
        phon_aes128_encrypt_block(&aes, y, x);
    }

    uint8_t last[16];
    memset(last, 0, sizeof(last));
    const size_t last_off = (n_blocks - 1u) * 16u;
    if (complete) {
        for (size_t i = 0u; i < 16u; i++) { last[i] = (uint8_t)(msg[last_off + i] ^ k1[i]); }
    } else {
        const size_t rem = msg_len - last_off;
        if (rem > 0u && msg != NULL) { memcpy(last, msg + last_off, rem); }
        last[rem] = 0x80u;
        for (size_t i = 0u; i < 16u; i++) { last[i] ^= k2[i]; }
    }
    for (size_t i = 0u; i < 16u; i++) { y[i] = (uint8_t)(x[i] ^ last[i]); }
    phon_aes128_encrypt_block(&aes, y, out_mac);
}

/* =========================================================================
 * 3. AES-128-CCM (RFC 3610)
 * ========================================================================= */

static bool ccm_valid_params(size_t nonce_len, size_t tag_len, size_t len)
{
    if (nonce_len < 7u || nonce_len > 13u) { return false; }
    if (tag_len < 4u || tag_len > 16u || (tag_len & 1u) != 0u) { return false; }
    const size_t q = 15u - nonce_len;
    if (q < 4u && (len >= (1ULL << (8u * q)))) { return false; }
    return true;
}

static void ccm_compute_cbc_mac(const phon_aes128_ctx_t *aes,
                                const uint8_t *nonce, size_t nonce_len,
                                const uint8_t *aad, size_t aad_len,
                                const uint8_t *plain, size_t len,
                                size_t tag_len, uint8_t x[16])
{
    const size_t q = 15u - nonce_len;
    uint8_t b0[16];
    memset(b0, 0, sizeof(b0));
    b0[0] = (uint8_t)(((aad_len > 0u) ? 0x40u : 0x00u) |
                      (((tag_len - 2u) / 2u) << 3) |
                      (q - 1u));
    memcpy(&b0[1], nonce, nonce_len);
    size_t tmp_len = len;
    for (size_t i = 0u; i < q; i++) {
        b0[15u - i] = (uint8_t)(tmp_len & 0xFFu);
        tmp_len >>= 8;
    }
    phon_aes128_encrypt_block(aes, b0, x);

    if (aad_len > 0u) {
        uint8_t blk[16];
        size_t pos = 0u;
        size_t idx = 0u;
        memset(blk, 0, sizeof(blk));
        if (aad_len < 0xFF00u) {
            blk[0] = (uint8_t)(aad_len >> 8);
            blk[1] = (uint8_t)(aad_len & 0xFFu);
            idx = 2u;
        } else {
            blk[0] = 0xFFu; blk[1] = 0xFEu;
            blk[2] = (uint8_t)((aad_len >> 24) & 0xFFu);
            blk[3] = (uint8_t)((aad_len >> 16) & 0xFFu);
            blk[4] = (uint8_t)((aad_len >> 8) & 0xFFu);
            blk[5] = (uint8_t)(aad_len & 0xFFu);
            idx = 6u;
        }
        while (pos < aad_len) {
            size_t take = 16u - idx;
            if (take > aad_len - pos) { take = aad_len - pos; }
            memcpy(&blk[idx], aad + pos, take);
            pos += take;
            idx += take;
            for (size_t i = 0u; i < 16u; i++) { x[i] ^= blk[i]; }
            phon_aes128_encrypt_block(aes, x, x);
            memset(blk, 0, sizeof(blk));
            idx = 0u;
        }
    }

    for (size_t off = 0u; off < len; off += 16u) {
        size_t take = (len - off >= 16u) ? 16u : (len - off);
        for (size_t i = 0u; i < take; i++) { x[i] ^= plain[off + i]; }
        phon_aes128_encrypt_block(aes, x, x);
    }
}

static void ccm_ctr_crypt(const phon_aes128_ctx_t *aes,
                          const uint8_t *nonce, size_t nonce_len,
                          const uint8_t *in, uint8_t *out, size_t len,
                          uint8_t s0[16])
{
    const size_t q = 15u - nonce_len;
    uint8_t ctr[16];
    memset(ctr, 0, sizeof(ctr));
    ctr[0] = (uint8_t)(q - 1u);
    memcpy(&ctr[1], nonce, nonce_len);
    phon_aes128_encrypt_block(aes, ctr, s0);

    uint32_t blk_idx = 1u;
    uint8_t ks[16];
    for (size_t off = 0u; off < len; off += 16u, blk_idx++) {
        uint32_t c = blk_idx;
        for (size_t i = 0u; i < q; i++) {
            ctr[15u - i] = (uint8_t)(c & 0xFFu);
            c >>= 8;
        }
        phon_aes128_encrypt_block(aes, ctr, ks);
        size_t take = (len - off >= 16u) ? 16u : (len - off);
        for (size_t i = 0u; i < take; i++) {
            out[off + i] = (uint8_t)(in[off + i] ^ ks[i]);
        }
    }
}

int phon_aes128_ccm_encrypt(const uint8_t key[16],
                           const uint8_t *nonce, size_t nonce_len,
                           const uint8_t *aad, size_t aad_len,
                           const uint8_t *plain, size_t len,
                           uint8_t *cipher,
                           uint8_t *tag, size_t tag_len)
{
    if (key == NULL || nonce == NULL || tag == NULL ||
        (len > 0u && (plain == NULL || cipher == NULL)) ||
        (aad_len > 0u && aad == NULL) ||
        !ccm_valid_params(nonce_len, tag_len, len)) {
        return -1;
    }
    phon_aes128_ctx_t aes;
    phon_aes128_init(&aes, key);

    uint8_t mac[16], s0[16];
    ccm_compute_cbc_mac(&aes, nonce, nonce_len, aad, aad_len, plain, len, tag_len, mac);
    ccm_ctr_crypt(&aes, nonce, nonce_len, plain, cipher, len, s0);
    for (size_t i = 0u; i < tag_len; i++) {
        tag[i] = (uint8_t)(mac[i] ^ s0[i]);
    }
    return 0;
}

int phon_aes128_ccm_decrypt(const uint8_t key[16],
                           const uint8_t *nonce, size_t nonce_len,
                           const uint8_t *aad, size_t aad_len,
                           const uint8_t *cipher, size_t len,
                           const uint8_t *tag, size_t tag_len,
                           uint8_t *plain)
{
    if (key == NULL || nonce == NULL || tag == NULL ||
        (len > 0u && (plain == NULL || cipher == NULL)) ||
        (aad_len > 0u && aad == NULL) ||
        !ccm_valid_params(nonce_len, tag_len, len)) {
        return -1;
    }
    phon_aes128_ctx_t aes;
    phon_aes128_init(&aes, key);

    uint8_t mac[16], s0[16];
    ccm_ctr_crypt(&aes, nonce, nonce_len, cipher, plain, len, s0);
    ccm_compute_cbc_mac(&aes, nonce, nonce_len, aad, aad_len, plain, len, tag_len, mac);

    uint8_t diff = 0u;
    for (size_t i = 0u; i < tag_len; i++) {
        diff |= (uint8_t)((mac[i] ^ s0[i]) ^ tag[i]);
    }
    if (diff != 0u) {
        if (len > 0u) { memset(plain, 0, len); }
        return -1;
    }
    return 0;
}

int phon_aes128_ccm_ble(const uint8_t ble_key[16],
                       const uint8_t nonce[13],
                       const uint8_t *header, size_t header_len,
                       const uint8_t *in, uint8_t *out, size_t len,
                       uint8_t tag_out[16], size_t tag_len,
                       bool decrypt)
{
    if (ble_key == NULL || nonce == NULL || tag_out == NULL ||
        (len > 0u && (in == NULL || out == NULL)) ||
        (header_len > 0u && header == NULL) ||
        !ccm_valid_params(13u, tag_len, len)) {
        return -1;
    }

    uint8_t nist_key[16];
    for (size_t i = 0u; i < 16u; i++) {
        nist_key[i] = ble_key[15u - i];
    }

    phon_aes128_ctx_t aes;
    phon_aes128_init(&aes, nist_key);

    uint8_t mac[16], s0[16];
    if (!decrypt) {
        ccm_compute_cbc_mac(&aes, nonce, 13u, header, header_len, in, len, tag_len, mac);
        ccm_ctr_crypt(&aes, nonce, 13u, in, out, len, s0);
    } else {
        ccm_ctr_crypt(&aes, nonce, 13u, in, out, len, s0);
        ccm_compute_cbc_mac(&aes, nonce, 13u, header, header_len, out, len, tag_len, mac);
    }
    for (size_t i = 0u; i < 16u; i++) {
        tag_out[i] = (uint8_t)(mac[i] ^ s0[i]);
    }
    return 0;
}

/* =========================================================================
 * 4. SHA-256 (FIPS 180-4) & HMAC-SHA-256 (RFC 4231)
 * ========================================================================= */

static const uint32_t k_sha256_k[64] = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
};

static inline uint32_t rotr32(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

static PHON_CRYPTO_NOINLINE void sha256_block(uint32_t st[8], const uint8_t blk[64])
{
    uint32_t w[16];
    for (uint32_t i = 0u; i < 16u; i++) {
        w[i] = ((uint32_t)blk[i * 4u] << 24) | ((uint32_t)blk[i * 4u + 1u] << 16) |
               ((uint32_t)blk[i * 4u + 2u] << 8) | (uint32_t)blk[i * 4u + 3u];
    }
    uint32_t a = st[0], b = st[1], c = st[2], d = st[3];
    uint32_t e = st[4], f = st[5], g = st[6], h = st[7];
    for (uint32_t i = 0u; i < 64u; i++) {
        uint32_t wi;
        if (i < 16u) {
            wi = w[i];
        } else {
            uint32_t s0 = rotr32(w[(i + 1u) & 15u], 7u) ^ rotr32(w[(i + 1u) & 15u], 18u) ^ (w[(i + 1u) & 15u] >> 3);
            uint32_t s1 = rotr32(w[(i + 14u) & 15u], 17u) ^ rotr32(w[(i + 14u) & 15u], 19u) ^ (w[(i + 14u) & 15u] >> 10);
            wi = w[i & 15u] = w[i & 15u] + s0 + w[(i + 9u) & 15u] + s1;
        }
        uint32_t S1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + k_sha256_k[i] + wi;
        uint32_t S0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }
    st[0] += a; st[1] += b; st[2] += c; st[3] += d;
    st[4] += e; st[5] += f; st[6] += g; st[7] += h;
}

void phon_crypto_sha256_init(phon_crypto_sha256_ctx_t *ctx)
{
    ctx->state[0] = 0x6a09e667u; ctx->state[1] = 0xbb67ae85u;
    ctx->state[2] = 0x3c6ef372u; ctx->state[3] = 0xa54ff53au;
    ctx->state[4] = 0x510e527fu; ctx->state[5] = 0x9b05688cu;
    ctx->state[6] = 0x1f83d9abu; ctx->state[7] = 0x5be0cd19u;
    ctx->total_bits = 0u;
    ctx->buf_len = 0u;
}

void phon_crypto_sha256_update(phon_crypto_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (len == 0u || data == NULL) { return; }
    ctx->total_bits += (uint64_t)len * 8u;
    size_t idx = 0u;
    if (ctx->buf_len > 0u) {
        size_t take = 64u - ctx->buf_len;
        if (take > len) { take = len; }
        memcpy(&ctx->buf[ctx->buf_len], data, take);
        ctx->buf_len += take;
        idx += take;
        if (ctx->buf_len == 64u) {
            sha256_block(ctx->state, ctx->buf);
            ctx->buf_len = 0u;
        }
    }
    while (idx + 64u <= len) {
        sha256_block(ctx->state, &data[idx]);
        idx += 64u;
    }
    if (idx < len) {
        ctx->buf_len = len - idx;
        memcpy(ctx->buf, &data[idx], ctx->buf_len);
    }
}

void phon_crypto_sha256_final(phon_crypto_sha256_ctx_t *ctx, uint8_t digest[32])
{
    ctx->buf[ctx->buf_len++] = 0x80u;
    if (ctx->buf_len > 56u) {
        memset(&ctx->buf[ctx->buf_len], 0, 64u - ctx->buf_len);
        sha256_block(ctx->state, ctx->buf);
        ctx->buf_len = 0u;
    }
    memset(&ctx->buf[ctx->buf_len], 0, 56u - ctx->buf_len);
    for (int i = 0; i < 8; i++) {
        ctx->buf[56 + i] = (uint8_t)(ctx->total_bits >> (56 - (i * 8)));
    }
    sha256_block(ctx->state, ctx->buf);
    for (int i = 0; i < 8; i++) {
        digest[i * 4 + 0] = (uint8_t)(ctx->state[i] >> 24);
        digest[i * 4 + 1] = (uint8_t)(ctx->state[i] >> 16);
        digest[i * 4 + 2] = (uint8_t)(ctx->state[i] >> 8);
        digest[i * 4 + 3] = (uint8_t)(ctx->state[i]);
    }
}

void phon_crypto_sha256_compute(const uint8_t *data, size_t len, uint8_t digest[32])
{
    phon_crypto_sha256_ctx_t ctx;
    phon_crypto_sha256_init(&ctx);
    phon_crypto_sha256_update(&ctx, data, len);
    phon_crypto_sha256_final(&ctx, digest);
}

void phon_hmac_sha256(const uint8_t *key, size_t key_len,
                     const uint8_t *msg, size_t msg_len,
                     uint8_t out_mac[32])
{
    uint8_t kblk[64];
    memset(kblk, 0, sizeof(kblk));
    if (key_len > 64u) {
        phon_crypto_sha256_compute(key, key_len, kblk);
    } else if (key_len > 0u && key != NULL) {
        memcpy(kblk, key, key_len);
    }

    uint8_t pad[64];
    for (size_t i = 0u; i < 64u; i++) { pad[i] = (uint8_t)(kblk[i] ^ 0x36u); }
    phon_crypto_sha256_ctx_t ctx;
    phon_crypto_sha256_init(&ctx);
    phon_crypto_sha256_update(&ctx, pad, 64u);
    phon_crypto_sha256_update(&ctx, msg, msg_len);
    uint8_t inner[32];
    phon_crypto_sha256_final(&ctx, inner);

    for (size_t i = 0u; i < 64u; i++) { pad[i] = (uint8_t)(kblk[i] ^ 0x5cu); }
    phon_crypto_sha256_init(&ctx);
    phon_crypto_sha256_update(&ctx, pad, 64u);
    phon_crypto_sha256_update(&ctx, inner, 32u);
    phon_crypto_sha256_final(&ctx, out_mac);
}

/* =========================================================================
 * 5. NIST P-256 & P-192 ECDH & ECDSA Verify (Shared VLI + Jacobian)
 * ========================================================================= */

typedef uint32_t u256_t[8]; /* little-endian 32-bit limbs (upper 2 limbs 0 for P-192) */

/* p = 2^256 - 2^224 + 2^192 + 2^96 - 1 */
static const u256_t k_p256_p = {
    0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu
};

/* n = group order */
static const u256_t k_p256_n = {
    0xFC632551u, 0xF3B9CAC2u, 0xA7179E84u, 0xBCE6FAADu,
    0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0xFFFFFFFFu
};

/* b = curve constant (y^2 = x^3 - 3x + b) */
static const u256_t k_p256_b = {
    0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u,
    0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u
};

/* Generator G = (Gx, Gy) */
static const u256_t k_p256_gx = {
    0xD898C296u, 0xF4A13945u, 0x2DEB33A0u, 0x77037D81u,
    0x63A440F2u, 0xF8BCE6E5u, 0xE12C4247u, 0x6B17D1F2u
};

static const u256_t k_p256_gy = {
    0x37BF51F5u, 0xCBB64068u, 0x6B315ECEu, 0x2BCE3357u,
    0x7C0F9E16u, 0x8EE7EB4Au, 0xFE1A7F9Bu, 0x4FE342E2u
};

/* NIST P-192 (secp192r1): p = 2^192 - 2^64 - 1 */
static const u256_t k_p192_p = {
    0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFEu, 0xFFFFFFFFu,
    0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0x00000000u
};

static const u256_t k_p192_n = {
    0xB4D22831u, 0x146BC9B1u, 0x99DEF836u, 0xFFFFFFFFu,
    0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0x00000000u
};

static const u256_t k_p192_b = {
    0xC146B9B1u, 0xFEB8DEECu, 0x72243049u, 0x0FA7E9ABu,
    0xE59C80E7u, 0x64210519u, 0x00000000u, 0x00000000u
};

static const u256_t k_p192_gx = {
    0x82FF1012u, 0xF4FF0AFDu, 0x43A18800u, 0x7CBF20EBu,
    0xB03090F6u, 0x188DA80Eu, 0x00000000u, 0x00000000u
};

static const u256_t k_p192_gy = {
    0x1E794811u, 0x73F977A1u, 0x6B24CDD5u, 0x631011EDu,
    0xFFC8DA78u, 0x07192B95u, 0x00000000u, 0x00000000u
};

typedef struct {
    int            nw; /* 6 for P-192, 8 for P-256 */
    const uint32_t *p;
    const uint32_t *n;
    const uint32_t *b;
    const uint32_t *gx;
    const uint32_t *gy;
} ecc_curve_t;

static const ecc_curve_t k_curve_p256 = { 8, k_p256_p, k_p256_n, k_p256_b, k_p256_gx, k_p256_gy };
static const ecc_curve_t k_curve_p192 = { 6, k_p192_p, k_p192_n, k_p192_b, k_p192_gx, k_p192_gy };

static void u256_from_be_n(u256_t out, const uint8_t *in, int nw)
{
    memset(out, 0, sizeof(u256_t));
    for (int i = 0; i < nw; i++) {
        int off = (nw - 1 - i) * 4;
        out[i] = ((uint32_t)in[off] << 24) | ((uint32_t)in[off + 1] << 16) |
                 ((uint32_t)in[off + 2] << 8) | (uint32_t)in[off + 3];
    }
}

static void u256_to_be_n(uint8_t *out, const u256_t in, int nw)
{
    for (int i = 0; i < nw; i++) {
        int off = (nw - 1 - i) * 4;
        out[off + 0] = (uint8_t)(in[i] >> 24);
        out[off + 1] = (uint8_t)(in[i] >> 16);
        out[off + 2] = (uint8_t)(in[i] >> 8);
        out[off + 3] = (uint8_t)(in[i]);
    }
}

static void u256_from_be(u256_t out, const uint8_t in[32])
{
    u256_from_be_n(out, in, 8);
}

static bool u256_is_zero(const u256_t a)
{
    uint32_t acc = 0u;
    for (int i = 0; i < 8; i++) { acc |= a[i]; }
    return acc == 0u;
}

static int u256_cmp_n(const u256_t a, const u256_t b, int nw)
{
    for (int i = nw - 1; i >= 0; i--) {
        if (a[i] > b[i]) { return 1; }
        if (a[i] < b[i]) { return -1; }
    }
    return 0;
}

static int u256_cmp(const u256_t a, const u256_t b)
{
    return u256_cmp_n(a, b, 8);
}

static uint32_t u256_add_raw_n(u256_t out, const u256_t a, const u256_t b, int nw)
{
    uint64_t carry = 0u;
    for (int i = 0; i < nw; i++) {
        uint64_t s = (uint64_t)a[i] + (uint64_t)b[i] + carry;
        out[i] = (uint32_t)s;
        carry = s >> 32;
    }
    return (uint32_t)carry;
}

static uint32_t u256_add_raw(u256_t out, const u256_t a, const u256_t b)
{
    return u256_add_raw_n(out, a, b, 8);
}

static uint32_t u256_sub_raw_n(u256_t out, const u256_t a, const u256_t b, int nw)
{
    uint64_t borrow = 0u;
    for (int i = 0; i < nw; i++) {
        uint64_t d = (uint64_t)a[i] - (uint64_t)b[i] - borrow;
        out[i] = (uint32_t)d;
        borrow = (d >> 63) & 1u;
    }
    return (uint32_t)borrow;
}

static uint32_t u256_sub_raw(u256_t out, const u256_t a, const u256_t b)
{
    return u256_sub_raw_n(out, a, b, 8);
}

static void u256_mod_add(u256_t out, const u256_t a, const u256_t b, const u256_t mod)
{
    uint32_t c = u256_add_raw(out, a, b);
    if (c != 0u || u256_cmp(out, mod) >= 0) {
        (void)u256_sub_raw(out, out, mod);
    }
}

static void u256_mod_sub(u256_t out, const u256_t a, const u256_t b, const u256_t mod)
{
    if (u256_sub_raw(out, a, b) != 0u) {
        (void)u256_add_raw(out, out, mod);
    }
}

static void u256_rshift1(u256_t a)
{
    for (int i = 0; i < 7; i++) {
        a[i] = (a[i] >> 1) | (a[i + 1] << 31);
    }
    a[7] >>= 1;
}

static uint32_t u256_test_bit(const u256_t a, uint32_t bit)
{
    return (a[bit >> 5] >> (bit & 31u)) & 1u;
}

/* General exact modular multiplication (out = (a * b) mod mod) via MSB double-and-add;
 * works for both p and n, tiny code footprint and < 128 B stack! */
static PHON_CRYPTO_NOINLINE void u256_mod_mul_gen(u256_t out, const u256_t a, const u256_t b, const u256_t mod)
{
    u256_t res = {0};
    u256_t x;
    memcpy(x, a, sizeof(u256_t));
    if (u256_cmp(x, mod) >= 0) {
        (void)u256_sub_raw(x, x, mod);
    }
    for (int bit = 255; bit >= 0; bit--) {
        u256_mod_add(res, res, res, mod);
        if (u256_test_bit(b, (uint32_t)bit)) {
            u256_mod_add(res, res, x, mod);
        }
    }
    memcpy(out, res, sizeof(u256_t));
}

/* Fast NIST P-192 & P-256 Solinas prime modular multiplication: out = (a * b) mod c->p */
static PHON_CRYPTO_NOINLINE void fp_mul_c(const ecc_curve_t *c, u256_t out, const u256_t a, const u256_t b)
{
    uint32_t t[16];
    int64_t acc[9];
    const int nw = c->nw;
    memset(t, 0, sizeof(t));
    for (int i = 0; i < nw; i++) {
        uint64_t carry = 0u;
        for (int j = 0; j < nw; j++) {
            uint64_t prod = (uint64_t)a[i] * (uint64_t)b[j] + (uint64_t)t[i + j] + carry;
            t[i + j] = (uint32_t)prod;
            carry = prod >> 32;
        }
        t[i + nw] = (uint32_t)carry;
    }

    memset(acc, 0, sizeof(acc));
    if (nw == 6) {
        /* FIPS 186-4 D.2.1 fast reduction mod p192 = 2^192 - 2^64 - 1 */
        acc[0] = (int64_t)t[0] + t[6] + t[10];
        acc[1] = (int64_t)t[1] + t[7] + t[11];
        acc[2] = (int64_t)t[2] + t[6] + t[8] + t[10];
        acc[3] = (int64_t)t[3] + t[7] + t[9] + t[11];
        acc[4] = (int64_t)t[4] + t[8] + t[10];
        acc[5] = (int64_t)t[5] + t[9] + t[11];
    } else {
        /* FIPS 186-4 D.2.3 fast reduction mod p256 = 2^256 - 2^224 + 2^192 + 2^96 - 1 */
        acc[0] = (int64_t)t[0] + t[8] + t[9] - t[11] - t[12] - t[13] - t[14];
        acc[1] = (int64_t)t[1] + t[9] + t[10] - t[12] - t[13] - t[14] - t[15];
        acc[2] = (int64_t)t[2] + t[10] + t[11] - t[13] - t[14] - t[15];
        acc[3] = (int64_t)t[3] + (2LL * t[11]) + (2LL * t[12]) + t[13] - t[15] - t[8] - t[9];
        acc[4] = (int64_t)t[4] + (2LL * t[12]) + (2LL * t[13]) + t[14] - t[9] - t[10];
        acc[5] = (int64_t)t[5] + (2LL * t[13]) + (2LL * t[14]) + t[15] - t[10] - t[11];
        acc[6] = (int64_t)t[6] + (2LL * t[14]) + (2LL * t[15]) + t[14] + t[13] - t[8] - t[9];
        acc[7] = (int64_t)t[7] + (2LL * t[15]) + t[15] + t[8] - t[10] - t[11] - t[12] - t[13];
    }

    memset(out, 0, sizeof(u256_t));
    for (int i = 0; i < nw; i++) {
        out[i] = (uint32_t)(acc[i] & 0xFFFFFFFFLL);
        acc[i + 1] += (acc[i] >> 32);
    }
    int64_t top = acc[nw];
    while (top > 0) {
        top -= (int64_t)u256_sub_raw_n(out, out, c->p, nw);
    }
    while (top < 0) {
        top += (int64_t)u256_add_raw_n(out, out, c->p, nw);
    }
    while (u256_cmp_n(out, c->p, nw) >= 0) {
        (void)u256_sub_raw_n(out, out, c->p, nw);
    }
}

static inline void fp_sqr_c(const ecc_curve_t *c, u256_t out, const u256_t a) { fp_mul_c(c, out, a, a); }
static inline void fp_add_c(const ecc_curve_t *c, u256_t out, const u256_t a, const u256_t b) { u256_mod_add(out, a, b, c->p); }
static inline void fp_sub_c(const ecc_curve_t *c, u256_t out, const u256_t a, const u256_t b) { u256_mod_sub(out, a, b, c->p); }

/* Binary Extended GCD modular inverse: out = a^-1 mod mod (for odd prime mod) */
static PHON_CRYPTO_NOINLINE bool u256_mod_inv(u256_t out, const u256_t a, const u256_t mod)
{
    if (u256_is_zero(a)) { return false; }
    u256_t u, v, x1 = {1u, 0}, x2 = {0};
    memcpy(u, a, sizeof(u256_t));
    memcpy(v, mod, sizeof(u256_t));

    while (u256_cmp(u, x1) != 0 || !u256_is_zero(v)) {
        /* Loop until u == 1 or v == 1 */
        const bool u_is_1 = (u[0] == 1u && (u[1]|u[2]|u[3]|u[4]|u[5]|u[6]|u[7]) == 0u);
        const bool v_is_1 = (v[0] == 1u && (v[1]|v[2]|v[3]|v[4]|v[5]|v[6]|v[7]) == 0u);
        if (u_is_1) { memcpy(out, x1, sizeof(u256_t)); return true; }
        if (v_is_1) { memcpy(out, x2, sizeof(u256_t)); return true; }
        if (u256_is_zero(u) || u256_is_zero(v)) { return false; }

        while ((u[0] & 1u) == 0u) {
            u256_rshift1(u);
            if ((x1[0] & 1u) != 0u) {
                uint32_t c = u256_add_raw(x1, x1, mod);
                u256_rshift1(x1);
                x1[7] |= (c << 31);
            } else {
                u256_rshift1(x1);
            }
        }
        while ((v[0] & 1u) == 0u) {
            u256_rshift1(v);
            if ((x2[0] & 1u) != 0u) {
                uint32_t c = u256_add_raw(x2, x2, mod);
                u256_rshift1(x2);
                x2[7] |= (c << 31);
            } else {
                u256_rshift1(x2);
            }
        }
        if (u256_cmp(u, v) >= 0) {
            (void)u256_sub_raw(u, u, v);
            u256_mod_sub(x1, x1, x2, mod);
        } else {
            (void)u256_sub_raw(v, v, u);
            u256_mod_sub(x2, x2, x1, mod);
        }
    }
    return false;
}

typedef struct {
    u256_t x;
    u256_t y;
    u256_t z;
    bool   inf;
} p256_jac_t;

/* Jacobian point doubling (a = -3 optimization): R = 2*P */
static PHON_CRYPTO_NOINLINE void ecc_double(const ecc_curve_t *c, p256_jac_t *r, const p256_jac_t *p)
{
    if (p->inf || u256_is_zero(p->y)) {
        r->inf = true;
        return;
    }
    u256_t t1, t2, m, s, x3, y3, z3;
    fp_sqr_c(c, t1, p->z);              /* Z^2 */
    fp_sub_c(c, t2, p->x, t1);          /* X - Z^2 */
    fp_add_c(c, t1, p->x, t1);          /* X + Z^2 */
    fp_mul_c(c, t2, t2, t1);            /* X^2 - Z^4 */
    fp_add_c(c, m, t2, t2);
    fp_add_c(c, m, m, t2);              /* M = 3*(X^2 - Z^4) */

    fp_add_c(c, t1, p->y, p->y);        /* 2*Y */
    fp_mul_c(c, z3, t1, p->z);          /* Z3 = 2*Y*Z */
    fp_sqr_c(c, t1, t1);                /* 4*Y^2 */
    fp_mul_c(c, s, p->x, t1);           /* S = 4*X*Y^2 */

    fp_sqr_c(c, x3, m);
    fp_sub_c(c, x3, x3, s);
    fp_sub_c(c, x3, x3, s);             /* X3 = M^2 - 2*S */

    fp_sqr_c(c, t2, t1);                /* 16*Y^4 */
    if (t2[0] & 1u) {
        uint32_t cy = u256_add_raw(t2, t2, c->p);
        u256_rshift1(t2);
        t2[7] |= (cy << 31);
    } else {
        u256_rshift1(t2);
    }
    fp_sub_c(c, t1, s, x3);
    fp_mul_c(c, y3, m, t1);
    fp_sub_c(c, y3, y3, t2);            /* Y3 = M*(S - X3) - 8*Y^4 */

    memcpy(r->x, x3, sizeof(u256_t));
    memcpy(r->y, y3, sizeof(u256_t));
    memcpy(r->z, z3, sizeof(u256_t));
    r->inf = false;
}

static inline void p256_double(p256_jac_t *r, const p256_jac_t *p)
{
    ecc_double(&k_curve_p256, r, p);
}

/* Mixed Jacobian + Affine addition: R = P (Jacobian) + Q (Affine: qx, qy) */
static PHON_CRYPTO_NOINLINE void ecc_add_mixed(const ecc_curve_t *c, p256_jac_t *r, const p256_jac_t *p,
                                              const u256_t qx, const u256_t qy)
{
    if (p->inf) {
        memcpy(r->x, qx, sizeof(u256_t));
        memcpy(r->y, qy, sizeof(u256_t));
        memset(r->z, 0, sizeof(u256_t));
        r->z[0] = 1u;
        r->inf = false;
        return;
    }
    u256_t z1z1, u2, s2, h, hh, hhh, rr, v, x3, y3, z3;
    fp_sqr_c(c, z1z1, p->z);
    fp_mul_c(c, u2, qx, z1z1);          /* U2 = qx * Z1^2 */
    fp_mul_c(c, s2, qy, p->z);
    fp_mul_c(c, s2, s2, z1z1);          /* S2 = qy * Z1^3 */

    fp_sub_c(c, h, u2, p->x);           /* H = U2 - X1 */
    fp_sub_c(c, rr, s2, p->y);          /* R = S2 - Y1 */
    if (u256_is_zero(h)) {
        if (u256_is_zero(rr)) {
            ecc_double(c, r, p);
        } else {
            r->inf = true;
        }
        return;
    }

    fp_sqr_c(c, hh, h);
    fp_mul_c(c, hhh, hh, h);
    fp_mul_c(c, v, p->x, hh);

    fp_sqr_c(c, x3, rr);
    fp_sub_c(c, x3, x3, hhh);
    fp_sub_c(c, x3, x3, v);
    fp_sub_c(c, x3, x3, v);

    fp_sub_c(c, y3, v, x3);
    fp_mul_c(c, y3, y3, rr);
    fp_mul_c(c, s2, p->y, hhh);
    fp_sub_c(c, y3, y3, s2);

    fp_mul_c(c, z3, p->z, h);

    memcpy(r->x, x3, sizeof(u256_t));
    memcpy(r->y, y3, sizeof(u256_t));
    memcpy(r->z, z3, sizeof(u256_t));
    r->inf = false;
}

static inline void p256_add_mixed(p256_jac_t *r, const p256_jac_t *p,
                                  const u256_t qx, const u256_t qy)
{
    ecc_add_mixed(&k_curve_p256, r, p, qx, qy);
}

static bool ecc_to_affine(const ecc_curve_t *c, u256_t out_x, u256_t out_y, const p256_jac_t *p)
{
    if (p->inf || u256_is_zero(p->z)) { return false; }
    u256_t zinv, zinv2;
    if (!u256_mod_inv(zinv, p->z, c->p)) { return false; }
    fp_sqr_c(c, zinv2, zinv);
    fp_mul_c(c, out_x, p->x, zinv2);
    if (out_y != NULL) {
        u256_t zinv3;
        fp_mul_c(c, zinv3, zinv2, zinv);
        fp_mul_c(c, out_y, p->y, zinv3);
    }
    return true;
}

static void ecc_scalar_mul(const ecc_curve_t *c, p256_jac_t *out, const u256_t k,
                           const u256_t px, const u256_t py)
{
    out->inf = true;
    for (int bit = (c->nw * 32) - 1; bit >= 0; bit--) {
        if (!out->inf) {
            ecc_double(c, out, out);
        }
        if (u256_test_bit(k, (uint32_t)bit)) {
            ecc_add_mixed(c, out, out, px, py);
        }
    }
}

static bool ecc_valid_pubkey(const ecc_curve_t *c, const uint8_t *pubkey)
{
    if (pubkey == NULL) { return false; }
    const int nb = c->nw * 4;
    u256_t x, y;
    u256_from_be_n(x, pubkey, c->nw);
    u256_from_be_n(y, pubkey + nb, c->nw);
    if (u256_cmp(x, c->p) >= 0 || u256_cmp(y, c->p) >= 0) {
        return false;
    }
    u256_t lhs, rhs, x3, tx;
    fp_sqr_c(c, lhs, y);
    fp_sqr_c(c, x3, x);
    fp_mul_c(c, x3, x3, x);
    fp_add_c(c, tx, x, x);
    fp_add_c(c, tx, tx, x);
    fp_sub_c(c, rhs, x3, tx);
    fp_add_c(c, rhs, rhs, c->b);
    return u256_cmp(lhs, rhs) == 0;
}

static bool ecc_compute_pubkey(const ecc_curve_t *c, const uint8_t *priv, uint8_t *out_pub)
{
    if (priv == NULL || out_pub == NULL) { return false; }
    const int nb = c->nw * 4;
    u256_t d;
    u256_from_be_n(d, priv, c->nw);
    if (u256_is_zero(d) || u256_cmp(d, c->n) >= 0) { return false; }

    p256_jac_t pt;
    ecc_scalar_mul(c, &pt, d, c->gx, c->gy);
    u256_t ax, ay;
    if (!ecc_to_affine(c, ax, ay, &pt)) { return false; }
    u256_to_be_n(out_pub, ax, c->nw);
    u256_to_be_n(out_pub + nb, ay, c->nw);
    return true;
}

static bool ecc_ecdh(const ecc_curve_t *c, const uint8_t *peer_pub,
                     const uint8_t *priv, uint8_t *out_secret)
{
    if (peer_pub == NULL || priv == NULL || out_secret == NULL) { return false; }
    if (!ecc_valid_pubkey(c, peer_pub)) { return false; }
    const int nb = c->nw * 4;

    u256_t d, px, py;
    u256_from_be_n(d, priv, c->nw);
    if (u256_is_zero(d) || u256_cmp(d, c->n) >= 0) { return false; }
    u256_from_be_n(px, peer_pub, c->nw);
    u256_from_be_n(py, peer_pub + nb, c->nw);

    p256_jac_t pt;
    ecc_scalar_mul(c, &pt, d, px, py);
    u256_t sx;
    if (!ecc_to_affine(c, sx, NULL, &pt)) { return false; }
    u256_to_be_n(out_secret, sx, c->nw);
    return true;
}

static bool p256_to_affine(u256_t out_x, u256_t out_y, const p256_jac_t *p)
{
    return ecc_to_affine(&k_curve_p256, out_x, out_y, p);
}

bool phon_p256_valid_pubkey(const uint8_t pubkey64[64])
{
    return ecc_valid_pubkey(&k_curve_p256, pubkey64);
}

bool phon_p256_compute_pubkey(const uint8_t priv32[32], uint8_t out_pub64[64])
{
    return ecc_compute_pubkey(&k_curve_p256, priv32, out_pub64);
}

bool phon_p256_ecdh(const uint8_t peer_pub64[64],
                   const uint8_t priv32[32],
                   uint8_t out_secret32[32])
{
    return ecc_ecdh(&k_curve_p256, peer_pub64, priv32, out_secret32);
}

bool phon_p192_valid_pubkey(const uint8_t pubkey48[48])
{
    return ecc_valid_pubkey(&k_curve_p192, pubkey48);
}

bool phon_p192_compute_pubkey(const uint8_t priv24[24], uint8_t out_pub48[48])
{
    return ecc_compute_pubkey(&k_curve_p192, priv24, out_pub48);
}

bool phon_p192_ecdh(const uint8_t peer_pub48[48],
                   const uint8_t priv24[24],
                   uint8_t out_secret24[24])
{
    return ecc_ecdh(&k_curve_p192, peer_pub48, priv24, out_secret24);
}

bool phon_p256_ecdsa_verify(const uint8_t pubkey64[64],
                           const uint8_t hash32[32],
                           const uint8_t sig64[64])
{
    if (pubkey64 == NULL || hash32 == NULL || sig64 == NULL) { return false; }
    if (!phon_p256_valid_pubkey(pubkey64)) { return false; }

    u256_t r, s, z, qx, qy;
    u256_from_be(r, sig64);
    u256_from_be(s, sig64 + 32);
    if (u256_is_zero(r) || u256_cmp(r, k_p256_n) >= 0 ||
        u256_is_zero(s) || u256_cmp(s, k_p256_n) >= 0) {
        return false;
    }
    u256_from_be(z, hash32);
    if (u256_cmp(z, k_p256_n) >= 0) {
        (void)u256_sub_raw(z, z, k_p256_n);
    }
    u256_from_be(qx, pubkey64);
    u256_from_be(qy, pubkey64 + 32);

    u256_t w, u1, u2;
    if (!u256_mod_inv(w, s, k_p256_n)) { return false; }
    u256_mod_mul_gen(u1, z, w, k_p256_n);
    u256_mod_mul_gen(u2, r, w, k_p256_n);

    /* Shamir's trick: single 256-step loop computes u1*G + u2*Q in half the doublings! */
    p256_jac_t acc;
    acc.inf = true;
    for (int bit = 255; bit >= 0; bit--) {
        if (!acc.inf) {
            p256_double(&acc, &acc);
        }
        if (u256_test_bit(u1, (uint32_t)bit)) {
            p256_add_mixed(&acc, &acc, k_p256_gx, k_p256_gy);
        }
        if (u256_test_bit(u2, (uint32_t)bit)) {
            p256_add_mixed(&acc, &acc, qx, qy);
        }
    }

    u256_t rx;
    if (!p256_to_affine(rx, NULL, &acc)) { return false; }
    if (u256_cmp(rx, k_p256_n) >= 0) {
        (void)u256_sub_raw(rx, rx, k_p256_n);
    }
    return u256_cmp(rx, r) == 0;
}
