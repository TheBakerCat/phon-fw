/*
 * Haylou S40 Clean-Slate Open Firmware — OTA Checksum, Cipher & Crypto Helpers
 *
 * Implements CRC16-XMODEM, JieLi LFSR jl_crypt(0xFFFF), streaming FIPS 180-4
 * SHA-256, and pinned NIST P-256 ECDSA verification over s40_hal_ecdsa_p256_verify.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/ota_dualbank.h"
#include "s40/hal/flash.h"
#include "s40/hal/types.h"

#include <string.h>

/* Default pinned S40 OTA ECDSA P-256 public key (NIST CAVP reference Qx || Qy) */
static uint8_t g_ota_pubkey_xy[64] = {
    0x60u, 0xFEu, 0xD4u, 0xBAu, 0x25u, 0x5Au, 0x9Du, 0x31u,
    0xC9u, 0x61u, 0xEBu, 0x74u, 0xC6u, 0x35u, 0x6Du, 0x68u,
    0xC0u, 0x49u, 0xB8u, 0x92u, 0x3Bu, 0x61u, 0xFAu, 0x6Cu,
    0xE6u, 0x69u, 0x62u, 0x2Eu, 0x60u, 0xF2u, 0x9Fu, 0xB6u,
    0x79u, 0x03u, 0xFEu, 0x10u, 0x08u, 0xB8u, 0xBCu, 0x99u,
    0xA4u, 0x1Au, 0xE9u, 0xE9u, 0x56u, 0x28u, 0xBCu, 0x64u,
    0xF2u, 0xF1u, 0xB2u, 0x0Cu, 0x2Du, 0x7Eu, 0x9Fu, 0x51u,
    0x77u, 0xA3u, 0xC2u, 0x94u, 0xD4u, 0x46u, 0x22u, 0x99u
};

static bool g_ota_require_sig = false;

static const uint32_t k_sha256_rc[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
    0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
    0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
    0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
    0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
    0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
    0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
    0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
    0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

uint16_t s40_crc16_xmodem_update(uint16_t crc, const uint8_t *data, size_t len)
{
    if (data == NULL && len > 0u) {
        return crc;
    }
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0u; bit < 8u; bit++) {
            crc = ((crc & 0x8000u) != 0u)
                      ? (uint16_t)(((uint32_t)crc << 1) ^ 0x1021u)
                      : (uint16_t)((uint32_t)crc << 1);
        }
    }
    return crc;
}

uint16_t s40_crc16_xmodem(const uint8_t *data, size_t len)
{
    return s40_crc16_xmodem_update(0x0000u, data, len);
}

void s40_jl_crypt(uint8_t *out, const uint8_t *in, size_t len, uint16_t key)
{
    uint16_t k = key;
    for (size_t i = 0u; i < len; i++) {
        uint8_t b = in[i];
        out[i] = (uint8_t)(b ^ (uint8_t)(k & 0xFFu));
        k = (uint16_t)(((uint32_t)k << 1) ^ (((k & 0x8000u) != 0u) ? 0x1021u : 0u));
    }
}

static inline uint32_t s40_rotr32(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}

static void s40_sha256_transform(s40_sha256_ctx_t *ctx, const uint8_t block[64])
{
    uint32_t w[64];
    for (unsigned i = 0u; i < 16u; i++) {
        w[i] = ((uint32_t)block[i * 4u + 0u] << 24) |
               ((uint32_t)block[i * 4u + 1u] << 16) |
               ((uint32_t)block[i * 4u + 2u] << 8)  |
               ((uint32_t)block[i * 4u + 3u]);
    }
    for (unsigned i = 16u; i < 64u; i++) {
        uint32_t s0 = s40_rotr32(w[i - 15u], 7u) ^ s40_rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3);
        uint32_t s1 = s40_rotr32(w[i - 2u], 17u) ^ s40_rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }

    uint32_t a = ctx->state[0], b = ctx->state[1], c = ctx->state[2], d = ctx->state[3];
    uint32_t e = ctx->state[4], f = ctx->state[5], g = ctx->state[6], h = ctx->state[7];

    for (unsigned i = 0u; i < 64u; i++) {
        uint32_t S1 = s40_rotr32(e, 6u) ^ s40_rotr32(e, 11u) ^ s40_rotr32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + k_sha256_rc[i] + w[i];
        uint32_t S0 = s40_rotr32(a, 2u) ^ s40_rotr32(a, 13u) ^ s40_rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + S0 + maj;
    }

    ctx->state[0] += a; ctx->state[1] += b; ctx->state[2] += c; ctx->state[3] += d;
    ctx->state[4] += e; ctx->state[5] += f; ctx->state[6] += g; ctx->state[7] += h;
}

void s40_sha256_init(s40_sha256_ctx_t *ctx)
{
    ctx->state[0] = 0x6a09e667u; ctx->state[1] = 0xbb67ae85u;
    ctx->state[2] = 0x3c6ef372u; ctx->state[3] = 0xa54ff53au;
    ctx->state[4] = 0x510e527fu; ctx->state[5] = 0x9b05688cu;
    ctx->state[6] = 0x1f83d9abu; ctx->state[7] = 0x5be0cd19u;
    ctx->total_bits = 0u;
    ctx->buf_len = 0u;
}

void s40_sha256_update(s40_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (len == 0u || data == NULL) {
        return;
    }
    ctx->total_bits += (uint64_t)len * 8u;
    size_t idx = 0u;

    if (ctx->buf_len > 0u) {
        size_t take = 64u - ctx->buf_len;
        if (take > len) {
            take = len;
        }
        memcpy(&ctx->buf[ctx->buf_len], data, take);
        ctx->buf_len += (uint32_t)take;
        idx += take;
        if (ctx->buf_len == 64u) {
            s40_sha256_transform(ctx, ctx->buf);
            ctx->buf_len = 0u;
        }
    }
    while (idx + 64u <= len) {
        s40_sha256_transform(ctx, &data[idx]);
        idx += 64u;
    }
    if (idx < len) {
        size_t rem = len - idx;
        memcpy(ctx->buf, &data[idx], rem);
        ctx->buf_len = (uint32_t)rem;
    }
}

void s40_sha256_final(s40_sha256_ctx_t *ctx, uint8_t out_digest[32])
{
    ctx->buf[ctx->buf_len++] = 0x80u;
    if (ctx->buf_len > 56u) {
        while (ctx->buf_len < 64u) {
            ctx->buf[ctx->buf_len++] = 0x00u;
        }
        s40_sha256_transform(ctx, ctx->buf);
        ctx->buf_len = 0u;
    }
    while (ctx->buf_len < 56u) {
        ctx->buf[ctx->buf_len++] = 0x00u;
    }
    for (unsigned i = 0u; i < 8u; i++) {
        ctx->buf[56u + i] = (uint8_t)(ctx->total_bits >> ((7u - i) * 8u));
    }
    s40_sha256_transform(ctx, ctx->buf);
    for (unsigned i = 0u; i < 8u; i++) {
        out_digest[i * 4u + 0u] = (uint8_t)(ctx->state[i] >> 24);
        out_digest[i * 4u + 1u] = (uint8_t)(ctx->state[i] >> 16);
        out_digest[i * 4u + 2u] = (uint8_t)(ctx->state[i] >> 8);
        out_digest[i * 4u + 3u] = (uint8_t)(ctx->state[i]);
    }
}

void s40_sha256_compute(const uint8_t *data, size_t len, uint8_t out_digest[32])
{
    s40_sha256_ctx_t ctx;
    s40_sha256_init(&ctx);
    s40_sha256_update(&ctx, data, len);
    s40_sha256_final(&ctx, out_digest);
}

void s40_ota_set_public_key(const uint8_t pubkey_xy[64])
{
    if (pubkey_xy != NULL) {
        memcpy(g_ota_pubkey_xy, pubkey_xy, 64u);
    }
}

void s40_ota_set_require_signature(bool require_sig) { g_ota_require_sig = require_sig; }
bool s40_ota_is_signature_required(void) { return g_ota_require_sig; }

bool s40_ota_sig_has_nonzero(const uint8_t sig64[64])
{
    if (sig64 == NULL) {
        return false;
    }
    uint8_t acc = 0u;
    for (unsigned i = 0u; i < 64u; i++) {
        acc |= sig64[i];
    }
    return acc != 0u;
}

int s40_ota_verify_signature(const uint8_t hash32[32], const uint8_t sig64[64])
{
    if (hash32 == NULL || !s40_ota_sig_has_nonzero(sig64)) {
        return S40_ERR_SIG;
    }
    return (s40_hal_ecdsa_p256_verify(g_ota_pubkey_xy, hash32, sig64) == 0)
               ? S40_OK
               : S40_ERR_SIG;
}
