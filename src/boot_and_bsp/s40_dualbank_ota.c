/*
 * Haylou S40 Deblobbed Dual-Bank NOR Flash OTA Engine, Tentative Boot Guard,
 * Persistent Crash Diagnostics (0x1F4000), and MaskROM USB DFU Handover.
 *
 * 100% clean C11 replacement for closed-source update.a.
 * Supports dual targets:
 *   - CONFIG_CPU_BR50 (JieLi JL7083F6 / JL708N real hardware)
 *   - S40_HOST_TEST   (2 MB simulated SPI NOR flash with 1->0 bit physics)
 */

#include "s40/s40_ota_rescue.h"
#include "s40/s40_config.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
typedef struct {
    struct {
        uint8_t  align;
        uint32_t vm_saddr;
        uint32_t vm_res;
        uint32_t vm_size;
    } vm;
    struct {
        uint32_t sfc_base_addr;
        uint32_t app_addr;
    } sfc;
    uint32_t flash_size;
    uint16_t chip_id;
    uint16_t trim_value;
    struct {
        uint8_t  value[6];
        uint16_t value_crc;
    } mac;
} s40_br50_boot_info_t;

#define S40_BR50_IOCTL_ERASE_SECTOR 200u

extern s40_br50_boot_info_t *get_boot_info(void);
extern int norflash_origin_read(uint8_t *buf, uint32_t offset, uint32_t len);
extern int norflash_write(void *device, void *buf, uint32_t len, uint32_t offset);
extern int norflash_erase(uint32_t cmd, uint32_t addr);
extern void flash_w_region_check_en(uint8_t en) __attribute__((weak));
extern void local_irq_disable(void);
extern void nvram_set_boot_state(uint32_t state);
extern void ram_protect_close(void) __attribute__((weak));
extern void cpu_reset(void);
extern const void *uECC_secp256r1(void);
extern int uECC_verify(const uint8_t *public_key,
                       const uint8_t *message_hash,
                       unsigned hash_size,
                       const uint8_t *signature,
                       const void *curve);

#ifndef S40_RAM_CODE
#ifndef __APPLE__
#define S40_RAM_CODE __attribute__((section(".volatile_ram_code")))
#else
#define S40_RAM_CODE
#endif
#endif
#else
#define S40_RAM_CODE
#endif

/* ==========================================================================
 * 1. JieLi CRC16-XMODEM & jl_crypt(0xFFFF) Primitives
 * ========================================================================== */

uint16_t s40_crc16_xmodem_update(uint16_t crc, const uint8_t *data, size_t len)
{
    if (data == NULL && len > 0u) {
        return crc;
    }
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0; bit < 8u; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)(((uint32_t)crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)((uint32_t)crc << 1);
            }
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
    for (size_t i = 0; i < len; i++) {
        uint8_t b = in[i];
        out[i] = (uint8_t)(b ^ (uint8_t)(k & 0xFFu));
        k = (uint16_t)(((uint32_t)k << 1) ^ (((k & 0x8000u) != 0u) ? 0x1021u : 0u));
    }
}

/* ==========================================================================
 * 2. Self-Contained Streaming FIPS 180-4 SHA-256
 * ========================================================================== */

typedef struct {
    uint32_t state[8];
    uint64_t total_bits;
    uint8_t  buf[64];
    uint32_t buf_len;
} s40_sha256_ctx_t;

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

static inline uint32_t s40_rotr32(uint32_t x, unsigned n)
{
    return (x >> n) | (x << (32u - n));
}

static void s40_sha256_transform(s40_sha256_ctx_t *ctx, const uint8_t block[64])
{
    uint32_t w[64];
    for (unsigned i = 0; i < 16u; i++) {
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

    uint32_t a = ctx->state[0];
    uint32_t b = ctx->state[1];
    uint32_t c = ctx->state[2];
    uint32_t d = ctx->state[3];
    uint32_t e = ctx->state[4];
    uint32_t f = ctx->state[5];
    uint32_t g = ctx->state[6];
    uint32_t h = ctx->state[7];

    for (unsigned i = 0; i < 64u; i++) {
        uint32_t S1 = s40_rotr32(e, 6u) ^ s40_rotr32(e, 11u) ^ s40_rotr32(e, 25u);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + k_sha256_rc[i] + w[i];
        uint32_t S0 = s40_rotr32(a, 2u) ^ s40_rotr32(a, 13u) ^ s40_rotr32(a, 22u);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;

        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }

    ctx->state[0] += a;
    ctx->state[1] += b;
    ctx->state[2] += c;
    ctx->state[3] += d;
    ctx->state[4] += e;
    ctx->state[5] += f;
    ctx->state[6] += g;
    ctx->state[7] += h;
}

static void s40_sha256_init(s40_sha256_ctx_t *ctx)
{
    ctx->state[0] = 0x6a09e667u;
    ctx->state[1] = 0xbb67ae85u;
    ctx->state[2] = 0x3c6ef372u;
    ctx->state[3] = 0xa54ff53au;
    ctx->state[4] = 0x510e527fu;
    ctx->state[5] = 0x9b05688cu;
    ctx->state[6] = 0x1f83d9abu;
    ctx->state[7] = 0x5be0cd19u;
    ctx->total_bits = 0u;
    ctx->buf_len = 0u;
}

static void s40_sha256_update(s40_sha256_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (len == 0u) {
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

static void s40_sha256_final(s40_sha256_ctx_t *ctx, uint8_t out_digest[32])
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
    for (unsigned i = 0; i < 8u; i++) {
        ctx->buf[56u + i] = (uint8_t)(ctx->total_bits >> ((7u - i) * 8u));
    }
    s40_sha256_transform(ctx, ctx->buf);

    for (unsigned i = 0; i < 8u; i++) {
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
    if (data != NULL && len > 0u) {
        s40_sha256_update(&ctx, data, len);
    }
    s40_sha256_final(&ctx, out_digest);
}

/* ==========================================================================
 * 3. NIST P-256 (secp256r1) ECDSA Signature Verifier (uECC + Host C11)
 * ========================================================================== */

/*
 * Default pinned S40 OTA ECDSA P-256 public key (uncompressed X || Y, 64 B).
 * Corresponds to NIST CAVP P-256 reference keypair Q = d * G so deterministic
 * offline tooling and unit tests can verify valid & forged signatures; override
 * at runtime or build time via s40_ota_set_public_key().
 */
static uint8_t g_ota_pubkey_xy[64] = {
    /* Qx */
    0x60u, 0xFEu, 0xD4u, 0xBAu, 0x25u, 0x5Au, 0x9Du, 0x31u,
    0xC9u, 0x61u, 0xEBu, 0x74u, 0xC6u, 0x35u, 0x6Du, 0x68u,
    0xC0u, 0x49u, 0xB8u, 0x92u, 0x3Bu, 0x61u, 0xFAu, 0x6Cu,
    0xE6u, 0x69u, 0x62u, 0x2Eu, 0x60u, 0xF2u, 0x9Fu, 0xB6u,
    /* Qy */
    0x79u, 0x03u, 0xFEu, 0x10u, 0x08u, 0xB8u, 0xBCu, 0x99u,
    0xA4u, 0x1Au, 0xE9u, 0xE9u, 0x56u, 0x28u, 0xBCu, 0x64u,
    0xF2u, 0xF1u, 0xB2u, 0x0Cu, 0x2Du, 0x7Eu, 0x9Fu, 0x51u,
    0x77u, 0xA3u, 0xC2u, 0x94u, 0xD4u, 0x46u, 0x22u, 0x99u
};

static bool g_ota_require_sig = false;

void s40_ota_set_public_key(const uint8_t pubkey_xy[64])
{
    if (pubkey_xy != NULL) {
        memcpy(g_ota_pubkey_xy, pubkey_xy, 64u);
    }
}

void s40_ota_set_require_signature(bool require_sig)
{
    g_ota_require_sig = require_sig;
}

#ifndef CONFIG_CPU_BR50
typedef struct {
    uint32_t w[8]; /* Little-endian limbs: w[0] = LSW, w[7] = MSW */
} s40_u256_t;

static const s40_u256_t k_p256_p = {{
    0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu
}};

static const s40_u256_t k_p256_n = {{
    0xFC632551u, 0xF3B9CAC2u, 0xA7179E84u, 0xBCE6FAADu,
    0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0xFFFFFFFFu
}};

static const s40_u256_t k_p256_b = {{
    0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u,
    0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u
}};

static const s40_u256_t k_p256_gx = {{
    0xD898C296u, 0xF4A13945u, 0x2DEB33A0u, 0x77037D81u,
    0x63A440F2u, 0xF8BCE6E5u, 0xE12C4247u, 0x6B17D1F2u
}};

static const s40_u256_t k_p256_gy = {{
    0x37BF51F5u, 0xCBB64068u, 0x6B315ECEu, 0x2BCE3357u,
    0x7C0F9E16u, 0x8EE7EB4Au, 0xFE1A7F9Bu, 0x4FE342E2u
}};

static void u256_from_be(s40_u256_t *out, const uint8_t be[32])
{
    for (unsigned i = 0; i < 8u; i++) {
        unsigned off = (7u - i) * 4u;
        out->w[i] = ((uint32_t)be[off + 0u] << 24) |
                    ((uint32_t)be[off + 1u] << 16) |
                    ((uint32_t)be[off + 2u] << 8)  |
                    ((uint32_t)be[off + 3u]);
    }
}

static bool u256_is_zero(const s40_u256_t *a)
{
    uint32_t acc = 0u;
    for (unsigned i = 0; i < 8u; i++) {
        acc |= a->w[i];
    }
    return acc == 0u;
}

static int u256_cmp(const s40_u256_t *a, const s40_u256_t *b)
{
    for (int i = 7; i >= 0; i--) {
        if (a->w[i] > b->w[i]) {
            return 1;
        }
        if (a->w[i] < b->w[i]) {
            return -1;
        }
    }
    return 0;
}

static uint32_t u256_sub_raw(s40_u256_t *out, const s40_u256_t *a, const s40_u256_t *b)
{
    uint64_t borrow = 0u;
    for (unsigned i = 0; i < 8u; i++) {
        uint64_t av = a->w[i];
        uint64_t bv = (uint64_t)b->w[i] + borrow;
        if (av >= bv) {
            out->w[i] = (uint32_t)(av - bv);
            borrow = 0u;
        } else {
            out->w[i] = (uint32_t)((1ULL << 32) + av - bv);
            borrow = 1u;
        }
    }
    return (uint32_t)borrow;
}

static void u256_mod_add(s40_u256_t *out, const s40_u256_t *a, const s40_u256_t *b, const s40_u256_t *m)
{
    uint64_t carry = 0u;
    s40_u256_t sum;
    for (unsigned i = 0; i < 8u; i++) {
        uint64_t s = (uint64_t)a->w[i] + (uint64_t)b->w[i] + carry;
        sum.w[i] = (uint32_t)s;
        carry = s >> 32;
    }
    if (carry != 0u || u256_cmp(&sum, m) >= 0) {
        (void)u256_sub_raw(out, &sum, m);
    } else {
        *out = sum;
    }
}

static void u256_mod_sub(s40_u256_t *out, const s40_u256_t *a, const s40_u256_t *b, const s40_u256_t *m)
{
    s40_u256_t diff;
    if (u256_sub_raw(&diff, a, b) != 0u) {
        uint64_t carry = 0u;
        for (unsigned i = 0; i < 8u; i++) {
            uint64_t s = (uint64_t)diff.w[i] + (uint64_t)m->w[i] + carry;
            out->w[i] = (uint32_t)s;
            carry = s >> 32;
        }
    } else {
        *out = diff;
    }
}

static void u256_mod_mul(s40_u256_t *out, const s40_u256_t *a, const s40_u256_t *b, const s40_u256_t *m)
{
    uint32_t prod[16];
    memset(prod, 0, sizeof(prod));
    for (unsigned i = 0; i < 8u; i++) {
        uint64_t carry = 0u;
        for (unsigned j = 0; j < 8u; j++) {
            uint64_t cur = (uint64_t)prod[i + j] + (uint64_t)a->w[i] * (uint64_t)b->w[j] + carry;
            prod[i + j] = (uint32_t)cur;
            carry = cur >> 32;
        }
        prod[i + 8u] = (uint32_t)carry;
    }

    uint32_t rem[9];
    memset(rem, 0, sizeof(rem));
    for (int bit = 511; bit >= 0; bit--) {
        uint32_t in_bit = (prod[(unsigned)bit >> 5] >> ((unsigned)bit & 31u)) & 1u;
        for (int w = 8; w > 0; w--) {
            rem[w] = (rem[w] << 1) | (rem[w - 1] >> 31);
        }
        rem[0] = (rem[0] << 1) | in_bit;

        bool ge = (rem[8] > 0u);
        if (!ge) {
            for (int w = 7; w >= 0; w--) {
                if (rem[w] > m->w[w]) {
                    ge = true;
                    break;
                }
                if (rem[w] < m->w[w]) {
                    break;
                }
                if (w == 0) {
                    ge = true;
                }
            }
        }
        if (ge) {
            uint64_t borrow = 0u;
            for (unsigned w = 0; w < 8u; w++) {
                uint64_t rv = rem[w];
                uint64_t mv = (uint64_t)m->w[w] + borrow;
                if (rv >= mv) {
                    rem[w] = (uint32_t)(rv - mv);
                    borrow = 0u;
                } else {
                    rem[w] = (uint32_t)((1ULL << 32) + rv - mv);
                    borrow = 1u;
                }
            }
            rem[8] = (uint32_t)(rem[8] - borrow);
        }
    }

    for (unsigned i = 0; i < 8u; i++) {
        out->w[i] = rem[i];
    }
}

static void u256_mod_inv(s40_u256_t *out, const s40_u256_t *a, const s40_u256_t *m)
{
    /* Fermat inversion: a^(m - 2) mod m (both p and n on secp256r1 are prime) */
    s40_u256_t exp = *m;
    s40_u256_t two = {{2u, 0u, 0u, 0u, 0u, 0u, 0u, 0u}};
    (void)u256_sub_raw(&exp, &exp, &two);

    s40_u256_t res = {{1u, 0u, 0u, 0u, 0u, 0u, 0u, 0u}};
    s40_u256_t base = *a;
    for (unsigned bit = 0; bit < 256u; bit++) {
        if (((exp.w[bit >> 5] >> (bit & 31u)) & 1u) != 0u) {
            u256_mod_mul(&res, &res, &base, m);
        }
        u256_mod_mul(&base, &base, &base, m);
    }
    *out = res;
}

typedef struct {
    s40_u256_t X;
    s40_u256_t Y;
    s40_u256_t Z; /* Z == 0 represents point at infinity; affine x = X/Z^2, y = Y/Z^3 */
} s40_p256_jac_t;

static void p256_jac_double(s40_p256_jac_t *out, const s40_p256_jac_t *p)
{
    if (u256_is_zero(&p->Z) || u256_is_zero(&p->Y)) {
        memset(out, 0, sizeof(*out));
        return;
    }
    /* EFD dbl-2001-b for a = -3: delta = Z1^2, gamma = Y1^2, beta = X1*gamma,
     * alpha = 3*(X1 - delta)*(X1 + delta), X3 = alpha^2 - 8*beta,
     * Z3 = (Y1 + Z1)^2 - gamma - delta, Y3 = alpha*(4*beta - X3) - 8*gamma^2 */
    s40_u256_t delta, gamma, beta, t1, t2, alpha, four_beta, eight_beta, X3, Y3, Z3, g2;
    u256_mod_mul(&delta, &p->Z, &p->Z, &k_p256_p);
    u256_mod_mul(&gamma, &p->Y, &p->Y, &k_p256_p);
    u256_mod_mul(&beta, &p->X, &gamma, &k_p256_p);

    u256_mod_sub(&t1, &p->X, &delta, &k_p256_p);
    u256_mod_add(&t2, &p->X, &delta, &k_p256_p);
    u256_mod_mul(&t1, &t1, &t2, &k_p256_p);
    u256_mod_add(&alpha, &t1, &t1, &k_p256_p);
    u256_mod_add(&alpha, &alpha, &t1, &k_p256_p);

    u256_mod_add(&four_beta, &beta, &beta, &k_p256_p);
    u256_mod_add(&four_beta, &four_beta, &four_beta, &k_p256_p);
    u256_mod_add(&eight_beta, &four_beta, &four_beta, &k_p256_p);

    u256_mod_mul(&X3, &alpha, &alpha, &k_p256_p);
    u256_mod_sub(&X3, &X3, &eight_beta, &k_p256_p);

    u256_mod_add(&Z3, &p->Y, &p->Z, &k_p256_p);
    u256_mod_mul(&Z3, &Z3, &Z3, &k_p256_p);
    u256_mod_sub(&Z3, &Z3, &gamma, &k_p256_p);
    u256_mod_sub(&Z3, &Z3, &delta, &k_p256_p);

    u256_mod_sub(&t1, &four_beta, &X3, &k_p256_p);
    u256_mod_mul(&Y3, &alpha, &t1, &k_p256_p);
    u256_mod_mul(&g2, &gamma, &gamma, &k_p256_p);
    u256_mod_add(&g2, &g2, &g2, &k_p256_p);
    u256_mod_add(&g2, &g2, &g2, &k_p256_p);
    u256_mod_add(&g2, &g2, &g2, &k_p256_p);
    u256_mod_sub(&Y3, &Y3, &g2, &k_p256_p);

    out->X = X3;
    out->Y = Y3;
    out->Z = Z3;
}

static void p256_jac_add(s40_p256_jac_t *out, const s40_p256_jac_t *p, const s40_p256_jac_t *q)
{
    if (u256_is_zero(&p->Z)) {
        *out = *q;
        return;
    }
    if (u256_is_zero(&q->Z)) {
        *out = *p;
        return;
    }
    s40_u256_t Z1Z1, Z2Z2, U1, U2, S1, S2, H, I, J, r, V, X3, Y3, Z3, t1, t2;
    u256_mod_mul(&Z1Z1, &p->Z, &p->Z, &k_p256_p);
    u256_mod_mul(&Z2Z2, &q->Z, &q->Z, &k_p256_p);
    u256_mod_mul(&U1, &p->X, &Z2Z2, &k_p256_p);
    u256_mod_mul(&U2, &q->X, &Z1Z1, &k_p256_p);

    u256_mod_mul(&t1, &q->Z, &Z2Z2, &k_p256_p);
    u256_mod_mul(&S1, &p->Y, &t1, &k_p256_p);
    u256_mod_mul(&t2, &p->Z, &Z1Z1, &k_p256_p);
    u256_mod_mul(&S2, &q->Y, &t2, &k_p256_p);

    if (u256_cmp(&U1, &U2) == 0) {
        if (u256_cmp(&S1, &S2) == 0) {
            p256_jac_double(out, p);
        } else {
            memset(out, 0, sizeof(*out));
        }
        return;
    }

    u256_mod_sub(&H, &U2, &U1, &k_p256_p);
    u256_mod_add(&I, &H, &H, &k_p256_p);
    u256_mod_mul(&I, &I, &I, &k_p256_p);
    u256_mod_mul(&J, &H, &I, &k_p256_p);

    u256_mod_sub(&r, &S2, &S1, &k_p256_p);
    u256_mod_add(&r, &r, &r, &k_p256_p);
    u256_mod_mul(&V, &U1, &I, &k_p256_p);

    u256_mod_mul(&X3, &r, &r, &k_p256_p);
    u256_mod_sub(&X3, &X3, &J, &k_p256_p);
    u256_mod_sub(&X3, &X3, &V, &k_p256_p);
    u256_mod_sub(&X3, &X3, &V, &k_p256_p);

    u256_mod_sub(&t1, &V, &X3, &k_p256_p);
    u256_mod_mul(&Y3, &r, &t1, &k_p256_p);
    u256_mod_mul(&t2, &S1, &J, &k_p256_p);
    u256_mod_add(&t2, &t2, &t2, &k_p256_p);
    u256_mod_sub(&Y3, &Y3, &t2, &k_p256_p);

    u256_mod_add(&Z3, &p->Z, &q->Z, &k_p256_p);
    u256_mod_mul(&Z3, &Z3, &Z3, &k_p256_p);
    u256_mod_sub(&Z3, &Z3, &Z1Z1, &k_p256_p);
    u256_mod_sub(&Z3, &Z3, &Z2Z2, &k_p256_p);
    u256_mod_mul(&Z3, &Z3, &H, &k_p256_p);

    out->X = X3;
    out->Y = Y3;
    out->Z = Z3;
}

static void p256_scalar_mul(s40_p256_jac_t *out, const s40_u256_t *k,
                            const s40_u256_t *bx, const s40_u256_t *by)
{
    s40_p256_jac_t acc;
    memset(&acc, 0, sizeof(acc));
    s40_p256_jac_t addend;
    addend.X = *bx;
    addend.Y = *by;
    memset(&addend.Z, 0, sizeof(addend.Z));
    addend.Z.w[0] = 1u;

    for (unsigned bit = 0; bit < 256u; bit++) {
        if (((k->w[bit >> 5] >> (bit & 31u)) & 1u) != 0u) {
            p256_jac_add(&acc, &acc, &addend);
        }
        p256_jac_double(&addend, &addend);
    }
    *out = acc;
}

static bool s40_ecdsa_p256_verify_host(const uint8_t pubkey_xy[64],
                                       const uint8_t hash32[32],
                                       const uint8_t sig_rs[64])
{
    s40_u256_t r, s, e, qx, qy;
    u256_from_be(&r, &sig_rs[0]);
    u256_from_be(&s, &sig_rs[32]);
    u256_from_be(&e, hash32);
    u256_from_be(&qx, &pubkey_xy[0]);
    u256_from_be(&qy, &pubkey_xy[32]);

    if (u256_is_zero(&r) || u256_cmp(&r, &k_p256_n) >= 0 ||
        u256_is_zero(&s) || u256_cmp(&s, &k_p256_n) >= 0) {
        return false;
    }
    if (u256_cmp(&qx, &k_p256_p) >= 0 || u256_cmp(&qy, &k_p256_p) >= 0) {
        return false;
    }

    /* Check Q lies on y^2 = x^3 - 3x + b (mod p) */
    s40_u256_t lhs, rhs, x2, three_x, three = {{3u, 0u, 0u, 0u, 0u, 0u, 0u, 0u}};
    u256_mod_mul(&lhs, &qy, &qy, &k_p256_p);
    u256_mod_mul(&x2, &qx, &qx, &k_p256_p);
    u256_mod_mul(&rhs, &x2, &qx, &k_p256_p);
    u256_mod_mul(&three_x, &qx, &three, &k_p256_p);
    u256_mod_sub(&rhs, &rhs, &three_x, &k_p256_p);
    u256_mod_add(&rhs, &rhs, &k_p256_b, &k_p256_p);
    if (u256_cmp(&lhs, &rhs) != 0) {
        return false;
    }

    if (u256_cmp(&e, &k_p256_n) >= 0) {
        (void)u256_sub_raw(&e, &e, &k_p256_n);
    }

    s40_u256_t w, u1, u2;
    u256_mod_inv(&w, &s, &k_p256_n);
    u256_mod_mul(&u1, &e, &w, &k_p256_n);
    u256_mod_mul(&u2, &r, &w, &k_p256_n);

    s40_p256_jac_t p1, p2, R;
    p256_scalar_mul(&p1, &u1, &k_p256_gx, &k_p256_gy);
    p256_scalar_mul(&p2, &u2, &qx, &qy);
    p256_jac_add(&R, &p1, &p2);
    if (u256_is_zero(&R.Z)) {
        return false;
    }

    s40_u256_t z2, z2_inv, v;
    u256_mod_mul(&z2, &R.Z, &R.Z, &k_p256_p);
    u256_mod_inv(&z2_inv, &z2, &k_p256_p);
    u256_mod_mul(&v, &R.X, &z2_inv, &k_p256_p);
    if (u256_cmp(&v, &k_p256_n) >= 0) {
        (void)u256_sub_raw(&v, &v, &k_p256_n);
    }
    return u256_cmp(&v, &r) == 0;
}
#endif

static bool s40_sig_has_nonzero(const uint8_t sig[64])
{
    if (sig == NULL) {
        return false;
    }
    uint8_t acc = 0u;
    for (unsigned i = 0; i < 64u; i++) {
        acc |= sig[i];
    }
    return acc != 0u;
}

static bool s40_verify_ecdsa_p256(const uint8_t digest[32], const uint8_t sig[64])
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    return uECC_verify(g_ota_pubkey_xy, digest, 32u, sig, uECC_secp256r1()) == 1;
#else
    return s40_ecdsa_p256_verify_host(g_ota_pubkey_xy, digest, sig);
#endif
}

/* ==========================================================================
 * 4. NOR Flash Physical Layer (CONFIG_CPU_BR50 vs S40_HOST_TEST)
 * ========================================================================== */

#ifdef S40_HOST_TEST
static uint8_t  g_sim_nor[S40_FLASH_SIZE_BYTES];
static uint32_t g_sim_erase_counts[S40_FLASH_SIZE_BYTES / S40_FLASH_SECTOR_SIZE];
static uint32_t g_sim_active_bank_base = S40_FLASH_BANK1_BASE;
static uint32_t g_sim_boot_state_handover = 0u;
static uint32_t g_sim_reset_count = 0u;
static bool     g_sim_flash_inited = false;

static void s40_host_ensure_init(void)
{
    if (!g_sim_flash_inited) {
        s40_host_flash_reset(1u);
    }
}

uint8_t *s40_host_flash_ptr(void)
{
    s40_host_ensure_init();
    return g_sim_nor;
}

int s40_host_flash_read(uint32_t addr, void *buf, uint32_t len)
{
    s40_host_ensure_init();
    if (buf == NULL || addr > S40_FLASH_SIZE_BYTES || len > S40_FLASH_SIZE_BYTES - addr) {
        return S40_ERR_FLASH_IO;
    }
    memcpy(buf, &g_sim_nor[addr], len);
    return S40_OK;
}

int s40_host_flash_write_nor(uint32_t addr, const void *buf, uint32_t len)
{
    s40_host_ensure_init();
    if (buf == NULL || addr >= S40_FLASH_BTIF_ADDR || len > S40_FLASH_BTIF_ADDR - addr) {
        return S40_ERR_FLASH_IO;
    }
    const uint8_t *src = (const uint8_t *)buf;
    for (uint32_t i = 0; i < len; i++) {
        /* True SPI NOR physics: programming only clears bits (1 -> 0) */
        g_sim_nor[addr + i] &= src[i];
    }
    return S40_OK;
}

int s40_host_flash_erase_4k(uint32_t addr)
{
    s40_host_ensure_init();
    if ((addr & (S40_FLASH_SECTOR_SIZE - 1u)) != 0u || addr >= S40_FLASH_BTIF_ADDR) {
        return S40_ERR_FLASH_IO;
    }
    /* Never permit erasing the active XIP bank! */
    if (addr >= g_sim_active_bank_base &&
        addr < g_sim_active_bank_base + S40_FLASH_BANK_HDR_SIZE + S40_FLASH_BANK_MAX_PAYLOAD) {
        return S40_ERR_FLASH_IO;
    }
    memset(&g_sim_nor[addr], 0xFF, S40_FLASH_SECTOR_SIZE);
    g_sim_erase_counts[addr / S40_FLASH_SECTOR_SIZE]++;
    return S40_OK;
}

uint32_t s40_host_get_erase_count(uint32_t sector_addr)
{
    s40_host_ensure_init();
    if (sector_addr >= S40_FLASH_SIZE_BYTES) {
        return 0u;
    }
    return g_sim_erase_counts[sector_addr / S40_FLASH_SECTOR_SIZE];
}

void s40_host_set_active_bank_base(uint32_t bank_base)
{
    s40_host_ensure_init();
    g_sim_active_bank_base = (bank_base >= S40_FLASH_BANK2_BASE)
                                 ? S40_FLASH_BANK2_BASE
                                 : S40_FLASH_BANK1_BASE;
}

uint32_t s40_host_get_boot_state_handover(void)
{
    return g_sim_boot_state_handover;
}

uint32_t s40_host_get_reset_count(void)
{
    return g_sim_reset_count;
}

void s40_host_simulate_uboot_reset_and_select_bank(void)
{
    s40_host_ensure_init();
    g_sim_reset_count++;

    s40_h1000_hdr_t h1, h2;
    bool v1 = s40_ota_read_and_validate_h1000(S40_FLASH_BANK1_BASE, &h1);
    bool v2 = s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, &h2);

    if (v1 && v2) {
        int16_t diff = (int16_t)(h2.seq - h1.seq);
        g_sim_active_bank_base = (diff > 0) ? S40_FLASH_BANK2_BASE : S40_FLASH_BANK1_BASE;
    } else if (v2) {
        g_sim_active_bank_base = S40_FLASH_BANK2_BASE;
    } else {
        g_sim_active_bank_base = S40_FLASH_BANK1_BASE;
    }
}

void s40_host_flash_reset(uint16_t initial_bank1_seq)
{
    g_sim_flash_inited = true;
    memset(g_sim_nor, 0xFF, sizeof(g_sim_nor));
    memset(g_sim_erase_counts, 0, sizeof(g_sim_erase_counts));
    g_sim_active_bank_base = S40_FLASH_BANK1_BASE;
    g_sim_boot_state_handover = 0u;
    g_sim_reset_count = 0u;

    /* Seed valid factory Bank 1 image so Dual-Bank seq + rollback work */
    uint8_t seed_payload[256];
    for (uint32_t i = 0; i < sizeof(seed_payload); i++) {
        seed_payload[i] = (uint8_t)(0xA5u ^ (i & 0xFFu));
    }
    memcpy(&g_sim_nor[S40_FLASH_BANK1_PAYLOAD_ADDR], seed_payload, sizeof(seed_payload));

    s40_h1000_hdr_t hdr;
    memset(&hdr, 0xFF, sizeof(hdr));
    hdr.ecrc = s40_crc16_xmodem(seed_payload, sizeof(seed_payload));
    hdr.seq  = initial_bank1_seq;
    hdr.el   = (uint32_t)sizeof(seed_payload);
    const uint8_t *raw = (const uint8_t *)&hdr;
    hdr.ed = s40_crc16_xmodem(&raw[4], 28u);
    hdr.eh = s40_crc16_xmodem(&raw[2], 30u);

    uint8_t enc_hdr[32];
    s40_jl_crypt(enc_hdr, (const uint8_t *)&hdr, 32u, S40_H1000_JL_CRYPT_KEY);
    memcpy(&g_sim_nor[S40_FLASH_BANK1_BASE], enc_hdr, 32u);
}
#endif /* S40_HOST_TEST */

static int s40_flash_raw_read(uint32_t addr, void *buf, uint32_t len)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (buf == NULL || addr > S40_FLASH_SIZE_BYTES || len > S40_FLASH_SIZE_BYTES - addr) {
        return S40_ERR_FLASH_IO;
    }
    int r = norflash_origin_read((uint8_t *)buf, addr, len);
    return (r < 0) ? S40_ERR_FLASH_IO : S40_OK;
#elif defined(S40_HOST_TEST)
    return s40_host_flash_read(addr, buf, len);
#else
    (void)addr;
    (void)buf;
    (void)len;
    return S40_ERR_FLASH_IO;
#endif
}

S40_RAM_CODE
static int s40_flash_raw_write(uint32_t addr, const void *buf, uint32_t len)
{
    if (buf == NULL || addr >= S40_FLASH_BTIF_ADDR || len > S40_FLASH_BTIF_ADDR - addr) {
        return S40_ERR_FLASH_IO;
    }
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (flash_w_region_check_en != NULL) {
        flash_w_region_check_en(0u);
    }
    int written = norflash_write(NULL, (void *)(uintptr_t)buf, len, addr);
    if (flash_w_region_check_en != NULL) {
        flash_w_region_check_en(1u);
    }
    return ((uint32_t)written == len) ? S40_OK : S40_ERR_FLASH_IO;
#elif defined(S40_HOST_TEST)
    return s40_host_flash_write_nor(addr, buf, len);
#else
    return S40_ERR_FLASH_IO;
#endif
}

static int s40_flash_erase_sector_4k(uint32_t addr)
{
    uint32_t active_base = s40_ota_get_active_bank_base();
    if ((addr & (S40_FLASH_SECTOR_SIZE - 1u)) != 0u || addr >= S40_FLASH_BTIF_ADDR) {
        return S40_ERR_FLASH_IO;
    }
    /* Hard XIP safety invariant: NEVER erase a sector inside the active bank */
    if (addr >= active_base &&
        addr < active_base + S40_FLASH_BANK_HDR_SIZE + S40_FLASH_BANK_MAX_PAYLOAD) {
        return S40_ERR_FLASH_IO;
    }
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (flash_w_region_check_en != NULL) {
        flash_w_region_check_en(0u);
    }
    int rc = norflash_erase(S40_BR50_IOCTL_ERASE_SECTOR, addr);
    if (flash_w_region_check_en != NULL) {
        flash_w_region_check_en(1u);
    }
    return (rc == 0) ? S40_OK : S40_ERR_FLASH_IO;
#elif defined(S40_HOST_TEST)
    return s40_host_flash_erase_4k(addr);
#else
    return S40_ERR_FLASH_IO;
#endif
}

static void s40_trigger_system_reset(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    cpu_reset();
    while (1) {
        __asm__ volatile("idle");
    }
#elif defined(S40_HOST_TEST)
    s40_host_simulate_uboot_reset_and_select_bank();
#endif
}

/* ==========================================================================
 * 5. Active/Passive Bank Resolution & h1000 Validation
 * ========================================================================== */

uint32_t s40_ota_get_active_bank_base(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    s40_br50_boot_info_t *bi = get_boot_info();
    if (bi != NULL && bi->sfc.sfc_base_addr >= S40_FLASH_BANK2_BASE) {
        return S40_FLASH_BANK2_BASE;
    }
    return S40_FLASH_BANK1_BASE;
#elif defined(S40_HOST_TEST)
    s40_host_ensure_init();
    return g_sim_active_bank_base;
#else
    return S40_FLASH_BANK1_BASE;
#endif
}

uint32_t s40_ota_get_passive_bank_base(void)
{
    return (s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE)
               ? S40_FLASH_BANK2_BASE
               : S40_FLASH_BANK1_BASE;
}

bool s40_ota_read_and_validate_h1000(uint32_t bank_base, s40_h1000_hdr_t *out_dec_hdr)
{
    uint8_t enc_raw[32];
    uint8_t dec_raw[32];
    if (s40_flash_raw_read(bank_base, enc_raw, 32u) != S40_OK) {
        return false;
    }

    s40_jl_crypt(dec_raw, enc_raw, 32u, S40_H1000_JL_CRYPT_KEY);
    s40_h1000_hdr_t hdr;
    memcpy(&hdr, dec_raw, sizeof(hdr));
    if (out_dec_hdr != NULL) {
        *out_dec_hdr = hdr;
    }

    uint16_t calc_eh = s40_crc16_xmodem(&dec_raw[2], 30u);
    if (hdr.eh != calc_eh) {
        return false;
    }
    if (hdr.el == 0u || hdr.el > S40_FLASH_BANK_MAX_PAYLOAD) {
        return false;
    }

    /* Verify bank payload ciphertext CRC16-XMODEM matches hdr.ecrc */
    uint16_t crc = 0x0000u;
    uint32_t rem = hdr.el;
    uint32_t off = bank_base + S40_FLASH_BANK_HDR_SIZE;
    uint8_t chunk[256];
    while (rem > 0u) {
        uint32_t take = (rem > sizeof(chunk)) ? (uint32_t)sizeof(chunk) : rem;
        if (s40_flash_raw_read(off, chunk, take) != S40_OK) {
            return false;
        }
        crc = s40_crc16_xmodem_update(crc, chunk, take);
        off += take;
        rem -= take;
    }
    return crc == hdr.ecrc;
}

/* ==========================================================================
 * 6. Deblobbed Dual-Bank Streaming OTA State Machine
 * ========================================================================== */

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

int s40_ota_begin(uint32_t image_size,
                  uint32_t expected_crc16,
                  const uint8_t sha256[32],
                  const uint8_t ecdsa_sig[64])
{
    memset(&g_ota, 0, sizeof(g_ota));

    if (image_size == 0u || sha256 == NULL || expected_crc16 > 0xFFFFu) {
        return S40_ERR_INVALID_ARG;
    }
    if (image_size > S40_FLASH_BANK_MAX_PAYLOAD) {
        return S40_ERR_IMAGE_TOO_LARGE;
    }

    bool sig_present = s40_sig_has_nonzero(ecdsa_sig);
    if (g_ota_require_sig && !sig_present) {
        return S40_ERR_SIGNATURE_INVALID;
    }
    if (sig_present) {
        /* Verify ECDSA P-256 signature BEFORE erasing a single NOR sector */
        if (!s40_verify_ecdsa_p256(sha256, ecdsa_sig)) {
            return S40_ERR_SIGNATURE_INVALID;
        }
        memcpy(g_ota.expected_sig, ecdsa_sig, 64u);
        g_ota.has_sig = true;
    }

    uint32_t passive_base = s40_ota_get_passive_bank_base();
    int rc = s40_flash_erase_sector_4k(passive_base);
    if (rc != S40_OK) {
        return rc;
    }

    g_ota.active            = true;
    g_ota.passive_bank_base = passive_base;
    g_ota.image_size        = image_size;
    g_ota.expected_crc16    = (uint16_t)expected_crc16;
    memcpy(g_ota.expected_sha256, sha256, 32u);
    g_ota.written_offset    = 0u;
    g_ota.erased_end_addr   = passive_base + S40_FLASH_SECTOR_SIZE;
    g_ota.running_crc16     = 0x0000u;
    s40_sha256_init(&g_ota.running_sha256);

    s40_log("[OTA] Begin: passive=0x%06x size=%u crc16=0x%04x sig=%u\n",
            (unsigned)passive_base,
            (unsigned)image_size,
            (unsigned)expected_crc16,
            (unsigned)g_ota.has_sig);
    return S40_OK;
}

int s40_ota_write_chunk(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (!g_ota.active) {
        return S40_ERR_NOT_INITIALIZED;
    }
    if (len == 0u) {
        return S40_OK;
    }
    if (data == NULL) {
        return S40_ERR_INVALID_ARG;
    }
    if (offset != g_ota.written_offset) {
        return S40_ERR_OFFSET_MISMATCH;
    }
    if (len > g_ota.image_size - offset) {
        return S40_ERR_IMAGE_TOO_LARGE;
    }

    /* Payload starts at passive_bank + 0x20 (+32 bytes past h1000) */
    uint32_t dst_addr = g_ota.passive_bank_base + S40_FLASH_BANK_HDR_SIZE + offset;
    uint32_t end_addr = dst_addr + len;

    while (g_ota.erased_end_addr < end_addr) {
        int rc = s40_flash_erase_sector_4k(g_ota.erased_end_addr);
        if (rc != S40_OK) {
            g_ota.active = false;
            return rc;
        }
        g_ota.erased_end_addr += S40_FLASH_SECTOR_SIZE;
    }

    int wrc = s40_flash_raw_write(dst_addr, data, len);
    if (wrc != S40_OK) {
        g_ota.active = false;
        return wrc;
    }

    g_ota.running_crc16 = s40_crc16_xmodem_update(g_ota.running_crc16, data, len);
    s40_sha256_update(&g_ota.running_sha256, data, len);
    g_ota.written_offset += len;
    return S40_OK;
}

int s40_ota_finalize_and_arm_tentative(void)
{
    if (!g_ota.active) {
        return S40_ERR_NOT_INITIALIZED;
    }
    if (g_ota.written_offset != g_ota.image_size) {
        return S40_ERR_INCOMPLETE_IMAGE;
    }

    uint8_t stream_sha256[32];
    s40_sha256_ctx_t stream_ctx = g_ota.running_sha256;
    s40_sha256_final(&stream_ctx, stream_sha256);

    if (g_ota.running_crc16 != g_ota.expected_crc16) {
        g_ota.active = false;
        return S40_ERR_CRC_MISMATCH;
    }
    if (memcmp(stream_sha256, g_ota.expected_sha256, 32u) != 0) {
        g_ota.active = false;
        return S40_ERR_SHA256_MISMATCH;
    }

    /* TOCTOU-free full physical NOR readback verification BEFORE h1000 commit */
    uint16_t readback_crc16 = 0x0000u;
    s40_sha256_ctx_t rb_sha_ctx;
    s40_sha256_init(&rb_sha_ctx);

    uint8_t rb_buf[256];
    uint32_t rem = g_ota.image_size;
    uint32_t addr = g_ota.passive_bank_base + S40_FLASH_BANK_HDR_SIZE;
    while (rem > 0u) {
        uint32_t take = (rem > sizeof(rb_buf)) ? (uint32_t)sizeof(rb_buf) : rem;
        int rrc = s40_flash_raw_read(addr, rb_buf, take);
        if (rrc != S40_OK) {
            g_ota.active = false;
            return rrc;
        }
        readback_crc16 = s40_crc16_xmodem_update(readback_crc16, rb_buf, take);
        s40_sha256_update(&rb_sha_ctx, rb_buf, take);
        addr += take;
        rem -= take;
    }

    uint8_t readback_sha256[32];
    s40_sha256_final(&rb_sha_ctx, readback_sha256);

    if (readback_crc16 != g_ota.expected_crc16) {
        g_ota.active = false;
        return S40_ERR_CRC_MISMATCH;
    }
    if (memcmp(readback_sha256, g_ota.expected_sha256, 32u) != 0) {
        g_ota.active = false;
        return S40_ERR_SHA256_MISMATCH;
    }
    if (g_ota.has_sig && !s40_verify_ecdsa_p256(readback_sha256, g_ota.expected_sig)) {
        g_ota.active = false;
        return S40_ERR_SIGNATURE_INVALID;
    }

    /* Determine active bank sequence number */
    s40_h1000_hdr_t active_hdr;
    uint16_t active_seq = 0u;
    if (s40_ota_read_and_validate_h1000(s40_ota_get_active_bank_base(), &active_hdr)) {
        active_seq = active_hdr.seq;
    }
    uint16_t next_seq = (uint16_t)(active_seq + 1u);

    /* Arm dedicated 4 KB tentative boot metadata sector (0x1F5000) first */
    int erc = s40_flash_erase_sector_4k(S40_FLASH_TENTATIVE_META_ADDR);
    if (erc != S40_OK) {
        g_ota.active = false;
        return erc;
    }

    s40_tentative_meta_t meta;
    memset(&meta, 0xFF, sizeof(meta));
    meta.magic            = S40_TENTATIVE_MAGIC;
    meta.target_bank_base = g_ota.passive_bank_base;
    meta.target_seq       = next_seq;
    meta.header_crc16     = s40_crc16_xmodem((const uint8_t *)&meta, 10u);
    meta.timeout_ms       = S40_OTA_TENTATIVE_TIMEOUT_MS;
    meta.state_bits       = S40_TENTATIVE_STATE_ARMED;

    int mrc = s40_flash_raw_write(S40_FLASH_TENTATIVE_META_ADDR, &meta, sizeof(meta));
    if (mrc != S40_OK) {
        g_ota.active = false;
        return mrc;
    }

    /* Construct & jl_crypt(0xFFFF)-encrypt h1000 and commit to passive_bank+0x00 LAST */
    s40_h1000_hdr_t new_hdr;
    memset(&new_hdr, 0xFF, sizeof(new_hdr));
    new_hdr.ecrc = g_ota.expected_crc16;
    new_hdr.seq  = next_seq;
    new_hdr.el   = g_ota.image_size;
    const uint8_t *plain_bytes = (const uint8_t *)&new_hdr;
    new_hdr.ed = s40_crc16_xmodem(&plain_bytes[4], 28u);
    new_hdr.eh = s40_crc16_xmodem(&plain_bytes[2], 30u);

    uint8_t enc_h1000[32];
    s40_jl_crypt(enc_h1000, plain_bytes, 32u, S40_H1000_JL_CRYPT_KEY);

    int hrc = s40_flash_raw_write(g_ota.passive_bank_base, enc_h1000, 32u);
    g_ota.active = false;
    if (hrc != S40_OK) {
        return hrc;
    }

    s40_log("[OTA] Committed h1000 @0x%06x seq=%u eh=0x%04x (tentative 15s armed)\n",
            (unsigned)meta.target_bank_base,
            (unsigned)next_seq,
            (unsigned)new_hdr.eh);
    return S40_OK;
}

/* ==========================================================================
 * 7. Tentative Boot Guard & XIP-Safe 0x00*32 Bank Rollback
 * ========================================================================== */

static bool s40_read_tentative_meta(s40_tentative_meta_t *out)
{
    if (s40_flash_raw_read(S40_FLASH_TENTATIVE_META_ADDR, out, sizeof(*out)) != S40_OK) {
        return false;
    }
    if (out->magic != S40_TENTATIVE_MAGIC) {
        return false;
    }
    uint16_t calc_crc = s40_crc16_xmodem((const uint8_t *)out, 10u);
    return out->header_crc16 == calc_crc;
}

bool s40_ota_is_tentative_pending(void)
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

int s40_ota_confirm_running_bank(void)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta)) {
        return S40_OK;
    }
    if (meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return S40_OK;
    }
    if (meta.state_bits == S40_TENTATIVE_STATE_CONFIRMED) {
        return S40_OK;
    }

    /* 1 -> 0 NOR single-byte write: no sector erase needed! */
    uint8_t confirmed_byte = S40_TENTATIVE_STATE_CONFIRMED;
    uint32_t state_addr = S40_FLASH_TENTATIVE_META_ADDR +
                          (uint32_t)offsetof(s40_tentative_meta_t, state_bits);
    int rc = s40_flash_raw_write(state_addr, &confirmed_byte, 1u);
    if (rc == S40_OK) {
        s40_log("[OTA] Running bank 0x%06x confirmed healthy\n",
                (unsigned)meta.target_bank_base);
    }
    return rc;
}

S40_RAM_CODE
int s40_ota_force_rollback(void)
{
    uint32_t active_base  = s40_ota_get_active_bank_base();
    uint32_t passive_base = s40_ota_get_passive_bank_base();

    /* Guard against bricking if opposite bank has no valid firmware */
    if (!s40_ota_read_and_validate_h1000(passive_base, NULL)) {
        return S40_ERR_NO_FALLBACK_BANK;
    }

    /* Mark tentative metadata as rolled back (1 -> 0 NOR write) if applicable */
    s40_tentative_meta_t meta;
    if (s40_read_tentative_meta(&meta) && meta.target_bank_base == active_base) {
        uint8_t rb_state = S40_TENTATIVE_STATE_ROLLED_BACK;
        uint32_t state_addr = S40_FLASH_TENTATIVE_META_ADDR +
                              (uint32_t)offsetof(s40_tentative_meta_t, state_bits);
        (void)s40_flash_raw_write(state_addr, &rb_state, 1u);
    }

    /*
     * XIP-SAFE ROLLBACK:
     * Overwrite active bank's 32-byte h1000 with 0x00 * 32 via NOR 1->0 bit
     * programming WITHOUT erasing the 4 KB XIP sector. Under jl_crypt(0xFFFF),
     * 0x00 * 32 decrypts to eh = 0xDFFF != 0xAC87, forcing uboot.boot to boot
     * the intact opposite bank.
     */
    uint8_t zeros32[32];
    memset(zeros32, 0x00, sizeof(zeros32));
    int rc = s40_flash_raw_write(active_base, zeros32, sizeof(zeros32));
    if (rc != S40_OK) {
        return rc;
    }

    s40_trigger_system_reset();
    return S40_OK;
}

int s40_ota_early_boot_guard(void)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta)) {
        return S40_OK;
    }
    if (meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return S40_OK;
    }
    if (meta.state_bits == S40_TENTATIVE_STATE_CONFIRMED ||
        meta.state_bits == S40_TENTATIVE_STATE_ROLLED_BACK) {
        return S40_OK;
    }

    if (meta.state_bits == S40_TENTATIVE_STATE_ARMED) {
        /* First boot into newly flashed bank: clear bit 0 (0xFF -> 0xFE) */
        uint8_t booting_state = S40_TENTATIVE_STATE_BOOTING;
        uint32_t state_addr = S40_FLASH_TENTATIVE_META_ADDR +
                              (uint32_t)offsetof(s40_tentative_meta_t, state_bits);
        return s40_flash_raw_write(state_addr, &booting_state, 1u);
    }

    /* Previous tentative boot crashed or WDT-reset unconfirmed -> rollback! */
    return s40_ota_force_rollback();
}

int s40_ota_check_tentative_timeout(uint32_t elapsed_boot_ms)
{
    s40_tentative_meta_t meta;
    if (!s40_read_tentative_meta(&meta)) {
        return S40_OK;
    }
    if (meta.target_bank_base != s40_ota_get_active_bank_base()) {
        return S40_OK;
    }
    if (meta.state_bits == S40_TENTATIVE_STATE_CONFIRMED ||
        meta.state_bits == S40_TENTATIVE_STATE_ROLLED_BACK) {
        return S40_OK;
    }

    uint32_t limit_ms = (meta.timeout_ms > 0u) ? meta.timeout_ms : S40_OTA_TENTATIVE_TIMEOUT_MS;
    if (elapsed_boot_ms >= limit_ms) {
        s40_log("[OTA] Tentative boot %u ms expired unconfirmed -> rolling back!\n",
                (unsigned)limit_ms);
        return s40_ota_force_rollback();
    }
    return S40_OK;
}

/* ==========================================================================
 * 8. MaskROM USB ISP DFU Handover (0x000FFF78 state = 2)
 * ========================================================================== */

S40_RAM_CODE
void s40_reboot_to_maskrom_dfu(void)
{
#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    local_irq_disable();
    if (ram_protect_close != NULL) {
        ram_protect_close();
    }
    nvram_set_boot_state(2u); /* UPGRADE_USB_SOFT_KEY */
    cpu_reset();
    while (1) {
        __asm__ volatile("idle");
    }
#elif defined(S40_HOST_TEST)
    g_sim_boot_state_handover = 2u;
    g_sim_reset_count++;
#endif
}

/* ==========================================================================
 * 9. Persistent Crash Diagnostics in 4 KB Sector 0x1F4000
 * ========================================================================== */

S40_RAM_CODE
int s40_crash_record_save(const uint32_t regs[16], uint32_t reti, uint32_t rets, uint32_t psr)
{
    s40_crash_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic            = S40_CRASH_MAGIC;
    rec.version          = S40_CRASH_RECORD_VERSION;
    rec.active_bank_base = s40_ota_get_active_bank_base();
    rec.uptime_ms        = s40_board_uptime_ms();
    if (regs != NULL) {
        memcpy(rec.regs, regs, sizeof(rec.regs));
    }
    rec.reti = reti;
    rec.rets = rets;
    rec.psr  = psr;
    (void)s40_log_peek_tail(rec.last_log, sizeof(rec.last_log));

    const uint8_t *raw = (const uint8_t *)&rec;
    rec.crc16 = s40_crc16_xmodem(&raw[8], sizeof(rec) - 8u);

    /* Find next erased 128-byte slot in 0x1F4000..0x1F4FFF */
    uint32_t slot_addr = 0u;
    bool found_free = false;
    for (uint32_t i = 0; i < S40_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t candidate = S40_FLASH_CRASH_SECTOR_ADDR + i * (uint32_t)sizeof(s40_crash_record_t);
        uint32_t magic_word = 0u;
        if (s40_flash_raw_read(candidate, &magic_word, sizeof(magic_word)) == S40_OK &&
            magic_word == 0xFFFFFFFFu) {
            slot_addr = candidate;
            found_free = true;
            break;
        }
    }

    if (!found_free) {
        int erc = s40_flash_erase_sector_4k(S40_FLASH_CRASH_SECTOR_ADDR);
        if (erc != S40_OK) {
            return erc;
        }
        slot_addr = S40_FLASH_CRASH_SECTOR_ADDR;
    }

    return s40_flash_raw_write(slot_addr, &rec, sizeof(rec));
}

int s40_crash_read_last(uint8_t *out_buf, uint32_t max_len)
{
    if (out_buf == NULL || max_len == 0u) {
        return S40_ERR_INVALID_ARG;
    }

    s40_crash_record_t last_valid;
    bool have_valid = false;

    for (uint32_t i = 0; i < S40_CRASH_SLOTS_PER_SECTOR; i++) {
        uint32_t addr = S40_FLASH_CRASH_SECTOR_ADDR + i * (uint32_t)sizeof(s40_crash_record_t);
        s40_crash_record_t cur;
        if (s40_flash_raw_read(addr, &cur, sizeof(cur)) != S40_OK) {
            break;
        }
        if (cur.magic == 0xFFFFFFFFu) {
            break;
        }
        if (cur.magic == S40_CRASH_MAGIC && cur.version == S40_CRASH_RECORD_VERSION) {
            const uint8_t *raw = (const uint8_t *)&cur;
            uint16_t calc = s40_crc16_xmodem(&raw[8], sizeof(cur) - 8u);
            if (calc == cur.crc16) {
                last_valid = cur;
                have_valid = true;
            }
        }
    }

    if (!have_valid) {
        return 0;
    }

    uint32_t copy_len = (max_len < (uint32_t)sizeof(last_valid))
                            ? max_len
                            : (uint32_t)sizeof(last_valid);
    memcpy(out_buf, &last_valid, copy_len);
    return (int)copy_len;
}

void s40_crash_clear(void)
{
    (void)s40_flash_erase_sector_4k(S40_FLASH_CRASH_SECTOR_ADDR);
}

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
/* Override SDK weak/default exception callback to persist faults & guard OTA */
S40_RAM_CODE
void exception_analyze_user_callback(unsigned int *sp)
{
    if (sp != NULL) {
        uint32_t regs[16];
        for (unsigned i = 0; i < 16u; i++) {
            regs[i] = (uint32_t)sp[i];
        }
        uint32_t reti = (uint32_t)sp[16];
        uint32_t rets = (uint32_t)sp[19];
        uint32_t icfg = (uint32_t)sp[21];
        (void)s40_crash_record_save(regs, reti, rets, icfg);
    }
    if (s40_ota_is_tentative_pending()) {
        (void)s40_ota_force_rollback();
    }
}
#endif
