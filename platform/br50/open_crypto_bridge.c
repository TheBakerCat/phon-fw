/*
 * platform/br50/open_crypto_bridge.c
 *
 * R5a Open C11 ABI drop-in replacements superseding closed crypto_toolbox_Osize.a
 * members:
 *   - rijndael.c.o  (rijndaelSetupEncrypt/Decrypt, rijndaelEncrypt/Decrypt; saves ~4 KB Te tables)
 *   - aes_cmac.c.o  (aes128_calc_cyphertext, aes_cmac)
 *   - endian.c.o    (_swap16, _swap32)
 *
 * Meanwhile hal_flash_sfc.c (OTA P-256 ECDSA verify) and gfps_gatt.c (Fast Pair
 * P-256 ECDH + AES-128) call s40/util/crypto.h directly, eliminating all direct
 * firmware calls into closed crypto_toolbox_Osize.a.
 */

#include "s40/util/crypto.h"

#include <stdint.h>
#include <string.h>

uint16_t _swap16(uint16_t v)
{
    return (uint16_t)((v >> 8) | (v << 8));
}

uint32_t _swap32(uint32_t v)
{
    return ((v & 0x000000FFu) << 24) |
           ((v & 0x0000FF00u) << 8)  |
           ((v & 0x00FF0000u) >> 8)  |
           ((v & 0xFF000000u) >> 24);
}

int rijndaelSetupEncrypt(uint32_t *rk, const uint8_t *key, int keybits)
{
    if (rk == NULL || key == NULL || keybits != 128) {
        return 0;
    }
    s40_aes128_ctx_t ctx;
    s40_aes128_init(&ctx, key);
    memcpy(rk, ctx.rk, sizeof(ctx.rk));
    return 10;
}

int rijndaelSetupDecrypt(uint32_t *rk, const uint8_t *key, int keybits)
{
    return rijndaelSetupEncrypt(rk, key, keybits);
}

void rijndaelEncrypt(const uint32_t *rk, int nrounds,
                     const uint8_t plaintext[16], uint8_t ciphertext[16])
{
    (void)nrounds;
    if (rk == NULL || plaintext == NULL || ciphertext == NULL) {
        return;
    }
    s40_aes128_ctx_t ctx;
    memcpy(ctx.rk, rk, sizeof(ctx.rk));
    s40_aes128_encrypt_block(&ctx, plaintext, ciphertext);
}

void rijndaelDecrypt(const uint32_t *rk, int nrounds,
                     const uint8_t ciphertext[16], uint8_t plaintext[16])
{
    (void)nrounds;
    if (rk == NULL || ciphertext == NULL || plaintext == NULL) {
        return;
    }
    s40_aes128_ctx_t ctx;
    memcpy(ctx.rk, rk, sizeof(ctx.rk));
    s40_aes128_decrypt_block(&ctx, ciphertext, plaintext);
}

void aes128_calc_cyphertext(const uint8_t key[16],
                            const uint8_t plaintext[16],
                            uint8_t ciphertext[16])
{
    s40_aes128_ctx_t ctx;
    s40_aes128_init(&ctx, key);
    s40_aes128_encrypt_block(&ctx, plaintext, ciphertext);
}

void aes_cmac(uint8_t mac_out[16],
              const uint8_t key[16],
              const uint8_t *msg,
              uint32_t msg_len)
{
    s40_aes128_cmac(key, msg, (size_t)msg_len, mac_out);
}

/*
 * R5b Open C11 ABI drop-in replacements superseding crypto_toolbox_Osize.a
 * members sha256.c.o and hmac.c.o.
 */
struct s40_sdk_hash_algo;

typedef struct s40_sdk_hash_algo {
    const char *name;
    const uint8_t *oid;
    int32_t oid_size;
    int32_t context_size;
    int32_t block_size;
    int32_t digest_size;
    int32_t (*compute)(const uint8_t *data, uint32_t len, uint8_t *digest);
    void (*init)(void *ctx);
    void (*update)(void *ctx, const uint8_t *data, uint32_t len);
    void (*final)(void *ctx, uint8_t *digest);
} s40_sdk_hash_algo_t;

typedef struct {
    const s40_sdk_hash_algo_t *hash;
    uint8_t hash_ctx[300];
    uint8_t key[64];
    uint8_t digest[32];
} s40_sdk_hmac_ctx_t;

_Static_assert(sizeof(s40_crypto_sha256_ctx_t) <= 300u,
               "s40_crypto_sha256_ctx_t exceeds SDK Sha256Context (300 B)");

static const uint8_t k_sha256_oid[9] = {
    0x60u, 0x86u, 0x48u, 0x01u, 0x65u, 0x03u, 0x04u, 0x02u, 0x01u
};

void sha256Init(void *ctx)
{
    if (ctx != NULL) {
        s40_crypto_sha256_init((s40_crypto_sha256_ctx_t *)ctx);
    }
}

void sha256Update(void *ctx, const uint8_t *data, uint32_t length)
{
    if (ctx != NULL) {
        s40_crypto_sha256_update((s40_crypto_sha256_ctx_t *)ctx, data, (size_t)length);
    }
}

void sha256Final(void *ctx, uint8_t *digest)
{
    if (ctx != NULL && digest != NULL) {
        s40_crypto_sha256_final((s40_crypto_sha256_ctx_t *)ctx, digest);
    }
}

int32_t sha256Compute(const uint8_t *data, uint32_t length, uint8_t *digest)
{
    if (digest == NULL || (data == NULL && length > 0u)) {
        return 0;
    }
    s40_crypto_sha256_compute(data, (size_t)length, digest);
    return 1;
}

const s40_sdk_hash_algo_t sha256HashAlgo = {
    .name         = "SHA-256",
    .oid          = k_sha256_oid,
    .oid_size     = 9,
    .context_size = 300,
    .block_size   = 64,
    .digest_size  = 32,
    .compute      = sha256Compute,
    .init         = sha256Init,
    .update       = sha256Update,
    .final        = sha256Final,
};

void hmacInit(s40_sdk_hmac_ctx_t *ctx, const s40_sdk_hash_algo_t *hash,
              const uint8_t *key, uint32_t key_len)
{
    if (ctx == NULL || hash == NULL || hash->init == NULL ||
        hash->update == NULL || hash->final == NULL ||
        hash->block_size <= 0 || hash->block_size > 64 ||
        hash->digest_size <= 0 || hash->digest_size > 32) {
        return;
    }
    ctx->hash = hash;
    memset(ctx->key, 0, sizeof(ctx->key));
    if (key != NULL && key_len > 0u) {
        if ((int32_t)key_len > hash->block_size) {
            hash->init(ctx->hash_ctx);
            hash->update(ctx->hash_ctx, key, key_len);
            hash->final(ctx->hash_ctx, ctx->key);
        } else {
            memcpy(ctx->key, key, (size_t)key_len);
        }
    }
    uint8_t ipad[64];
    for (int32_t i = 0; i < hash->block_size; i++) {
        ipad[i] = (uint8_t)(ctx->key[i] ^ 0x36u);
    }
    hash->init(ctx->hash_ctx);
    hash->update(ctx->hash_ctx, ipad, (uint32_t)hash->block_size);
}

void hmacUpdate(s40_sdk_hmac_ctx_t *ctx, const uint8_t *data, uint32_t data_len)
{
    if (ctx == NULL || ctx->hash == NULL || ctx->hash->update == NULL) {
        return;
    }
    ctx->hash->update(ctx->hash_ctx, data, data_len);
}

void hmacFinal(s40_sdk_hmac_ctx_t *ctx, uint8_t *digest)
{
    if (ctx == NULL || ctx->hash == NULL || digest == NULL ||
        ctx->hash->init == NULL || ctx->hash->update == NULL ||
        ctx->hash->final == NULL || ctx->hash->block_size > 64 ||
        ctx->hash->digest_size > 32) {
        return;
    }
    const s40_sdk_hash_algo_t *h = ctx->hash;
    h->final(ctx->hash_ctx, ctx->digest);

    uint8_t opad[64];
    for (int32_t i = 0; i < h->block_size; i++) {
        opad[i] = (uint8_t)(ctx->key[i] ^ 0x5Cu);
    }
    h->init(ctx->hash_ctx);
    h->update(ctx->hash_ctx, opad, (uint32_t)h->block_size);
    h->update(ctx->hash_ctx, ctx->digest, (uint32_t)h->digest_size);
    h->final(ctx->hash_ctx, digest);
}

__attribute__((noinline))
static int32_t hmac_generic_slow(const s40_sdk_hash_algo_t *hash,
                                 const uint8_t *key, uint32_t key_len,
                                 const uint8_t *data, uint32_t data_len,
                                 uint8_t *digest)
{
    s40_sdk_hmac_ctx_t ctx;
    hmacInit(&ctx, hash, key, key_len);
    hmacUpdate(&ctx, data, data_len);
    hmacFinal(&ctx, digest);
    return 1;
}

int32_t hmacCompute(const s40_sdk_hash_algo_t *hash,
                    const uint8_t *key, uint32_t key_len,
                    const uint8_t *data, uint32_t data_len,
                    uint8_t *digest)
{
    if (digest == NULL) {
        return 0;
    }
    if (hash == NULL || hash == &sha256HashAlgo || hash->compute == sha256Compute) {
        s40_hmac_sha256(key, (size_t)key_len, data, (size_t)data_len, digest);
        return 1;
    }
    return hmac_generic_slow(hash, key, key_len, data, data_len, digest);
}

/*
 * R5c Open C11 ABI drop-in replacements superseding the remaining closed
 * crypto_toolbox_Osize.a members:
 *   - uECC_new.c.o   (uECC_set_rng, uECC_make_key, uECC_valid_public_key,
 *                     uECC_compute_public_key, uECC_shared_secret,
 *                     uECC_secp192r1, uECC_secp256r1, curve_secp192r1/256r1)
 *   - bigint.c.o     (GF(2)[x] pool math for Entrypt_Key_Length_Change)
 *   - Crypto_hash.c.o (cryto_reset_bits_size, g/f1/f2/f3_function)
 */

#include "s40/util/crypto_bt.h"

typedef int (*uECC_RNG_Function)(uint8_t *dest, unsigned size);

struct uECC_Curve_t {
    int8_t   num_words;
    int8_t   num_bytes;
    int16_t  num_n_bits;
    uint32_t p[8];
    uint32_t n[8];
    uint32_t G[16];
    uint32_t b[8];
    void (*double_jacobian)(uint32_t *X1, uint32_t *Y1, uint32_t *Z1, const struct uECC_Curve_t *curve);
    void (*x_side)(uint32_t *result, const uint32_t *x, const struct uECC_Curve_t *curve);
    void (*mmod_fast)(uint32_t *result, uint32_t *product);
};
typedef const struct uECC_Curve_t *uECC_Curve;

#if defined(__SIZEOF_POINTER__) && __SIZEOF_POINTER__ == 4
_Static_assert(sizeof(struct uECC_Curve_t) == 0xb0u, "uECC_Curve_t size mismatch");
#endif

static void stub_double_jacobian(uint32_t *X1, uint32_t *Y1, uint32_t *Z1, const struct uECC_Curve_t *curve)
{
    (void)X1; (void)Y1; (void)Z1; (void)curve;
}
static void stub_x_side(uint32_t *result, const uint32_t *x, const struct uECC_Curve_t *curve)
{
    (void)result; (void)x; (void)curve;
}
static void stub_mmod_fast(uint32_t *result, uint32_t *product)
{
    (void)result; (void)product;
}

const struct uECC_Curve_t curve_secp192r1 = {
    .num_words = 6,
    .num_bytes = 24,
    .num_n_bits = 192,
    .p = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFEu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u },
    .n = { 0xB4D22831u, 0x146BC9B1u, 0x99DEF836u, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u },
    .G = {
        0x82FF1012u, 0xF4FF0AFDu, 0x43A18800u, 0x7CBF20EBu, 0xB03090F6u, 0x188DA80Eu, 0u, 0u,
        0x1E794811u, 0x73F977A1u, 0x6B24CDD5u, 0x631011EDu, 0xFFC8DA78u, 0x07192B95u, 0u, 0u
    },
    .b = { 0xC146B9B1u, 0xFEB8DEECu, 0x72243049u, 0x0FA7E9ABu, 0xE59C80E7u, 0x64210519u, 0u, 0u },
    .double_jacobian = stub_double_jacobian,
    .x_side = stub_x_side,
    .mmod_fast = stub_mmod_fast,
};

const struct uECC_Curve_t curve_secp256r1 = {
    .num_words = 8,
    .num_bytes = 32,
    .num_n_bits = 256,
    .p = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u, 0u, 1u, 0xFFFFFFFFu },
    .n = { 0xFC632551u, 0xF3B9CAC2u, 0xA7179E84u, 0xBCE6FAADu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0xFFFFFFFFu },
    .G = {
        0xD898C296u, 0xF4A13945u, 0x2DEB33A0u, 0x77037D81u, 0x63A440F2u, 0xF8BCE6E5u, 0xE12C4247u, 0x6B17D1F2u,
        0x37BF51F5u, 0xCBB64068u, 0x6B315ECEu, 0x2BCE3357u, 0x7C0F9E16u, 0x8EE7EB4Au, 0xFE1A7F9Bu, 0x4FE342E2u
    },
    .b = { 0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u, 0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u },
    .double_jacobian = stub_double_jacobian,
    .x_side = stub_x_side,
    .mmod_fast = stub_mmod_fast,
};

static uECC_RNG_Function g_rng_function = NULL;

void uECC_set_rng(uECC_RNG_Function rng_function)
{
    g_rng_function = rng_function;
}

uECC_Curve uECC_secp192r1(void)
{
    return &curve_secp192r1;
}

uECC_Curve uECC_secp256r1(void)
{
    return &curve_secp256r1;
}

int uECC_valid_public_key(const uint8_t *public_key)
{
    return s40_p256_valid_pubkey(public_key) ? 1 : 0;
}

int uECC_make_key(uint8_t *public_key, uint8_t *private_key)
{
    if (public_key == NULL || private_key == NULL || g_rng_function == NULL) {
        return 0;
    }
    for (int tries = 0; tries < 64; tries++) {
        if (!g_rng_function(private_key, 32u)) {
            return 0;
        }
        if (s40_p256_compute_pubkey(private_key, public_key)) {
            return 1;
        }
    }
    return 0;
}

int uECC_compute_public_key(const uint8_t *private_key, uint8_t *public_key, uECC_Curve curve)
{
    if (curve == NULL || curve->num_bytes == 32) {
        return s40_p256_compute_pubkey(private_key, public_key) ? 1 : 0;
    }
    if (curve->num_bytes == 24) {
        return s40_p192_compute_pubkey(private_key, public_key) ? 1 : 0;
    }
    return 0;
}

int uECC_shared_secret(const uint8_t *public_key, const uint8_t *private_key,
                       uint8_t *secret, uECC_Curve curve)
{
    if (curve == NULL || curve->num_bytes == 32) {
        return s40_p256_ecdh(public_key, private_key, secret) ? 1 : 0;
    }
    if (curve->num_bytes == 24) {
        return s40_p192_ecdh(public_key, private_key, secret) ? 1 : 0;
    }
    return 0;
}

/* --- bigint.c.o ABI wrappers --- */

void bi_initialize(s40_bi_ctx_t *ctx, void *pool_buf)
{
    s40_bi_initialize(ctx, pool_buf, 0x320u);
}

void trim(s40_bigint_t *bi)
{
    s40_bi_trim(bi);
}

s40_bigint_t *bi_read_from_byte(s40_bi_ctx_t *ctx, const uint8_t *data16)
{
    return s40_bi_read_from_byte(ctx, data16);
}

s40_bigint_t *bi_lshift(s40_bigint_t *bi, int bits)
{
    return s40_bi_lshift(bi, bits);
}

s40_bigint_t *bi_rshift(s40_bigint_t *bi, int bits)
{
    return s40_bi_rshift(bi, bits);
}

s40_bigint_t *bi_xor(s40_bigint_t *a, const s40_bigint_t *b)
{
    return s40_bi_xor(a, b);
}

s40_bigint_t *bi_poly_mod2(s40_bi_ctx_t *ctx, s40_bigint_t *a, s40_bigint_t *m)
{
    return s40_bi_poly_mod2(ctx, a, m);
}

s40_bigint_t *bi_poly_mul(s40_bi_ctx_t *ctx, s40_bigint_t *a, s40_bigint_t *b)
{
    return s40_bi_poly_mul(ctx, a, b);
}

/* Intentional typo matching SDK btctrler_task caller (Entrypt_Key_Length_Change) */
void bi_wirte_to_byte(int size, const uint32_t *comps, uint8_t *out)
{
    s40_bi_write_to_byte(size, comps, out);
}

void bi_free(s40_bi_ctx_t *ctx, s40_bigint_t *bi)
{
    s40_bi_free(ctx, bi);
}

void bi_terminate(s40_bi_ctx_t *ctx)
{
    s40_bi_terminate(ctx);
}

/* --- Crypto_hash.c.o ABI wrappers --- */

static uint8_t g_crypto_key_bytes = 32u;

/* Intentional typo matching SDK btencry_task callers */
void cryto_reset_bits_size(uint8_t key_bytes)
{
    g_crypto_key_bytes = (key_bytes == 24u) ? 24u : 32u;
}

uint32_t g_function(const uint8_t *U_le, const uint8_t *V_le,
                    const uint8_t *X_le, const uint8_t *Y_le)
{
    return s40_bt_g_func(g_crypto_key_bytes, U_le, V_le, X_le, Y_le);
}

void f1_function(const uint8_t *U_le, const uint8_t *V_le,
                 const uint8_t *X_le, uint8_t Z, uint8_t *out_le)
{
    s40_bt_f1_func(g_crypto_key_bytes, U_le, V_le, X_le, Z, out_le);
}

void f2_function(const uint8_t *W_le, const uint8_t *N1_le, const uint8_t *N2_le,
                 const uint8_t *A1_le, const uint8_t *A2_le, uint8_t *out_le)
{
    s40_bt_f2_func(g_crypto_key_bytes, W_le, N1_le, N2_le, A1_le, A2_le, out_le);
}

void f3_function(const uint8_t *W_le, const uint8_t *N1_le, const uint8_t *N2_le,
                 const uint8_t *R_le, const uint8_t *IOcap_le,
                 const uint8_t *A1_le, const uint8_t *A2_le, uint8_t *out_le)
{
    s40_bt_f3_func(g_crypto_key_bytes, W_le, N1_le, N2_le, R_le, IOcap_le, A1_le, A2_le, out_le);
}

/*
 * R6 Open C11 BR50 JL_AES Hardware Driver superseding closed btctrler.a(aes_hw.c.o):
 *   - aes128_start_enc
 *   - ccm_memory_v2
 *   - aes_init / aes_hw_test / ccm_status
 *
 * Fixes BR50 (JL708N) WDT crashes at RETI=0x040493F2 (8s P11 HEMU WDT while
 * polling JL_AES->CON == 0x00000800 inside bb_le_tx_data_pdu -> bb_le_encrypt):
 *   1. Cross-core + IRQ serialization (local_irq_disable + atomic testset lock)
 *      across both aes128_start_enc and ccm_memory_v2.
 *   2. Zero-length payloads (ptlen == 0, e.g. LLID=1 empty/zero ACL PDU) bypass
 *      JL_AES->CTCNT == 0 DMA lockup via 3-block pure C11 s40_aes128_ccm_ble().
 *   3. Virtual MMU (>= 0x00400000, 128-byte scattered vmalloc pages) and
 *      unaligned DMA pointers are bounced through static 4-byte-aligned physical
 *      RAM0 (.bss) buffers with csync before starting JL_AES DMA.
 *   4. Bounded JL_AES poll loop with clean HW reset + bit-exact C11 fallback
 *      guarantees ccm_memory_v2 can never hang into an 8s WDT reset.
 */
typedef struct {
    volatile uint32_t CON;     /* +0x00 */
    volatile uint32_t DATIN;   /* +0x04 */
    volatile uint32_t KEY;     /* +0x08 */
    volatile uint32_t ENCRES0; /* +0x0C */
    volatile uint32_t ENCRES1; /* +0x10 */
    volatile uint32_t ENCRES2; /* +0x14 */
    volatile uint32_t ENCRES3; /* +0x18 */
    volatile uint32_t NONCE;   /* +0x1C */
    volatile uint8_t  HEADER;  /* +0x20 (+3 bytes padding) */
    volatile uint32_t SRCADR;  /* +0x24 */
    volatile uint32_t DSTADR;  /* +0x28 */
    volatile uint32_t CTCNT;   /* +0x2C */
    volatile uint32_t TAGLEN;  /* +0x30 */
    volatile uint32_t TAGRES0; /* +0x34 */
    volatile uint32_t TAGRES1; /* +0x38 */
    volatile uint32_t TAGRES2; /* +0x3C */
    volatile uint32_t TAGRES3; /* +0x40 */
} s40_jl_aes_regs_t;

#define S40_JL_AES_BASE       0x00FE1500u
#define S40_JL_AES            ((s40_jl_aes_regs_t *)S40_JL_AES_BASE)
#define S40_MMU_VADDR_BASE    0x00400000u
#define S40_CCM_BOUNCE_MAX    264u
#define S40_AES_POLL_LIMIT    20000u

extern void local_irq_disable(void);
extern void local_irq_enable(void);

volatile uint8_t ccm_status = 0u;
volatile uint32_t g_s40_ccm_zero_len_cnt = 0u;
volatile uint32_t g_s40_ccm_bounce_cnt = 0u;
volatile uint32_t g_s40_ccm_hw_timeout_cnt = 0u;
volatile uint32_t g_s40_ccm_last_timeout_src = 0u;
volatile uint32_t g_s40_ccm_last_timeout_len = 0u;

static volatile uint8_t s_jl_aes_lock = 0u;
static uint8_t s_ccm_src_bounce[S40_CCM_BOUNCE_MAX] __attribute__((aligned(4)));
static uint8_t s_ccm_dst_bounce[S40_CCM_BOUNCE_MAX] __attribute__((aligned(4)));

static inline void s40_jl_aes_lock(void)
{
    local_irq_disable();
#if defined(CONFIG_CPU_BR50)
    __asm__ volatile(
        "1: testset b[%0]\n\t"
        "ifeq goto 1b\n\t"
        :: "p"(&s_jl_aes_lock)
        : "memory"
    );
#endif
}

static inline void s40_jl_aes_unlock(void)
{
#if defined(CONFIG_CPU_BR50)
    __asm__ volatile(
        "b[%0] = %1\n\t"
        :: "p"(&s_jl_aes_lock), "r"(0)
        : "memory"
    );
#endif
    local_irq_enable();
}

static inline void s40_jl_csync(void)
{
#if defined(CONFIG_CPU_BR50)
    __asm__ volatile("csync" ::: "memory");
#endif
}

static inline uint32_t s40_load_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint32_t s40_load_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) |
           ((uint32_t)p[3]);
}

static inline void s40_store_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static inline void s40_store_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

void aes_init(void)
{
    /* Polling mode only; no AES IRQ needed. */
}

void aes_hw_test(void)
{
}

void aes128_start_enc(const uint8_t *key, const uint8_t *plaintext, uint8_t *out)
{
    if (key == NULL || plaintext == NULL || out == NULL) {
        return;
    }

    s40_jl_aes_regs_t *const aes = S40_JL_AES;
    bool hw_ok = true;

    s40_jl_aes_lock();

    aes->KEY = s40_load_be32(key + 12u);
    aes->KEY = s40_load_be32(key + 8u);
    aes->KEY = s40_load_be32(key + 4u);
    aes->KEY = s40_load_be32(key + 0u);
    aes->CON = 0x10u;

    uint32_t spins = 0u;
    while ((aes->CON & 0x20u) != 0u) {
        if (++spins >= S40_AES_POLL_LIMIT) {
            hw_ok = false;
            break;
        }
    }

    if (hw_ok) {
        aes->DATIN = s40_load_be32(plaintext + 12u);
        aes->DATIN = s40_load_be32(plaintext + 8u);
        aes->DATIN = s40_load_be32(plaintext + 4u);
        aes->DATIN = s40_load_be32(plaintext + 0u);
        aes->CON = 0x01u;

        spins = 0u;
        while ((aes->CON & 0x04u) != 0u) {
            if (++spins >= S40_AES_POLL_LIMIT) {
                hw_ok = false;
                break;
            }
        }
    }

    if (hw_ok) {
        s40_store_le32(out + 0u,  aes->ENCRES0);
        s40_store_le32(out + 4u,  aes->ENCRES1);
        s40_store_le32(out + 8u,  aes->ENCRES2);
        s40_store_le32(out + 12u, aes->ENCRES3);
    } else {
        aes->CON = 0x40000000u;
        s40_jl_csync();
    }

    s40_jl_aes_unlock();

    if (!hw_ok) {
        s40_aes128_ctx_t ctx;
        uint8_t cipher_be[16];
        s40_aes128_init(&ctx, key);
        s40_aes128_encrypt_block(&ctx, plaintext, cipher_be);
        for (size_t i = 0u; i < 16u; i++) {
            out[i] = cipher_be[15u - i];
        }
    }
}

void ccm_memory_v2(const uint8_t *key, const uint8_t *nonce,
                   const uint8_t *header, uint32_t headerlen,
                   uint8_t *pt, uint32_t ptlen,
                   uint8_t *ct, uint8_t *tag,
                   uint32_t taglen, uint32_t dir)
{
    if (key == NULL || nonce == NULL || tag == NULL) {
        return;
    }

    const uint8_t *const src = (dir != 0u) ? (const uint8_t *)ct : (const uint8_t *)pt;
    uint8_t *const dst = (dir != 0u) ? pt : ct;
    const size_t aad_len = (header != NULL && headerlen == 1u) ? 1u : 0u;

    /*
     * Fast-path zero-length payloads (ptlen == 0, e.g. LLID=1 empty PDU) and
     * oversized virtual buffers directly through pure C11 AES-128-CCM so
     * JL_AES->CTCNT is never programmed with 0 and bounce buffers never overflow.
     */
    if (ptlen == 0u) {
        g_s40_ccm_zero_len_cnt++;
        (void)s40_aes128_ccm_ble(key, nonce, header, aad_len,
                                 NULL, NULL, 0u, tag, (size_t)taglen, dir != 0u);
        return;
    }
    if (src == NULL || dst == NULL) {
        return;
    }

    const uintptr_t src_addr = (uintptr_t)src;
    const uintptr_t dst_addr = (uintptr_t)dst;
    const bool need_src_bounce = (src_addr >= S40_MMU_VADDR_BASE) || ((src_addr & 3u) != 0u);
    const bool need_dst_bounce = (dst_addr >= S40_MMU_VADDR_BASE) || ((dst_addr & 3u) != 0u) ||
                                 (src_addr == dst_addr);

    if (ptlen > S40_CCM_BOUNCE_MAX && (need_src_bounce || need_dst_bounce)) {
        (void)s40_aes128_ccm_ble(key, nonce, header, aad_len,
                                 src, dst, (size_t)ptlen, tag, (size_t)taglen, dir != 0u);
        return;
    }

    s40_jl_aes_regs_t *const aes = S40_JL_AES;
    bool hw_ok = true;

    s40_jl_aes_lock();

    const uint8_t *hw_src = src;
    uint8_t *hw_dst = dst;
    if (need_src_bounce) {
        memcpy(s_ccm_src_bounce, src, (size_t)ptlen);
        hw_src = s_ccm_src_bounce;
        g_s40_ccm_bounce_cnt++;
    }
    if (need_dst_bounce) {
        hw_dst = s_ccm_dst_bounce;
    }

    aes->CTCNT = ptlen;
    aes->KEY = s40_load_le32(key + 0u);
    aes->KEY = s40_load_le32(key + 4u);
    aes->KEY = s40_load_le32(key + 8u);
    aes->KEY = s40_load_le32(key + 12u);
    aes->CON = 0x10u;
    if (headerlen == 1u) {
        aes->CON |= 0x800u;
    } else {
        aes->CON &= ~0x800u;
    }

    uint32_t spins = 0u;
    while ((aes->CON & 0x20u) != 0u) {
        if (++spins >= S40_AES_POLL_LIMIT) {
            hw_ok = false;
            break;
        }
    }

    if (hw_ok) {
        aes->TAGLEN = taglen;
        aes->NONCE = s40_load_le32(nonce + 0u);
        aes->NONCE = s40_load_le32(nonce + 4u);
        aes->NONCE = s40_load_le32(nonce + 8u);
        aes->NONCE = (uint32_t)nonce[12];
        aes->HEADER = (header != NULL) ? header[0] : 0u;
        ccm_status = 0u;

        aes->SRCADR = (uint32_t)(uintptr_t)hw_src;
        aes->DSTADR = (uint32_t)(uintptr_t)hw_dst;
        s40_jl_csync();
        aes->CON |= (dir != 0u) ? 0x40000u : 0x10000u;

        spins = 0u;
        while ((int32_t)aes->CON >= 0) {
            if (++spins >= S40_AES_POLL_LIMIT) {
                hw_ok = false;
                break;
            }
        }
    }

    if (hw_ok) {
        aes->CON |= 0x40000000u;
        s40_jl_csync();
        s40_store_be32(tag + 0u,  aes->TAGRES0);
        s40_store_be32(tag + 4u,  aes->TAGRES1);
        s40_store_be32(tag + 8u,  aes->TAGRES2);
        s40_store_be32(tag + 12u, aes->TAGRES3);
        if (need_dst_bounce) {
            memcpy(dst, s_ccm_dst_bounce, (size_t)ptlen);
        }
    } else {
        aes->CON = 0x40000000u;
        s40_jl_csync();
        g_s40_ccm_hw_timeout_cnt++;
        g_s40_ccm_last_timeout_src = (uint32_t)src_addr;
        g_s40_ccm_last_timeout_len = ptlen;
    }

    s40_jl_aes_unlock();

    if (!hw_ok) {
        (void)s40_aes128_ccm_ble(key, nonce, header, aad_len,
                                 src, dst, (size_t)ptlen, tag, (size_t)taglen, dir != 0u);
    }
}
