/*
 * Stage 3 Open C11 Bluetooth Core Link-Key / SMP Primitives
 * Zero SDK headers, zero heap allocations, stack <= 384 B.
 */

#include "phon/util/crypto_bt.h"
#include "phon/util/crypto.h"

#include <string.h>

#define PHON_BI_PERM_REFS   0x7FFF55AA
#define PHON_BI_MAX_COMPS   14
#define PHON_BI_ALIGN_UP(x) (((x) + 7u) & ~7u)
#define PHON_BI_SLOT_BYTES  (PHON_BI_ALIGN_UP(sizeof(phon_bigint_t)) + \
                            PHON_BI_MAX_COMPS * sizeof(uint32_t))

static phon_bigint_t *bi_alloc(phon_bi_ctx_t *ctx, int size)
{
    if (ctx == NULL) { return NULL; }
    if (size < 1) { size = 1; }
    if (size > PHON_BI_MAX_COMPS) { size = PHON_BI_MAX_COMPS; }

    phon_bigint_t *bi = ctx->free_list;
    if (bi != NULL) {
        ctx->free_list = bi->next;
        if (ctx->free_count > 0) { ctx->free_count--; }
    } else {
        if (ctx->pool_cur == NULL ||
            ctx->pool_used + (uint32_t)PHON_BI_SLOT_BYTES > ctx->pool_cap_bytes) {
            return NULL;
        }
        uint8_t *slot = ctx->pool_cur;
        ctx->pool_cur += PHON_BI_SLOT_BYTES;
        ctx->pool_used += (uint32_t)PHON_BI_SLOT_BYTES;
        bi = (phon_bigint_t *)slot;
        bi->comps = (uint32_t *)(slot + PHON_BI_ALIGN_UP(sizeof(phon_bigint_t)));
        bi->max_comps = PHON_BI_MAX_COMPS;
    }

    bi->next = ctx->active_list;
    ctx->active_list = bi;
    ctx->active_count++;
    bi->size = (int16_t)size;
    bi->refs = 1;
    memset(bi->comps, 0, (size_t)size * sizeof(uint32_t));
    return bi;
}

static void bi_more_comps(phon_bigint_t *bi, int size)
{
    if (bi == NULL) { return; }
    if (size > bi->max_comps) { size = bi->max_comps; }
    if (size > bi->size) {
        memset(&bi->comps[bi->size], 0, (size_t)(size - bi->size) * sizeof(uint32_t));
        bi->size = (int16_t)size;
    }
}

static int bi_highest_bit(const phon_bigint_t *bi)
{
    if (bi == NULL || bi->size <= 0) { return -1; }
    for (int w = (int)bi->size - 1; w >= 0; w--) {
        uint32_t v = bi->comps[w];
        if (v != 0u) {
            int bit = w * 32 + 31;
            while ((v & 0x80000000u) == 0u) {
                v <<= 1;
                bit--;
            }
            return bit;
        }
    }
    return -1;
}

void phon_bi_initialize(phon_bi_ctx_t *ctx, void *pool_buf, uint32_t pool_bytes)
{
    if (ctx == NULL) { return; }
    memset(ctx, 0, sizeof(*ctx));
    ctx->pool_cur = (uint8_t *)pool_buf;
    ctx->pool_cap_bytes = pool_bytes;
    phon_bigint_t *radix = bi_alloc(ctx, 2);
    if (radix != NULL) {
        radix->comps[0] = 0u;
        radix->comps[1] = 1u;
        radix->refs = PHON_BI_PERM_REFS;
        ctx->bi_radix = radix;
    }
}

void phon_bi_trim(phon_bigint_t *bi)
{
    if (bi == NULL) { return; }
    while (bi->size > 1 && bi->comps[bi->size - 1] == 0u) {
        bi->size--;
    }
}

phon_bigint_t *phon_bi_read_from_byte(phon_bi_ctx_t *ctx, const uint8_t data16[16])
{
    if (ctx == NULL || data16 == NULL) { return NULL; }
    phon_bigint_t *bi = bi_alloc(ctx, 4);
    if (bi == NULL) { return NULL; }
    for (int w = 0; w < 4; w++) {
        int off = (3 - w) * 4;
        bi->comps[w] = ((uint32_t)data16[off + 0] << 24) |
                       ((uint32_t)data16[off + 1] << 16) |
                       ((uint32_t)data16[off + 2] << 8)  |
                       ((uint32_t)data16[off + 3]);
    }
    phon_bi_trim(bi);
    return bi;
}

phon_bigint_t *phon_bi_lshift(phon_bigint_t *bi, int bits)
{
    if (bi == NULL || bits <= 0) { return bi; }
    int word_shift = bits >> 5;
    int bit_shift = bits & 31;
    int old_size = (int)bi->size;
    int need_size = old_size + word_shift + (bit_shift != 0 ? 1 : 0);
    if (need_size > bi->max_comps) { need_size = bi->max_comps; }
    bi_more_comps(bi, need_size);

    for (int i = need_size - 1; i >= 0; i--) {
        int src = i - word_shift;
        uint32_t v = 0u;
        if (src >= 0 && src < old_size) {
            v = bi->comps[src] << bit_shift;
        }
        if (bit_shift != 0 && src - 1 >= 0 && src - 1 < old_size) {
            v |= bi->comps[src - 1] >> (32 - bit_shift);
        }
        bi->comps[i] = v;
    }
    phon_bi_trim(bi);
    return bi;
}

phon_bigint_t *phon_bi_rshift(phon_bigint_t *bi, int bits)
{
    if (bi == NULL || bits <= 0) { return bi; }
    int word_shift = bits >> 5;
    int bit_shift = bits & 31;
    int old_size = (int)bi->size;
    if (word_shift >= old_size) {
        memset(bi->comps, 0, (size_t)old_size * sizeof(uint32_t));
        bi->size = 1;
        return bi;
    }
    int new_size = old_size - word_shift;
    for (int i = 0; i < new_size; i++) {
        uint32_t v = bi->comps[i + word_shift] >> bit_shift;
        if (bit_shift != 0 && i + word_shift + 1 < old_size) {
            v |= bi->comps[i + word_shift + 1] << (32 - bit_shift);
        }
        bi->comps[i] = v;
    }
    bi->size = (int16_t)new_size;
    phon_bi_trim(bi);
    return bi;
}

phon_bigint_t *phon_bi_xor(phon_bigint_t *a, const phon_bigint_t *b)
{
    if (a == NULL || b == NULL) { return a; }
    if (b->size > a->size) {
        bi_more_comps(a, (int)b->size);
    }
    int n = (b->size < a->size) ? (int)b->size : (int)a->size;
    for (int i = 0; i < n; i++) {
        a->comps[i] ^= b->comps[i];
    }
    return a;
}

void phon_bi_free(phon_bi_ctx_t *ctx, phon_bigint_t *bi)
{
    if (ctx == NULL || bi == NULL || bi->comps == NULL) { return; }
    if (bi->refs == PHON_BI_PERM_REFS) { return; }
    bi->refs--;
    if (bi->refs > 0) { return; }
    /* Remove from active_list if present so active_count stays accurate */
    phon_bigint_t **pp = &ctx->active_list;
    while (*pp != NULL) {
        if (*pp == bi) {
            *pp = bi->next;
            break;
        }
        pp = &(*pp)->next;
    }
    bi->next = ctx->free_list;
    ctx->free_list = bi;
    ctx->free_count++;
    if (ctx->active_count > 0) { ctx->active_count--; }
}

void phon_bi_terminate(phon_bi_ctx_t *ctx)
{
    if (ctx == NULL) { return; }
    ctx->active_list = NULL;
    ctx->free_list = NULL;
    ctx->bi_radix = NULL;
    ctx->active_count = 0;
    ctx->free_count = 0;
}

phon_bigint_t *phon_bi_poly_mod2(phon_bi_ctx_t *ctx, phon_bigint_t *a, phon_bigint_t *m)
{
    if (a == NULL || m == NULL) { return a; }
    phon_bi_trim(m);
    int deg_m = bi_highest_bit(m);
    if (deg_m < 0) {
        phon_bi_free(ctx, m);
        return a;
    }
    phon_bi_trim(a);
    int deg_a = bi_highest_bit(a);
    while (deg_a >= deg_m) {
        int shift = deg_a - deg_m;
        int wshift = shift >> 5;
        int bshift = shift & 31;
        for (int i = 0; i < (int)m->size; i++) {
            uint32_t mw = m->comps[i];
            int dst = i + wshift;
            if (dst < (int)a->max_comps) {
                bi_more_comps(a, dst + 1);
                a->comps[dst] ^= (mw << bshift);
            }
            if (bshift != 0 && (dst + 1) < (int)a->max_comps) {
                uint32_t hi = mw >> (32 - bshift);
                if (hi != 0u) {
                    bi_more_comps(a, dst + 2);
                    a->comps[dst + 1] ^= hi;
                }
            }
        }
        phon_bi_trim(a);
        deg_a = bi_highest_bit(a);
    }
    phon_bi_free(ctx, m);
    return a;
}

phon_bigint_t *phon_bi_poly_mul(phon_bi_ctx_t *ctx, phon_bigint_t *a, phon_bigint_t *b)
{
    if (ctx == NULL || a == NULL || b == NULL) { return a; }
    phon_bi_trim(a);
    phon_bi_trim(b);
    int res_words = (int)a->size + (int)b->size;
    if (res_words > PHON_BI_MAX_COMPS) { res_words = PHON_BI_MAX_COMPS; }
    phon_bigint_t *res = bi_alloc(ctx, res_words);
    if (res == NULL) {
        phon_bi_free(ctx, a);
        phon_bi_free(ctx, b);
        return NULL;
    }
    int deg_b = bi_highest_bit(b);
    for (int bit = 0; bit <= deg_b; bit++) {
        if ((b->comps[bit >> 5] >> (bit & 31)) & 1u) {
            int wshift = bit >> 5;
            int bshift = bit & 31;
            for (int i = 0; i < (int)a->size; i++) {
                uint32_t aw = a->comps[i];
                int dst = i + wshift;
                if (dst < res->max_comps) {
                    res->comps[dst] ^= (aw << bshift);
                }
                if (bshift != 0 && (dst + 1) < res->max_comps) {
                    res->comps[dst + 1] ^= (aw >> (32 - bshift));
                }
            }
        }
    }
    phon_bi_trim(res);
    phon_bi_free(ctx, a);
    phon_bi_free(ctx, b);
    return res;
}

void phon_bi_write_to_byte(int size, const uint32_t *comps, uint8_t *out)
{
    if (comps == NULL || out == NULL || size <= 0) { return; }
    for (int w = size - 1; w >= 0; w--) {
        uint32_t v = comps[w];
        out[0] = (uint8_t)(v >> 24);
        out[1] = (uint8_t)(v >> 16);
        out[2] = (uint8_t)(v >> 8);
        out[3] = (uint8_t)(v);
        out += 4;
    }
}

/* --- Bluetooth Core Vol 2 Part H §7.7.1-7.7.4 HMAC-SHA256 / SHA-256 --- */

static void copy_rev(uint8_t *dst, const uint8_t *src, size_t len)
{
    for (size_t i = 0u; i < len; i++) {
        dst[i] = src[len - 1u - i];
    }
}

static uint8_t clamp_bt_key_bytes(uint8_t kb)
{
    return (kb == 24u) ? 24u : 32u;
}

uint32_t phon_bt_g_func(uint8_t key_bytes,
                       const uint8_t *U_le, const uint8_t *V_le,
                       const uint8_t X_le[16], const uint8_t Y_le[16])
{
    const uint8_t kb = clamp_bt_key_bytes(key_bytes);
    uint8_t msg[96]; /* max 32 + 32 + 16 + 16 = 96 B */
    copy_rev(&msg[0], U_le, kb);
    copy_rev(&msg[kb], V_le, kb);
    copy_rev(&msg[2u * kb], X_le, 16u);
    copy_rev(&msg[2u * kb + 16u], Y_le, 16u);

    uint8_t digest[32];
    phon_crypto_sha256_compute(msg, (size_t)(2u * kb + 32u), digest);
    const uint32_t v = ((uint32_t)digest[28] << 24) |
                       ((uint32_t)digest[29] << 16) |
                       ((uint32_t)digest[30] << 8)  |
                       ((uint32_t)digest[31]);
    return v % 1000000u;
}

void phon_bt_f1_func(uint8_t key_bytes,
                    const uint8_t *U_le, const uint8_t *V_le,
                    const uint8_t X_le[16], uint8_t Z,
                    uint8_t out_le[16])
{
    const uint8_t kb = clamp_bt_key_bytes(key_bytes);
    uint8_t key_be[16];
    uint8_t msg[65]; /* max 32 + 32 + 1 = 65 B */
    copy_rev(key_be, X_le, 16u);
    copy_rev(&msg[0], U_le, kb);
    copy_rev(&msg[kb], V_le, kb);
    msg[2u * kb] = Z;

    uint8_t mac[32];
    phon_hmac_sha256(key_be, 16u, msg, (size_t)(2u * kb + 1u), mac);
    copy_rev(out_le, mac, 16u);
}

void phon_bt_f2_func(uint8_t key_bytes,
                    const uint8_t *W_le,
                    const uint8_t N1_le[16], const uint8_t N2_le[16],
                    const uint8_t A1_le[6], const uint8_t A2_le[6],
                    uint8_t out_le[16])
{
    const uint8_t kb = clamp_bt_key_bytes(key_bytes);
    uint8_t key_be[32];
    uint8_t msg[48]; /* 16 + 16 + 4 + 6 + 6 = 48 B */
    copy_rev(key_be, W_le, kb);
    copy_rev(&msg[0], N1_le, 16u);
    copy_rev(&msg[16], N2_le, 16u);
    msg[32] = (uint8_t)'b';
    msg[33] = (uint8_t)'t';
    msg[34] = (uint8_t)'l';
    msg[35] = (uint8_t)'k';
    copy_rev(&msg[36], A1_le, 6u);
    copy_rev(&msg[42], A2_le, 6u);

    uint8_t mac[32];
    phon_hmac_sha256(key_be, kb, msg, sizeof(msg), mac);
    copy_rev(out_le, mac, 16u);
}

void phon_bt_f3_func(uint8_t key_bytes,
                    const uint8_t *W_le,
                    const uint8_t N1_le[16], const uint8_t N2_le[16],
                    const uint8_t R_le[16], const uint8_t IOcap_le[3],
                    const uint8_t A1_le[6], const uint8_t A2_le[6],
                    uint8_t out_le[16])
{
    const uint8_t kb = clamp_bt_key_bytes(key_bytes);
    uint8_t key_be[32];
    uint8_t msg[63]; /* 16 + 16 + 16 + 3 + 6 + 6 = 63 B */
    copy_rev(key_be, W_le, kb);
    copy_rev(&msg[0], N1_le, 16u);
    copy_rev(&msg[16], N2_le, 16u);
    copy_rev(&msg[32], R_le, 16u);
    copy_rev(&msg[48], IOcap_le, 3u);
    copy_rev(&msg[51], A1_le, 6u);
    copy_rev(&msg[57], A2_le, 6u);

    uint8_t mac[32];
    phon_hmac_sha256(key_be, kb, msg, sizeof(msg), mac);
    copy_rev(out_le, mac, 16u);
}
