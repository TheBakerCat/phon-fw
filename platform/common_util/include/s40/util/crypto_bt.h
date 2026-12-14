#ifndef S40_UTIL_CRYPTO_BT_H
#define S40_UTIL_CRYPTO_BT_H

/*
 * Stage 3 Open C11 Bluetooth Core Link-Key / SMP Primitives:
 *   - GF(2)[x] bigint pool arithmetic (BT Core Vol 2 Part H §4.2 E3 key entropy reduction)
 *   - BT Core Vol 2 Part H §7.7.1-7.7.4 HMAC-SHA256 / SHA-256 functions:
 *     g_function, f1_function, f2_function, f3_function (wire LE <-> BE conversion)
 */

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct s40_bigint {
    struct s40_bigint *next;
    int16_t            size;
    int16_t            max_comps;
    int32_t            refs;
    uint32_t          *comps;
} s40_bigint_t;

typedef struct s40_bi_ctx {
    s40_bigint_t *active_list;
    s40_bigint_t *free_list;
    s40_bigint_t *bi_radix;
    uint32_t      reserved_[8];
    int32_t       active_count;
    int32_t       free_count;
    uint32_t      pool_cap_bytes;
    uint32_t      reserved2_;
    uint8_t      *pool_cur;
    uint32_t      pool_used;
} s40_bi_ctx_t;

#if defined(__SIZEOF_POINTER__) && __SIZEOF_POINTER__ == 4
_Static_assert(sizeof(s40_bigint_t) == 16u, "s40_bigint_t must match 32-bit 16B ABI");
_Static_assert(sizeof(s40_bi_ctx_t) == 68u, "s40_bi_ctx_t must match 32-bit 68B ABI");
#endif

void          s40_bi_initialize(s40_bi_ctx_t *ctx, void *pool_buf, uint32_t pool_bytes);
void          s40_bi_trim(s40_bigint_t *bi);
s40_bigint_t *s40_bi_read_from_byte(s40_bi_ctx_t *ctx, const uint8_t data16[16]);
s40_bigint_t *s40_bi_lshift(s40_bigint_t *bi, int bits);
s40_bigint_t *s40_bi_rshift(s40_bigint_t *bi, int bits);
s40_bigint_t *s40_bi_xor(s40_bigint_t *a, const s40_bigint_t *b);
s40_bigint_t *s40_bi_poly_mod2(s40_bi_ctx_t *ctx, s40_bigint_t *a, s40_bigint_t *m);
s40_bigint_t *s40_bi_poly_mul(s40_bi_ctx_t *ctx, s40_bigint_t *a, s40_bigint_t *b);
void          s40_bi_write_to_byte(int size, const uint32_t *comps, uint8_t *out);
void          s40_bi_free(s40_bi_ctx_t *ctx, s40_bigint_t *bi);
void          s40_bi_terminate(s40_bi_ctx_t *ctx);

/*
 * BT Core Spec §7.7.1-7.7.4 functions using JieLi wire LE inputs/outputs.
 * key_bytes: 24 (P-192) or 32 (P-256).
 */
uint32_t s40_bt_g_func(uint8_t key_bytes,
                       const uint8_t *U_le, const uint8_t *V_le,
                       const uint8_t X_le[16], const uint8_t Y_le[16]);

void s40_bt_f1_func(uint8_t key_bytes,
                    const uint8_t *U_le, const uint8_t *V_le,
                    const uint8_t X_le[16], uint8_t Z,
                    uint8_t out_le[16]);

void s40_bt_f2_func(uint8_t key_bytes,
                    const uint8_t *W_le,
                    const uint8_t N1_le[16], const uint8_t N2_le[16],
                    const uint8_t A1_le[6], const uint8_t A2_le[6],
                    uint8_t out_le[16]);

void s40_bt_f3_func(uint8_t key_bytes,
                    const uint8_t *W_le,
                    const uint8_t N1_le[16], const uint8_t N2_le[16],
                    const uint8_t R_le[16], const uint8_t IOcap_le[3],
                    const uint8_t A1_le[6], const uint8_t A2_le[6],
                    uint8_t out_le[16]);

#ifdef __cplusplus
}
#endif

#endif /* S40_UTIL_CRYPTO_BT_H */
