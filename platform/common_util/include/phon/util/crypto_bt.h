#ifndef PHON_UTIL_CRYPTO_BT_H
#define PHON_UTIL_CRYPTO_BT_H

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

typedef struct phon_bigint {
    struct phon_bigint *next;
    int16_t            size;
    int16_t            max_comps;
    int32_t            refs;
    uint32_t          *comps;
} phon_bigint_t;

typedef struct phon_bi_ctx {
    phon_bigint_t *active_list;
    phon_bigint_t *free_list;
    phon_bigint_t *bi_radix;
    uint32_t      reserved_[8];
    int32_t       active_count;
    int32_t       free_count;
    uint32_t      pool_cap_bytes;
    uint32_t      reserved2_;
    uint8_t      *pool_cur;
    uint32_t      pool_used;
} phon_bi_ctx_t;

#if defined(__SIZEOF_POINTER__) && __SIZEOF_POINTER__ == 4
_Static_assert(sizeof(phon_bigint_t) == 16u, "phon_bigint_t must match 32-bit 16B ABI");
_Static_assert(sizeof(phon_bi_ctx_t) == 68u, "phon_bi_ctx_t must match 32-bit 68B ABI");
#endif

void          phon_bi_initialize(phon_bi_ctx_t *ctx, void *pool_buf, uint32_t pool_bytes);
void          phon_bi_trim(phon_bigint_t *bi);
phon_bigint_t *phon_bi_read_from_byte(phon_bi_ctx_t *ctx, const uint8_t data16[16]);
phon_bigint_t *phon_bi_lshift(phon_bigint_t *bi, int bits);
phon_bigint_t *phon_bi_rshift(phon_bigint_t *bi, int bits);
phon_bigint_t *phon_bi_xor(phon_bigint_t *a, const phon_bigint_t *b);
phon_bigint_t *phon_bi_poly_mod2(phon_bi_ctx_t *ctx, phon_bigint_t *a, phon_bigint_t *m);
phon_bigint_t *phon_bi_poly_mul(phon_bi_ctx_t *ctx, phon_bigint_t *a, phon_bigint_t *b);
void          phon_bi_write_to_byte(int size, const uint32_t *comps, uint8_t *out);
void          phon_bi_free(phon_bi_ctx_t *ctx, phon_bigint_t *bi);
void          phon_bi_terminate(phon_bi_ctx_t *ctx);

/*
 * BT Core Spec §7.7.1-7.7.4 functions using JieLi wire LE inputs/outputs.
 * key_bytes: 24 (P-192) or 32 (P-256).
 */
uint32_t phon_bt_g_func(uint8_t key_bytes,
                       const uint8_t *U_le, const uint8_t *V_le,
                       const uint8_t X_le[16], const uint8_t Y_le[16]);

void phon_bt_f1_func(uint8_t key_bytes,
                    const uint8_t *U_le, const uint8_t *V_le,
                    const uint8_t X_le[16], uint8_t Z,
                    uint8_t out_le[16]);

void phon_bt_f2_func(uint8_t key_bytes,
                    const uint8_t *W_le,
                    const uint8_t N1_le[16], const uint8_t N2_le[16],
                    const uint8_t A1_le[6], const uint8_t A2_le[6],
                    uint8_t out_le[16]);

void phon_bt_f3_func(uint8_t key_bytes,
                    const uint8_t *W_le,
                    const uint8_t N1_le[16], const uint8_t N2_le[16],
                    const uint8_t R_le[16], const uint8_t IOcap_le[3],
                    const uint8_t A1_le[6], const uint8_t A2_le[6],
                    uint8_t out_le[16]);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_CRYPTO_BT_H */
