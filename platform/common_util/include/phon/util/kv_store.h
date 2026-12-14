#ifndef PHON_UTIL_KV_STORE_H
#define PHON_UTIL_KV_STORE_H

/*
 * R1 Open Power-Loss-Safe Ping-Pong KV Store (2 x 4 KiB NOR Flash Sectors)
 *
 * - Pure freestanding C11 (zero heap, zero static BSS, < 300 B stack/call).
 * - Exploits NOR 1->0 state transitions (PREPARING -> ACTIVE -> RETIRED) plus
 *   CRC-32 and an end-of-record commit trailer written last so a power loss at
 *   any byte during append or compaction rolls back cleanly without data loss.
 * - Supports values up to 2048 B (e.g. 1,308 B PEQ Studio snapshot + psycho /
 *   periph / convolver configs).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_KV_SECTOR_SIZE      4096u
#define PHON_KV_MAX_VALUE_BYTES  2048u
#define PHON_KV_MAX_KEYS         48u

typedef enum {
    PHON_KV_OK            =  0,
    PHON_KV_ERR_ARG       = -1,
    PHON_KV_ERR_IO        = -2,
    PHON_KV_ERR_NOT_FOUND = -3,
    PHON_KV_ERR_BUF_SMALL = -4,
    PHON_KV_ERR_NO_SPACE  = -5,
    PHON_KV_ERR_CORRUPT   = -6
} phon_kv_err_t;

/* Well-known Phon persistent configuration keys (key 0 is reserved). */
typedef enum {
    PHON_KV_KEY_PEQ_STUDIO = 0x0001u, /* 1,308 B phon_peq_studio_snapshot_t */
    PHON_KV_KEY_PSYCHO_CFG = 0x0002u, /* C1-C3 psychoacoustics config      */
    PHON_KV_KEY_PERIPH_CFG = 0x0003u, /* Touch / Palm / LED / IMU / Sleep  */
    PHON_KV_KEY_CONVOLVER  = 0x0004u  /* C4 convolver enable / wet / gain  */
} phon_kv_key_t;

/* Abstract 4 KiB sector NOR flash backend (can wrap phon_hal_flash_* or sim). */
typedef struct {
    void *ctx;
    int (*read)(void *ctx, uint32_t addr, uint8_t *out, size_t len);
    int (*erase_4k)(void *ctx, uint32_t sector_addr);
    int (*write)(void *ctx, uint32_t addr, const uint8_t *data, size_t len);
} phon_kv_flash_ops_t;

typedef struct {
    phon_kv_flash_ops_t ops;
    uint32_t           sector_addr[2];
    uint32_t           generation;
    uint16_t           write_off;
    uint8_t            active_idx;
    bool               mounted;
    bool               has_torn_tail;
} phon_kv_t;

/*
 * Mounts an existing 2-sector KV store or formats sector A on first boot.
 * Both sector addresses must be distinct and 4 KiB aligned.
 */
int phon_kv_mount(phon_kv_t *kv, const phon_kv_flash_ops_t *ops,
                 uint32_t sector_a_addr, uint32_t sector_b_addr);

/*
 * Reads the latest valid value for `key` into `out_buf` (capacity `out_cap`).
 * Always writes the stored byte length to `*out_len` when non-NULL (even on
 * PHON_KV_ERR_BUF_SMALL, allowing size queries with out_buf == NULL, out_cap == 0).
 */
int phon_kv_get(const phon_kv_t *kv, uint16_t key,
               void *out_buf, size_t out_cap, size_t *out_len);

/*
 * Stores `len` bytes (`0..PHON_KV_MAX_VALUE_BYTES`) under non-zero `key`.
 * Skips flash writes if an identical value is already stored. Automatically
 * compacts to the standby sector when full or recovering from a torn tail.
 */
int phon_kv_put(phon_kv_t *kv, uint16_t key, const void *data, size_t len);

/* Deletes `key` via a power-loss-safe tombstone (no-op if key is absent). */
int phon_kv_del(phon_kv_t *kv, uint16_t key);

/* Explicitly compacts live keys into the standby sector. */
int phon_kv_compact(phon_kv_t *kv);

uint32_t phon_kv_free_bytes(const phon_kv_t *kv);
uint32_t phon_kv_generation(const phon_kv_t *kv);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_KV_STORE_H */
