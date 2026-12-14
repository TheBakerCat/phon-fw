/*
 * Unit & Stress Test Suite: R1 Power-Loss-Safe Ping-Pong KV Store (phon_kv)
 */

#include "phon/util/kv_store.h"
#include "phon/dsp/peq_studio.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

#define SEC_A_ADDR 0x000F9000u
#define SEC_B_ADDR 0x000FA000u

typedef struct {
    uint8_t  mem[2u * PHON_KV_SECTOR_SIZE];
    bool     fault_armed;
    uint32_t fault_after_bytes; /* Fail write mid-way after N bytes */
    uint32_t bytes_written;
    uint32_t erase_count;
    uint32_t write_calls;
} sim_nor_t;

static int nor_offset(uint32_t addr, size_t len, size_t *out_off)
{
    if (addr >= SEC_A_ADDR && (addr + len) <= (SEC_A_ADDR + PHON_KV_SECTOR_SIZE)) {
        *out_off = (size_t)(addr - SEC_A_ADDR);
        return 0;
    }
    if (addr >= SEC_B_ADDR && (addr + len) <= (SEC_B_ADDR + PHON_KV_SECTOR_SIZE)) {
        *out_off = PHON_KV_SECTOR_SIZE + (size_t)(addr - SEC_B_ADDR);
        return 0;
    }
    return -1;
}

static int sim_nor_read(void *ctx, uint32_t addr, uint8_t *out, size_t len)
{
    sim_nor_t *n = (sim_nor_t *)ctx;
    size_t off = 0u;
    if (nor_offset(addr, len, &off) != 0) return -1;
    memcpy(out, &n->mem[off], len);
    return 0;
}

static int sim_nor_erase(void *ctx, uint32_t sector_addr)
{
    sim_nor_t *n = (sim_nor_t *)ctx;
    size_t off = 0u;
    if ((sector_addr & (PHON_KV_SECTOR_SIZE - 1u)) != 0u ||
        nor_offset(sector_addr, PHON_KV_SECTOR_SIZE, &off) != 0) {
        return -1;
    }
    memset(&n->mem[off], 0xFF, PHON_KV_SECTOR_SIZE);
    n->erase_count++;
    return 0;
}

static int sim_nor_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
    sim_nor_t *n = (sim_nor_t *)ctx;
    size_t off = 0u;
    if (nor_offset(addr, len, &off) != 0) return -1;
    n->write_calls++;
    for (size_t i = 0u; i < len; i++) {
        if (n->fault_armed) {
            if (n->fault_after_bytes == 0u) {
                return -2; /* Simulated sudden power cut mid-write */
            }
            n->fault_after_bytes--;
        }
        /* True NOR flash semantics: program can only clear bits (1 -> 0) */
        n->mem[off + i] &= data[i];
        n->bytes_written++;
    }
    return 0;
}

static void test_basic_crud_and_peq_snapshot(void)
{
    sim_nor_t nor;
    memset(&nor, 0, sizeof(nor));
    memset(nor.mem, 0xFF, sizeof(nor.mem));
    phon_kv_flash_ops_t ops = { &nor, sim_nor_read, sim_nor_erase, sim_nor_write };

    phon_kv_t kv;
    CHECK_TRUE(phon_kv_mount(&kv, &ops, SEC_A_ADDR, SEC_B_ADDR) == PHON_KV_OK, "mount fresh");

    /* Store real 1,308 B PEQ Studio snapshot + small psycho blob */
    phon_peq_studio_t studio;
    phon_peq_studio_init(&studio);
    const phon_peq_band_t b = { 1u, PHON_BIQUAD_PEAKING, 1000.0f, 1.5f, 4.5f };
    CHECK_TRUE(phon_peq_studio_add_node(&studio, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &b, NULL) == 0, "add band");
    phon_peq_studio_commit_save(&studio);

    phon_peq_studio_snapshot_t snap_w, snap_r;
    CHECK_TRUE(phon_peq_studio_export_saved(&studio, &snap_w) == 0, "export snapshot");
    CHECK_TRUE(sizeof(snap_w) <= PHON_KV_MAX_VALUE_BYTES, "snapshot fits 2048 B KV limit");

    CHECK_TRUE(phon_kv_put(&kv, PHON_KV_KEY_PEQ_STUDIO, &snap_w, sizeof(snap_w)) == PHON_KV_OK, "put PEQ snapshot");
    const uint32_t writes_after_put = nor.write_calls;
    /* Identical value write must be deduplicated (0 extra flash writes) */
    CHECK_TRUE(phon_kv_put(&kv, PHON_KV_KEY_PEQ_STUDIO, &snap_w, sizeof(snap_w)) == PHON_KV_OK, "dedup put");
    CHECK_TRUE(nor.write_calls == writes_after_put, "identical put skipped flash writes");

    /* Remount from scratch & read back */
    phon_kv_t kv2;
    CHECK_TRUE(phon_kv_mount(&kv2, &ops, SEC_A_ADDR, SEC_B_ADDR) == PHON_KV_OK, "remount");
    size_t got_len = 0u;
    CHECK_TRUE(phon_kv_get(&kv2, PHON_KV_KEY_PEQ_STUDIO, NULL, 0u, &got_len) == PHON_KV_ERR_BUF_SMALL &&
               got_len == sizeof(snap_w), "size query works");
    memset(&snap_r, 0, sizeof(snap_r));
    CHECK_TRUE(phon_kv_get(&kv2, PHON_KV_KEY_PEQ_STUDIO, &snap_r, sizeof(snap_r), &got_len) == PHON_KV_OK, "get snapshot");
    CHECK_TRUE(got_len == sizeof(snap_w) && memcmp(&snap_w, &snap_r, sizeof(snap_w)) == 0, "snapshot bit-exact");

    /* Tombstone delete */
    CHECK_TRUE(phon_kv_del(&kv2, PHON_KV_KEY_PEQ_STUDIO) == PHON_KV_OK, "del key");
    CHECK_TRUE(phon_kv_get(&kv2, PHON_KV_KEY_PEQ_STUDIO, &snap_r, sizeof(snap_r), &got_len) == PHON_KV_ERR_NOT_FOUND,
               "deleted key not found");
}

static void test_1000_writes_with_power_loss(void)
{
    sim_nor_t nor;
    memset(&nor, 0, sizeof(nor));
    memset(nor.mem, 0xFF, sizeof(nor.mem));
    phon_kv_flash_ops_t ops = { &nor, sim_nor_read, sim_nor_erase, sim_nor_write };

    phon_kv_t kv;
    CHECK_TRUE(phon_kv_mount(&kv, &ops, SEC_A_ADDR, SEC_B_ADDR) == PHON_KV_OK, "mount stress");

    /* Track committed ground truth for 4 keys */
    uint8_t expected[4][128];
    size_t  exp_len[4] = { 0u, 0u, 0u, 0u };
    memset(expected, 0, sizeof(expected));

    uint32_t rng = 0x12345678u;
    uint32_t power_cuts = 0u;

    for (uint32_t iter = 0u; iter < 1000u; iter++) {
        rng = (rng * 1664525u) + 1013904223u;
        const uint16_t key_idx = (uint16_t)(rng & 3u);
        const uint16_t key     = (uint16_t)(key_idx + 1u);
        const size_t   len     = 16u + (size_t)((rng >> 8u) % 96u);

        uint8_t next_val[128];
        for (size_t i = 0u; i < len; i++) {
            next_val[i] = (uint8_t)((iter + i * 7u + key * 31u) & 0xFFu);
        }

        /* Every 7th write, arm a sudden power cut at a pseudo-random byte offset */
        const bool inject_fault = ((iter % 7u) == 3u);
        if (inject_fault) {
            nor.fault_armed       = true;
            nor.fault_after_bytes = (rng >> 16u) % 140u;
        } else {
            nor.fault_armed = false;
        }

        const int rc = phon_kv_put(&kv, key, next_val, len);
        nor.fault_armed = false;

        if (rc == PHON_KV_OK) {
            memcpy(expected[key_idx], next_val, len);
            exp_len[key_idx] = len;
        } else {
            power_cuts++;
            /* Simulate cold reboot after power loss -> remount */
            CHECK_TRUE(phon_kv_mount(&kv, &ops, SEC_A_ADDR, SEC_B_ADDR) == PHON_KV_OK, "remount after power loss");
        }

        /* Verify every key matches either prior committed truth (or newly committed if cut occurred after commit) */
        for (uint16_t k = 0u; k < 4u; k++) {
            uint8_t rd[128];
            size_t rd_len = 0u;
            const int grc = phon_kv_get(&kv, (uint16_t)(k + 1u), rd, sizeof(rd), &rd_len);
            if (exp_len[k] == 0u) {
                if (k == key_idx && rc != PHON_KV_OK && grc == PHON_KV_OK &&
                    rd_len == len && memcmp(rd, next_val, len) == 0) {
                    /* Cut happened after commit trailer finished -> accept new value */
                    memcpy(expected[k], next_val, len);
                    exp_len[k] = len;
                } else {
                    CHECK_TRUE(grc == PHON_KV_ERR_NOT_FOUND, "unwritten key stays absent");
                }
            } else {
                const bool match_old = (grc == PHON_KV_OK && rd_len == exp_len[k] &&
                                        memcmp(rd, expected[k], exp_len[k]) == 0);
                const bool match_new = (k == key_idx && rc != PHON_KV_OK &&
                                        grc == PHON_KV_OK && rd_len == len &&
                                        memcmp(rd, next_val, len) == 0);
                CHECK_TRUE(match_old || match_new, "power-loss rollback atomic (old or new, never corrupt)");
                if (match_new) {
                    memcpy(expected[k], next_val, len);
                    exp_len[k] = len;
                }
            }
        }
    }

    CHECK_TRUE(power_cuts > 50u, "exercised >50 simulated power cuts");
    CHECK_TRUE(nor.erase_count > 5u, "exercised multiple ping-pong sector compactions");
    CHECK_TRUE(phon_kv_generation(&kv) > 5u, "generation incremented monotonically");
}

int main(void)
{
    test_basic_crud_and_peq_snapshot();
    test_1000_writes_with_power_loss();

    if (g_failures == 0) {
        printf("[PASS] test_kv_store: 1000-cycle power-loss stress + PEQ snapshot OK\n");
        return 0;
    }
    fprintf(stderr, "[FAIL] test_kv_store: %d failure(s)\n", g_failures);
    return 1;
}
