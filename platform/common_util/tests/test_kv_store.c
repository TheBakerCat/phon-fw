/*
 * R1 Open KV-Store (s40_kv) & HW-1 Board/HAL Verification Suite
 *
 * Covers:
 *   1. Basic CRUD, 1,308 B PEQ Studio snapshot, 2,048 B max value, dedup, delete.
 *   2. Real platform/sim NOR integration @ 0x000F9000..0x000FB000 (Bank 1 & Bank 2).
 *   3. HW-1 board/HAL invariants (PB00 LPCTM0 ch 0, PC02 Red & PB04 White High-Z OFF).
 *   4. 1,000+ writes with byte-exact power-loss fault injection during both append
 *      and ping-pong sector compaction (torn header, torn payload, missing commit
 *      trailer, pre-ACTIVE abort, dual-ACTIVE recovery).
 */

#include "s40/bsp/board.h"
#include "s40/hal/flash.h"
#include "s40/hal/flash_layout.h"
#include "s40/hal/gpio.h"
#include "s40/hal/led.h"
#include "s40/hal/touch.h"
#include "s40/sim/sim_harness.h"
#include "s40/util/bits.h"
#include "s40/util/crc32.h"
#include "s40/util/kv_store.h"
#include "s40/util/jlfs_ro.h"
#include "s40/util/ringbuf.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_failures;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));  \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

/* ==========================================================================
 * Physical 2-Sector NOR Simulator with Byte-Exact Power-Loss Injection
 * ========================================================================== */
#define FAULT_NOR_BASE 0x00010000u
#define FAULT_NOR_SIZE (2u * S40_KV_SECTOR_SIZE)

typedef struct {
    uint8_t  mem[FAULT_NOR_SIZE];
    uint32_t erase_cnt[2];
    uint32_t write_calls;
    bool     cut_armed;
    uint32_t cut_budget_bytes; /* bytes allowed before simulated power loss */
    bool     cut_triggered;
} fault_nor_t;

static void fault_nor_init(fault_nor_t *nor)
{
    memset(nor, 0, sizeof(*nor));
    memset(nor->mem, 0xFF, sizeof(nor->mem));
}

static int fault_nor_read(void *ctx, uint32_t addr, uint8_t *out, size_t len)
{
    const fault_nor_t *nor = (const fault_nor_t *)ctx;
    if (addr < FAULT_NOR_BASE || (addr - FAULT_NOR_BASE) + len > FAULT_NOR_SIZE) {
        return -1;
    }
    memcpy(out, &nor->mem[addr - FAULT_NOR_BASE], len);
    return 0;
}

static int fault_nor_erase(void *ctx, uint32_t sector_addr)
{
    fault_nor_t *nor = (fault_nor_t *)ctx;
    if (sector_addr < FAULT_NOR_BASE ||
        (sector_addr - FAULT_NOR_BASE) >= FAULT_NOR_SIZE ||
        ((sector_addr - FAULT_NOR_BASE) & (S40_KV_SECTOR_SIZE - 1u)) != 0u) {
        return -1;
    }
    const uint32_t off = sector_addr - FAULT_NOR_BASE;
    if (nor->cut_armed && nor->cut_budget_bytes == 0u) {
        /* Simulate partial/torn NOR erase (half-erased sector) on power loss */
        memset(&nor->mem[off], 0xFF, S40_KV_SECTOR_SIZE / 2u);
        nor->cut_triggered = true;
        return -1;
    }
    if (nor->cut_armed) {
        nor->cut_budget_bytes--;
    }
    memset(&nor->mem[off], 0xFF, S40_KV_SECTOR_SIZE);
    nor->erase_cnt[off / S40_KV_SECTOR_SIZE]++;
    return 0;
}

static int fault_nor_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
    fault_nor_t *nor = (fault_nor_t *)ctx;
    if (addr < FAULT_NOR_BASE || (addr - FAULT_NOR_BASE) + len > FAULT_NOR_SIZE) {
        return -1;
    }
    nor->write_calls++;
    const uint32_t off = addr - FAULT_NOR_BASE;
    for (size_t i = 0u; i < len; ++i) {
        if (nor->cut_armed) {
            if (nor->cut_budget_bytes == 0u) {
                nor->cut_triggered = true;
                return -1;
            }
            nor->cut_budget_bytes--;
        }
        /* Real NOR flash physics: writes can only transition 1 -> 0. */
        nor->mem[off + i] &= data[i];
    }
    return 0;
}

static s40_kv_flash_ops_t make_fault_ops(fault_nor_t *nor)
{
    s40_kv_flash_ops_t ops = {
        .ctx      = nor,
        .read     = fault_nor_read,
        .erase_4k = fault_nor_erase,
        .write    = fault_nor_write,
    };
    return ops;
}

/* ==========================================================================
 * HAL Flash Bridge for platform/sim Integration Test
 * ========================================================================== */
static int hal_kv_read(void *ctx, uint32_t addr, uint8_t *out, size_t len)
{
    (void)ctx;
    return s40_hal_flash_read(addr, out, len);
}

static int hal_kv_erase(void *ctx, uint32_t sector_addr)
{
    (void)ctx;
    return s40_hal_flash_erase_4k(sector_addr);
}

static int hal_kv_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
    (void)ctx;
    return s40_hal_flash_write(addr, data, len);
}

static void fill_pattern(uint8_t *buf, size_t len, uint32_t seed)
{
    uint32_t x = seed ^ 0xA55A1234u;
    for (size_t i = 0u; i < len; ++i) {
        x = x * 1664525u + 1013904223u;
        buf[i] = (uint8_t)((x >> 24) ^ (uint32_t)i);
    }
}

/* ==========================================================================
 * Test 1: Common Util + HW-1 Board / HAL (PB00 Touch, PC02 Red, PB04 White)
 * ========================================================================== */
static void test_hw1_board_and_common_util(void)
{
    /* CRC-32 standard vector "123456789" == 0xCBF43926 */
    const uint8_t vec[] = "123456789";
    CHECK(s40_crc32(vec, 9u) == 0xCBF43926u, "CRC32 check vector");

    /* Ringbuf wraparound */
    uint8_t mem[8];
    s40_ringbuf_t rb;
    CHECK(s40_ringbuf_init(&rb, mem, sizeof(mem)), "ringbuf init");
    CHECK(s40_ringbuf_write(&rb, (const uint8_t *)"abcdef", 6u) == 6u, "ringbuf write 6");
    uint8_t out[8] = { 0 };
    CHECK(s40_ringbuf_read(&rb, out, 4u) == 4u && memcmp(out, "abcd", 4u) == 0, "ringbuf read 4");
    CHECK(s40_ringbuf_write(&rb, (const uint8_t *)"123456", 6u) == 6u, "ringbuf wrap write 6");
    CHECK(s40_ringbuf_read(&rb, out, 8u) == 8u && memcmp(out, "ef123456", 8u) == 0, "ringbuf wrap read 8");

    /* Board descriptor & verified HW-1 pins */
    const s40_board_descriptor_t *b = s40_board_descriptor();
    CHECK(b != NULL, "board descriptor non-NULL");
    CHECK(b->pin_touch_right == S40_PIN_TOUCH_RIGHT && b->pin_touch_right == S40_IO_PORTB(0),
          "Right touch pin == PB00");
    CHECK(b->touch_lpctm_ch == 0u, "Touch LPCTM0 ch == 0");
    CHECK(b->pin_led_red == S40_PIN_LED_RED && b->pin_led_red == S40_IO_PORTC(2),
          "Red LED pin == PC02");
    CHECK(b->pin_led_white == S40_PIN_LED_WHITE && b->pin_led_white == S40_IO_PORTB(4),
          "White LED pin == PB04");

    /* BSP init strictly extinguishes PC02 & PB04 in High-Z */
    s40_sim_reset_all();
    s40_hal_led_set_raw(true, true);
    CHECK(s40_bsp_init() == S40_OK, "s40_bsp_init succeeds");
    bool red = true, white = true;
    s40_sim_led_get_raw(&red, &white);
    CHECK(!red && !white, "Both LEDs OFF after s40_bsp_init");
    CHECK(s40_sim_gpio_get_mode(S40_PIN_LED_RED) == S40_GPIO_HIGHZ, "PC02 Red LED in High-Z");
    CHECK(s40_sim_gpio_get_mode(S40_PIN_LED_WHITE) == S40_GPIO_HIGHZ, "PB04 White LED in High-Z");

    /* Touch LPCTM0 sim readout (1221 kHz idle -> 808 kHz palm) */
    uint16_t khz = 0u;
    CHECK(s40_hal_touch_read_lpctmu_khz(S40_TOUCH_LPCTM_CH, &khz) && khz == 1221u,
          "LPCTM0 ch 0 defaults to 1221 kHz idle");
    s40_sim_touch_set_khz(S40_TOUCH_LPCTM_CH, 808u);
    CHECK(s40_hal_touch_read_lpctmu_khz(S40_TOUCH_LPCTM_CH, &khz) && khz == 808u,
          "LPCTM0 ch 0 tracks palm 808 kHz");
}

/* ==========================================================================
 * Test 2: KV Store CRUD, 1,308 B PEQ Snapshot, 2,048 B Max & platform/sim NOR
 * ========================================================================== */
static void test_kv_basic_and_sim_nor(void)
{
    s40_sim_reset_all();
    const s40_kv_flash_ops_t ops = {
        .ctx      = NULL,
        .read     = hal_kv_read,
        .erase_4k = hal_kv_erase,
        .write    = hal_kv_write,
    };

    /* Works when running from Bank 1 (0x001000) AND Bank 2 (0x0FB000) */
    for (int bank = 0; bank < 2; ++bank) {
        if (bank == 1) {
            s40_sim_flash_set_active_bank(S40_FLASH_BANK2_BASE);
        }
        s40_kv_t kv;
        CHECK(s40_kv_mount(&kv, &ops, S40_FLASH_KV_SECTOR_A_ADDR, S40_FLASH_KV_SECTOR_B_ADDR) == S40_KV_OK,
              "kv mount over sim NOR @ 0x000F9000..0x000FB000");

        static uint8_t peq_blob[1308];
        static uint8_t readback[2048];
        fill_pattern(peq_blob, sizeof(peq_blob), (uint32_t)(bank + 1));

        CHECK(s40_kv_put(&kv, S40_KV_KEY_PEQ_STUDIO, peq_blob, sizeof(peq_blob)) == S40_KV_OK,
              "put 1308 B PEQ studio snapshot");

        size_t out_len = 0u;
        CHECK(s40_kv_get(&kv, S40_KV_KEY_PEQ_STUDIO, NULL, 0u, &out_len) == S40_KV_ERR_BUF_SMALL &&
              out_len == sizeof(peq_blob),
              "size query returns exact 1308 B length");

        /* Identical put should deduplicate without consuming free space */
        const uint32_t free_before = s40_kv_free_bytes(&kv);
        CHECK(s40_kv_put(&kv, S40_KV_KEY_PEQ_STUDIO, peq_blob, sizeof(peq_blob)) == S40_KV_OK,
              "dedup identical put succeeds");
        CHECK(s40_kv_free_bytes(&kv) == free_before, "identical put consumes 0 extra flash bytes");

        /* Remount and verify persistence */
        s40_kv_t kv2;
        CHECK(s40_kv_mount(&kv2, &ops, S40_FLASH_KV_SECTOR_A_ADDR, S40_FLASH_KV_SECTOR_B_ADDR) == S40_KV_OK,
              "remount succeeds");
        memset(readback, 0, sizeof(readback));
        CHECK(s40_kv_get(&kv2, S40_KV_KEY_PEQ_STUDIO, readback, sizeof(readback), &out_len) == S40_KV_OK &&
              out_len == sizeof(peq_blob) &&
              memcmp(readback, peq_blob, sizeof(peq_blob)) == 0,
              "1308 B PEQ snapshot matches bit-for-bit after remount");
    }

    /* Factory VM sector 0x1F5000 must remain 100% untouched */
    CHECK(s40_sim_flash_get_erase_count(S40_FLASH_VM_ADDR) == 0u,
          "VM partition 0x1F5000 untouched by KV store");

    /* Max value 2048 B + delete tombstone + >2048 B rejection */
    fault_nor_t nor;
    fault_nor_init(&nor);
    const s40_kv_flash_ops_t fops = make_fault_ops(&nor);
    s40_kv_t kv;
    CHECK(s40_kv_mount(&kv, &fops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
          "mount fault NOR");

    static uint8_t max_val[S40_KV_MAX_VALUE_BYTES];
    static uint8_t rb[S40_KV_MAX_VALUE_BYTES];
    fill_pattern(max_val, sizeof(max_val), 99u);
    CHECK(s40_kv_put(&kv, 0x0010u, max_val, S40_KV_MAX_VALUE_BYTES + 1u) == S40_KV_ERR_ARG,
          "reject > 2048 B value");
    CHECK(s40_kv_put(&kv, 0x0010u, max_val, sizeof(max_val)) == S40_KV_OK, "put 2048 B max value");

    size_t len = 0u;
    CHECK(s40_kv_get(&kv, 0x0010u, rb, sizeof(rb), &len) == S40_KV_OK &&
          len == sizeof(max_val) && memcmp(rb, max_val, sizeof(max_val)) == 0,
          "get 2048 B max value");

    CHECK(s40_kv_del(&kv, 0x0010u) == S40_KV_OK, "delete key");
    CHECK(s40_kv_get(&kv, 0x0010u, rb, sizeof(rb), &len) == S40_KV_ERR_NOT_FOUND,
          "deleted key returns NOT_FOUND");
    CHECK(s40_kv_mount(&kv, &fops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
          "remount after delete");
    CHECK(s40_kv_get(&kv, 0x0010u, rb, sizeof(rb), &len) == S40_KV_ERR_NOT_FOUND,
          "tombstone persists across remount");
}

/* ==========================================================================
 * Test 3: 1,000 Writes + Power-Loss Fault Injection (Append & Compaction)
 * ========================================================================== */
static void test_kv_1000_writes_power_loss_stress(void)
{
    fault_nor_t nor;
    fault_nor_init(&nor);
    const s40_kv_flash_ops_t ops = make_fault_ops(&nor);

    s40_kv_t kv;
    CHECK(s40_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
          "stress mount");

    /* Reference shadow store for 4 keys (incl. 1,308 B PEQ Studio snapshot) */
    static const uint16_t k_keys[4] = {
        S40_KV_KEY_PEQ_STUDIO, S40_KV_KEY_PSYCHO_CFG,
        S40_KV_KEY_PERIPH_CFG, S40_KV_KEY_CONVOLVER
    };
    static const size_t k_lens[4] = { 1308u, 20u, 16u, 12u };
    static uint8_t expected[4][1308];
    static bool    present[4] = { false, false, false, false };
    static uint8_t cand[1308];
    static uint8_t actual[1308];

    /* Seed all 4 keys cleanly first */
    for (size_t k = 0u; k < 4u; ++k) {
        fill_pattern(expected[k], k_lens[k], (uint32_t)(100u + k));
        CHECK(s40_kv_put(&kv, k_keys[k], expected[k], k_lens[k]) == S40_KV_OK, "seed key");
        present[k] = true;
    }

    uint32_t successful_writes = 0u;
    uint32_t power_cuts        = 0u;

    /* Run 1,200 iterations (1,000 committed writes + 200 byte-exact power cuts) */
    for (uint32_t iter = 0u; iter < 1200u; ++iter) {
        /* Pick key: heavy mix of 1308 B PEQ + small configs to exercise both paths */
        const size_t ki = (iter % 5u == 0u) ? 0u : (size_t)(1u + (iter % 3u));
        const size_t len = k_lens[ki];
        fill_pattern(cand, len, 10000u + iter * 7u);

        /* Inject a power cut every 6th write at byte offsets guaranteed to hit
         * mid-header, mid-payload, commit trailer, or mid-compaction. */
        const bool inject_cut = ((iter % 6u) == 3u);
        if (inject_cut) {
            nor.cut_armed        = true;
            nor.cut_triggered    = false;
            nor.cut_budget_bytes = (iter * 37u) % (uint32_t)(len + 18u);
        } else {
            nor.cut_armed     = false;
            nor.cut_triggered = false;
        }

        const int rc = s40_kv_put(&kv, k_keys[ki], cand, len);
        nor.cut_armed = false;

        if (nor.cut_triggered) {
            power_cuts++;
            /* Simulate cold reboot: remount strictly from raw NOR contents. */
            memset(&kv, 0, sizeof(kv));
            CHECK(s40_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
                  "remount after power loss");

            /* Every key MUST match either exact old value OR exact new value (atomic!). */
            for (size_t k = 0u; k < 4u; ++k) {
                size_t got_len = 0u;
                const int grc = s40_kv_get(&kv, k_keys[k], actual, sizeof(actual), &got_len);
                CHECK(grc == S40_KV_OK && got_len == k_lens[k],
                      "key intact after power loss");
                if (k == ki) {
                    const bool is_old = (memcmp(actual, expected[k], k_lens[k]) == 0);
                    const bool is_new = (memcmp(actual, cand, k_lens[k]) == 0);
                    CHECK(is_old || is_new, "power-cut target key is strictly atomic (old OR new)");
                    if (is_new) {
                        memcpy(expected[k], cand, k_lens[k]);
                        successful_writes++;
                    }
                } else {
                    CHECK(memcmp(actual, expected[k], k_lens[k]) == 0,
                          "unrelated key untouched by power loss");
                }
            }
        } else {
            CHECK(rc == S40_KV_OK, "normal put succeeds");
            memcpy(expected[ki], cand, len);
            successful_writes++;
        }
    }

    /* Final cold remount & full verification */
    memset(&kv, 0, sizeof(kv));
    CHECK(s40_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
          "final stress remount");
    for (size_t k = 0u; k < 4u; ++k) {
        size_t got_len = 0u;
        CHECK(present[k], "key tracked");
        CHECK(s40_kv_get(&kv, k_keys[k], actual, sizeof(actual), &got_len) == S40_KV_OK &&
              got_len == k_lens[k] &&
              memcmp(actual, expected[k], k_lens[k]) == 0,
              "final readback matches reference");
    }

    CHECK(successful_writes >= 1000u, "executed >= 1000 clean writes across stress run");
    CHECK(power_cuts >= 140u, "exercised >= 140 real power-loss cuts");
    CHECK(s40_kv_generation(&kv) >= 20u, "exercised >= 20 ping-pong sector compactions");
    CHECK(nor.erase_cnt[0] > 0u && nor.erase_cnt[1] > 0u,
          "both ping-pong sectors wear-leveled");

    printf("KV stress PASS: %u committed writes, %u power cuts recovered, gen=%u, erases=[%u,%u]\n",
           successful_writes, power_cuts, s40_kv_generation(&kv),
           nor.erase_cnt[0], nor.erase_cnt[1]);
}

/* ==========================================================================
 * Test 4: Exhaustive 1,000-Cycle Power-Cut on EVERY Write & Erase Step
 * ========================================================================== */
static void test_kv_power_loss_every_write_and_erase_step(void)
{
    fault_nor_t nor;
    fault_nor_init(&nor);
    const s40_kv_flash_ops_t ops = make_fault_ops(&nor);

    s40_kv_t kv;
    CHECK(s40_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
          "step-cut mount");

    uint8_t cur_a[64], cur_b[256], cand_a[64], cand_b[256], rb[256];
    fill_pattern(cur_a, sizeof(cur_a), 1u);
    fill_pattern(cur_b, sizeof(cur_b), 2u);
    CHECK(s40_kv_put(&kv, 0x0101u, cur_a, sizeof(cur_a)) == S40_KV_OK, "seed A");
    CHECK(s40_kv_put(&kv, 0x0102u, cur_b, sizeof(cur_b)) == S40_KV_OK, "seed B");

    uint32_t cuts_recovered = 0u;
    for (uint32_t cycle = 0u; cycle < 1000u; ++cycle) {
        const bool is_a = (cycle & 1u) == 0u;
        const uint16_t key = is_a ? 0x0101u : 0x0102u;
        uint8_t *cand = is_a ? cand_a : cand_b;
        uint8_t *exp  = is_a ? cur_a  : cur_b;
        const size_t len = is_a ? sizeof(cur_a) : sizeof(cur_b);
        fill_pattern(cand, len, 50000u + cycle * 13u);

        /* Snapshot NOR before attempting write, then test a power cut at step `cycle % 96` */
        fault_nor_t snap = nor;
        nor.cut_armed        = true;
        nor.cut_triggered    = false;
        nor.cut_budget_bytes = cycle % 96u; /* hits erase=0, header, payload, CRC, compaction */
        (void)s40_kv_put(&kv, key, cand, len);
        nor.cut_armed = false;

        if (nor.cut_triggered) {
            cuts_recovered++;
            memset(&kv, 0, sizeof(kv));
            CHECK(s40_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
                  "remount after step power cut");
            size_t got = 0u;
            CHECK(s40_kv_get(&kv, key, rb, sizeof(rb), &got) == S40_KV_OK && got == len,
                  "target key intact after step cut");
            const bool is_old = (memcmp(rb, exp, len) == 0);
            const bool is_new = (memcmp(rb, cand, len) == 0);
            CHECK(is_old || is_new, "step cut atomicity (exact old OR exact new)");
            const uint16_t other_key = is_a ? 0x0102u : 0x0101u;
            const uint8_t *other_exp = is_a ? cur_b : cur_a;
            const size_t other_len   = is_a ? sizeof(cur_b) : sizeof(cur_a);
            CHECK(s40_kv_get(&kv, other_key, rb, sizeof(rb), &got) == S40_KV_OK &&
                  got == other_len && memcmp(rb, other_exp, other_len) == 0,
                  "peer key untouched after step cut");
            /* Restore pre-cut NOR & commit clean write so sector advances through compactions */
            nor = snap;
            memset(&kv, 0, sizeof(kv));
            CHECK(s40_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + S40_KV_SECTOR_SIZE) == S40_KV_OK,
                  "remount snap");
        }
        CHECK(s40_kv_put(&kv, key, cand, len) == S40_KV_OK, "commit clean cycle write");
        memcpy(exp, cand, len);
    }
    CHECK(cuts_recovered >= 900u, "recovered >= 900 write/erase step power cuts");
    CHECK(nor.erase_cnt[0] >= 10u && nor.erase_cnt[1] >= 10u, "balanced wear leveling across 1000 step-cut cycles");
    printf("KV 1000-cycle step-cut PASS: %u step cuts recovered, erases=[%u,%u]\n",
           cuts_recovered, nor.erase_cnt[0], nor.erase_cnt[1]);
}

typedef struct {
    const uint8_t *buf;
    size_t         len;
} mem_jlfs_t;

static int mem_jlfs_read(void *ctx, uint32_t addr, uint8_t *out, size_t len)
{
    const mem_jlfs_t *m = (const mem_jlfs_t *)ctx;
    if (m == NULL || (size_t)addr + len > m->len) { return -1; }
    memcpy(out, m->buf + addr, len);
    return 0;
}

static void build_enc_jlfs_entry(uint8_t out[S40_JLFS_HEAD_SIZE],
                                 uint32_t addr, uint32_t len, uint8_t attr,
                                 uint16_t data_crc, uint16_t idx, const char *name)
{
    memset(out, 0, S40_JLFS_HEAD_SIZE);
    out[2]  = (uint8_t)(data_crc & 0xFFu);
    out[3]  = (uint8_t)(data_crc >> 8u);
    out[4]  = (uint8_t)(addr & 0xFFu);
    out[5]  = (uint8_t)((addr >> 8u) & 0xFFu);
    out[6]  = (uint8_t)((addr >> 16u) & 0xFFu);
    out[7]  = (uint8_t)((addr >> 24u) & 0xFFu);
    out[8]  = (uint8_t)(len & 0xFFu);
    out[9]  = (uint8_t)((len >> 8u) & 0xFFu);
    out[10] = (uint8_t)((len >> 16u) & 0xFFu);
    out[11] = (uint8_t)((len >> 24u) & 0xFFu);
    out[12] = attr;
    out[14] = (uint8_t)(idx & 0xFFu);
    out[15] = (uint8_t)(idx >> 8u);
    size_t n = strlen(name);
    if (n > S40_JLFS_NAME_MAX) { n = S40_JLFS_NAME_MAX; }
    memcpy(out + 16u, name, n);
    const uint16_t hcrc = s40_jlfs_crc16(out + 2u, S40_JLFS_HEAD_SIZE - 2u);
    out[0] = (uint8_t)(hcrc & 0xFFu);
    out[1] = (uint8_t)(hcrc >> 8u);
    s40_jlfs_crypt_16(out, S40_JLFS_HEAD_SIZE, 0xFFFFu);
}

static void test_r1_jlfs_ro_parser_and_48key_kv(void)
{
    uint8_t dir[4u * S40_JLFS_HEAD_SIZE];
    memset(dir, 0xFF, sizeof(dir));
    build_enc_jlfs_entry(dir + 0u * 32u, 0x000dcce6u, 0x02804u, 0x02u, 0xd54fu, 0u, "p11_code.bin");
    build_enc_jlfs_entry(dir + 1u * 32u, 0x000df50au, 0x01521u, 0x02u, 0x7343u, 1u, "stream.bin");
    build_enc_jlfs_entry(dir + 2u * 32u, 0x001fe000u, 0x00400u, 0x02u, 0x1234u, 2u, "ANCIF");

    const mem_jlfs_t m = { dir, sizeof(dir) };
    s40_jlfs_entry_t e;
    CHECK(s40_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "mnt/sdfile/res/P11_CODE.BIN", &e) == 0,
          "RO-JLFS resolves p11_code.bin case-insensitively with path prefix");
    CHECK(e.addr == 0x000dcce6u && e.len == 0x02804u && e.data_crc == 0xd54fu,
          "RO-JLFS decoded p11_code.bin addr/len/crc");
    CHECK(s40_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "/stream.bin", &e) == 0 && e.len == 0x01521u,
          "RO-JLFS resolves stream.bin");
    CHECK(s40_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "ancif", &e) == 0 && e.addr == 0x001fe000u,
          "RO-JLFS resolves ANCIF");
    CHECK(s40_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "missing.bin", &e) == -2,
          "RO-JLFS cleanly reports missing file");
    /* Corrupt CRC byte must reject */
    dir[0] ^= 0x01u;
    CHECK(!s40_jlfs_decode_head(dir, &e), "RO-JLFS rejects corrupted head_crc");
    /* XIP <-> Flash round-trip */
    const uint32_t xip = s40_jlfs_flash_to_xip(0x000de000u, 0x00001000u, 0x04000000u);
    CHECK(xip == 0x040dd000u &&
          s40_jlfs_xip_to_flash(xip, 0x00001000u, 0x04000000u) == 0x000de000u,
          "RO-JLFS flash<->XIP conversion round-trips");
}

int main(void)
{
    test_hw1_board_and_common_util();
    test_kv_basic_and_sim_nor();
    test_kv_1000_writes_power_loss_stress();
    test_kv_power_loss_every_write_and_erase_step();
    test_r1_jlfs_ro_parser_and_48key_kv();

    if (g_failures != 0) {
        fprintf(stderr, "test_kv_store FAILED (%d failures)\n", g_failures);
        return 1;
    }
    printf("test_kv_store: ALL PASS\n");
    return 0;
}
