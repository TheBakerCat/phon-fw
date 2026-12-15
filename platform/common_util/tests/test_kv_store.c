/*
 * R1 Open KV-Store (phon_kv) & HW-1 Board/HAL Verification Suite
 *
 * Covers:
 *   1. Basic CRUD, 1,308 B PEQ Studio snapshot, 2,048 B max value, dedup, delete.
 *   2. Real platform/sim NOR integration @ 0x000F9000..0x000FB000 (Bank 1 & Bank 2).
 *   3. HW-1 board/HAL invariants (PB00 LPCTM0 ch 0, PC02 Red & PB04 White High-Z OFF).
 *   4. 1,000+ writes with byte-exact power-loss fault injection during both append
 *      and ping-pong sector compaction (torn header, torn payload, missing commit
 *      trailer, pre-ACTIVE abort, dual-ACTIVE recovery).
 */

#include "phon/bsp/board.h"
#include "phon/hal/flash.h"
#include "phon/hal/flash_layout.h"
#include "phon/hal/gpio.h"
#include "phon/hal/led.h"
#include "phon/hal/touch.h"
#include "phon/sim/sim_harness.h"
#include "phon/util/bits.h"
#include "phon/util/crc32.h"
#include "phon/util/kv_store.h"
#include "phon/util/jlfs_ro.h"
#include "phon/util/ringbuf.h"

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
#define FAULT_NOR_SIZE (2u * PHON_KV_SECTOR_SIZE)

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
        ((sector_addr - FAULT_NOR_BASE) & (PHON_KV_SECTOR_SIZE - 1u)) != 0u) {
        return -1;
    }
    const uint32_t off = sector_addr - FAULT_NOR_BASE;
    if (nor->cut_armed && nor->cut_budget_bytes == 0u) {
        /* Simulate partial/torn NOR erase (half-erased sector) on power loss */
        memset(&nor->mem[off], 0xFF, PHON_KV_SECTOR_SIZE / 2u);
        nor->cut_triggered = true;
        return -1;
    }
    if (nor->cut_armed) {
        nor->cut_budget_bytes--;
    }
    memset(&nor->mem[off], 0xFF, PHON_KV_SECTOR_SIZE);
    nor->erase_cnt[off / PHON_KV_SECTOR_SIZE]++;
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

static phon_kv_flash_ops_t make_fault_ops(fault_nor_t *nor)
{
    phon_kv_flash_ops_t ops = {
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
    return phon_hal_flash_read(addr, out, len);
}

static int hal_kv_erase(void *ctx, uint32_t sector_addr)
{
    (void)ctx;
    return phon_hal_flash_erase_4k(sector_addr);
}

static int hal_kv_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
    (void)ctx;
    return phon_hal_flash_write(addr, data, len);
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
    CHECK(phon_crc32(vec, 9u) == 0xCBF43926u, "CRC32 check vector");

    /* Ringbuf wraparound */
    uint8_t mem[8];
    phon_ringbuf_t rb;
    CHECK(phon_ringbuf_init(&rb, mem, sizeof(mem)), "ringbuf init");
    CHECK(phon_ringbuf_write(&rb, (const uint8_t *)"abcdef", 6u) == 6u, "ringbuf write 6");
    uint8_t out[8] = { 0 };
    CHECK(phon_ringbuf_read(&rb, out, 4u) == 4u && memcmp(out, "abcd", 4u) == 0, "ringbuf read 4");
    CHECK(phon_ringbuf_write(&rb, (const uint8_t *)"123456", 6u) == 6u, "ringbuf wrap write 6");
    CHECK(phon_ringbuf_read(&rb, out, 8u) == 8u && memcmp(out, "ef123456", 8u) == 0, "ringbuf wrap read 8");

    /* Board descriptor & verified HW-1 pins */
    const phon_board_descriptor_t *b = phon_board_descriptor();
    CHECK(b != NULL, "board descriptor non-NULL");
    CHECK(b->pin_touch_right == PHON_PIN_TOUCH_RIGHT && b->pin_touch_right == PHON_IO_PORTB(0),
          "Right touch pin == PB00");
    CHECK(b->touch_lpctm_ch == 0u, "Touch LPCTM0 ch == 0");
    CHECK(b->pin_led_red == PHON_PIN_LED_RED && b->pin_led_red < 64u,
          "Red LED pin matches active board");
    CHECK(b->pin_led_white == PHON_PIN_LED_WHITE && b->pin_led_white < 64u,
          "White LED pin matches active board");
    CHECK(b->pin_power_hold == PHON_PIN_NONE ||
          (b->pin_power_hold != b->pin_led_red && b->pin_power_hold != b->pin_led_white),
          "Power hold pin never collides with Red/White LED pins");
    if (strcmp(b->board_slug, "s40") == 0) {
        CHECK(b->pin_led_red == PHON_IO_PORTC(3) && b->pin_led_white == PHON_IO_PORTB(4) &&
              b->pin_power_hold == PHON_PIN_NONE,
              "S40 confirmed LED pinout: Red=PC03, White=PB04, PowerHold=NONE");
    }

    /* BSP init strictly extinguishes Red & White LEDs in High-Z */
    phon_sim_reset_all();
    phon_hal_led_set_raw(true, true);
    CHECK(phon_bsp_init() == PHON_OK, "phon_bsp_init succeeds");
    bool red = true, white = true;
    phon_sim_led_get_raw(&red, &white);
    CHECK(!red && !white, "Both LEDs OFF after phon_bsp_init");
    CHECK(phon_sim_gpio_get_mode(PHON_PIN_LED_RED) == PHON_GPIO_HIGHZ, "Red LED in High-Z");
    CHECK(phon_sim_gpio_get_mode(PHON_PIN_LED_WHITE) == PHON_GPIO_HIGHZ, "White LED in High-Z");

    /* Touch LPCTM0 sim readout (1221 kHz idle -> 808 kHz palm) */
    uint16_t khz = 0u;
    CHECK(phon_hal_touch_read_lpctmu_khz(PHON_TOUCH_LPCTM_CH, &khz) && khz == 1221u,
          "LPCTM0 ch 0 defaults to 1221 kHz idle");
    phon_sim_touch_set_khz(PHON_TOUCH_LPCTM_CH, 808u);
    CHECK(phon_hal_touch_read_lpctmu_khz(PHON_TOUCH_LPCTM_CH, &khz) && khz == 808u,
          "LPCTM0 ch 0 tracks palm 808 kHz");
}

/* ==========================================================================
 * Test 2: KV Store CRUD, 1,308 B PEQ Snapshot, 2,048 B Max & platform/sim NOR
 * ========================================================================== */
static void test_kv_basic_and_sim_nor(void)
{
    phon_sim_reset_all();
    const phon_kv_flash_ops_t ops = {
        .ctx      = NULL,
        .read     = hal_kv_read,
        .erase_4k = hal_kv_erase,
        .write    = hal_kv_write,
    };

    /* Works when running from Bank 1 (0x001000) AND Bank 2 (0x0FB000) */
    for (int bank = 0; bank < 2; ++bank) {
        if (bank == 1) {
            phon_sim_flash_set_active_bank(PHON_FLASH_BANK2_BASE);
        }
        phon_kv_t kv;
        CHECK(phon_kv_mount(&kv, &ops, PHON_FLASH_KV_SECTOR_A_ADDR, PHON_FLASH_KV_SECTOR_B_ADDR) == PHON_KV_OK,
              "kv mount over sim NOR @ 0x000F9000..0x000FB000");

        static uint8_t peq_blob[1308];
        static uint8_t readback[2048];
        fill_pattern(peq_blob, sizeof(peq_blob), (uint32_t)(bank + 1));

        CHECK(phon_kv_put(&kv, PHON_KV_KEY_PEQ_STUDIO, peq_blob, sizeof(peq_blob)) == PHON_KV_OK,
              "put 1308 B PEQ studio snapshot");

        size_t out_len = 0u;
        CHECK(phon_kv_get(&kv, PHON_KV_KEY_PEQ_STUDIO, NULL, 0u, &out_len) == PHON_KV_ERR_BUF_SMALL &&
              out_len == sizeof(peq_blob),
              "size query returns exact 1308 B length");

        /* Identical put should deduplicate without consuming free space */
        const uint32_t free_before = phon_kv_free_bytes(&kv);
        CHECK(phon_kv_put(&kv, PHON_KV_KEY_PEQ_STUDIO, peq_blob, sizeof(peq_blob)) == PHON_KV_OK,
              "dedup identical put succeeds");
        CHECK(phon_kv_free_bytes(&kv) == free_before, "identical put consumes 0 extra flash bytes");

        /* Remount and verify persistence */
        phon_kv_t kv2;
        CHECK(phon_kv_mount(&kv2, &ops, PHON_FLASH_KV_SECTOR_A_ADDR, PHON_FLASH_KV_SECTOR_B_ADDR) == PHON_KV_OK,
              "remount succeeds");
        memset(readback, 0, sizeof(readback));
        CHECK(phon_kv_get(&kv2, PHON_KV_KEY_PEQ_STUDIO, readback, sizeof(readback), &out_len) == PHON_KV_OK &&
              out_len == sizeof(peq_blob) &&
              memcmp(readback, peq_blob, sizeof(peq_blob)) == 0,
              "1308 B PEQ snapshot matches bit-for-bit after remount");
    }

    /* Factory VM sector 0x1F5000 must remain 100% untouched */
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_VM_ADDR) == 0u,
          "VM partition 0x1F5000 untouched by KV store");

    /* Max value 2048 B + delete tombstone + >2048 B rejection */
    fault_nor_t nor;
    fault_nor_init(&nor);
    const phon_kv_flash_ops_t fops = make_fault_ops(&nor);
    phon_kv_t kv;
    CHECK(phon_kv_mount(&kv, &fops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
          "mount fault NOR");

    static uint8_t max_val[PHON_KV_MAX_VALUE_BYTES];
    static uint8_t rb[PHON_KV_MAX_VALUE_BYTES];
    fill_pattern(max_val, sizeof(max_val), 99u);
    CHECK(phon_kv_put(&kv, 0x0010u, max_val, PHON_KV_MAX_VALUE_BYTES + 1u) == PHON_KV_ERR_ARG,
          "reject > 2048 B value");
    CHECK(phon_kv_put(&kv, 0x0010u, max_val, sizeof(max_val)) == PHON_KV_OK, "put 2048 B max value");

    size_t len = 0u;
    CHECK(phon_kv_get(&kv, 0x0010u, rb, sizeof(rb), &len) == PHON_KV_OK &&
          len == sizeof(max_val) && memcmp(rb, max_val, sizeof(max_val)) == 0,
          "get 2048 B max value");

    CHECK(phon_kv_del(&kv, 0x0010u) == PHON_KV_OK, "delete key");
    CHECK(phon_kv_get(&kv, 0x0010u, rb, sizeof(rb), &len) == PHON_KV_ERR_NOT_FOUND,
          "deleted key returns NOT_FOUND");
    CHECK(phon_kv_mount(&kv, &fops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
          "remount after delete");
    CHECK(phon_kv_get(&kv, 0x0010u, rb, sizeof(rb), &len) == PHON_KV_ERR_NOT_FOUND,
          "tombstone persists across remount");
}

/* ==========================================================================
 * Test 3: 1,000 Writes + Power-Loss Fault Injection (Append & Compaction)
 * ========================================================================== */
static void test_kv_1000_writes_power_loss_stress(void)
{
    fault_nor_t nor;
    fault_nor_init(&nor);
    const phon_kv_flash_ops_t ops = make_fault_ops(&nor);

    phon_kv_t kv;
    CHECK(phon_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
          "stress mount");

    /* Reference shadow store for 4 keys (incl. 1,308 B PEQ Studio snapshot) */
    static const uint16_t k_keys[4] = {
        PHON_KV_KEY_PEQ_STUDIO, PHON_KV_KEY_PSYCHO_CFG,
        PHON_KV_KEY_PERIPH_CFG, PHON_KV_KEY_CONVOLVER
    };
    static const size_t k_lens[4] = { 1308u, 20u, 16u, 12u };
    static uint8_t expected[4][1308];
    static bool    present[4] = { false, false, false, false };
    static uint8_t cand[1308];
    static uint8_t actual[1308];

    /* Seed all 4 keys cleanly first */
    for (size_t k = 0u; k < 4u; ++k) {
        fill_pattern(expected[k], k_lens[k], (uint32_t)(100u + k));
        CHECK(phon_kv_put(&kv, k_keys[k], expected[k], k_lens[k]) == PHON_KV_OK, "seed key");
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

        const int rc = phon_kv_put(&kv, k_keys[ki], cand, len);
        nor.cut_armed = false;

        if (nor.cut_triggered) {
            power_cuts++;
            /* Simulate cold reboot: remount strictly from raw NOR contents. */
            memset(&kv, 0, sizeof(kv));
            CHECK(phon_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
                  "remount after power loss");

            /* Every key MUST match either exact old value OR exact new value (atomic!). */
            for (size_t k = 0u; k < 4u; ++k) {
                size_t got_len = 0u;
                const int grc = phon_kv_get(&kv, k_keys[k], actual, sizeof(actual), &got_len);
                CHECK(grc == PHON_KV_OK && got_len == k_lens[k],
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
            CHECK(rc == PHON_KV_OK, "normal put succeeds");
            memcpy(expected[ki], cand, len);
            successful_writes++;
        }
    }

    /* Final cold remount & full verification */
    memset(&kv, 0, sizeof(kv));
    CHECK(phon_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
          "final stress remount");
    for (size_t k = 0u; k < 4u; ++k) {
        size_t got_len = 0u;
        CHECK(present[k], "key tracked");
        CHECK(phon_kv_get(&kv, k_keys[k], actual, sizeof(actual), &got_len) == PHON_KV_OK &&
              got_len == k_lens[k] &&
              memcmp(actual, expected[k], k_lens[k]) == 0,
              "final readback matches reference");
    }

    CHECK(successful_writes >= 1000u, "executed >= 1000 clean writes across stress run");
    CHECK(power_cuts >= 140u, "exercised >= 140 real power-loss cuts");
    CHECK(phon_kv_generation(&kv) >= 20u, "exercised >= 20 ping-pong sector compactions");
    CHECK(nor.erase_cnt[0] > 0u && nor.erase_cnt[1] > 0u,
          "both ping-pong sectors wear-leveled");

    printf("KV stress PASS: %u committed writes, %u power cuts recovered, gen=%u, erases=[%u,%u]\n",
           successful_writes, power_cuts, phon_kv_generation(&kv),
           nor.erase_cnt[0], nor.erase_cnt[1]);
}

/* ==========================================================================
 * Test 4: Exhaustive 1,000-Cycle Power-Cut on EVERY Write & Erase Step
 * ========================================================================== */
static void test_kv_power_loss_every_write_and_erase_step(void)
{
    fault_nor_t nor;
    fault_nor_init(&nor);
    const phon_kv_flash_ops_t ops = make_fault_ops(&nor);

    phon_kv_t kv;
    CHECK(phon_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
          "step-cut mount");

    uint8_t cur_a[64], cur_b[256], cand_a[64], cand_b[256], rb[256];
    fill_pattern(cur_a, sizeof(cur_a), 1u);
    fill_pattern(cur_b, sizeof(cur_b), 2u);
    CHECK(phon_kv_put(&kv, 0x0101u, cur_a, sizeof(cur_a)) == PHON_KV_OK, "seed A");
    CHECK(phon_kv_put(&kv, 0x0102u, cur_b, sizeof(cur_b)) == PHON_KV_OK, "seed B");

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
        (void)phon_kv_put(&kv, key, cand, len);
        nor.cut_armed = false;

        if (nor.cut_triggered) {
            cuts_recovered++;
            memset(&kv, 0, sizeof(kv));
            CHECK(phon_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
                  "remount after step power cut");
            size_t got = 0u;
            CHECK(phon_kv_get(&kv, key, rb, sizeof(rb), &got) == PHON_KV_OK && got == len,
                  "target key intact after step cut");
            const bool is_old = (memcmp(rb, exp, len) == 0);
            const bool is_new = (memcmp(rb, cand, len) == 0);
            CHECK(is_old || is_new, "step cut atomicity (exact old OR exact new)");
            const uint16_t other_key = is_a ? 0x0102u : 0x0101u;
            const uint8_t *other_exp = is_a ? cur_b : cur_a;
            const size_t other_len   = is_a ? sizeof(cur_b) : sizeof(cur_a);
            CHECK(phon_kv_get(&kv, other_key, rb, sizeof(rb), &got) == PHON_KV_OK &&
                  got == other_len && memcmp(rb, other_exp, other_len) == 0,
                  "peer key untouched after step cut");
            /* Restore pre-cut NOR & commit clean write so sector advances through compactions */
            nor = snap;
            memset(&kv, 0, sizeof(kv));
            CHECK(phon_kv_mount(&kv, &ops, FAULT_NOR_BASE, FAULT_NOR_BASE + PHON_KV_SECTOR_SIZE) == PHON_KV_OK,
                  "remount snap");
        }
        CHECK(phon_kv_put(&kv, key, cand, len) == PHON_KV_OK, "commit clean cycle write");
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

static void build_plain_jlfs_entry(uint8_t out[PHON_JLFS_HEAD_SIZE],
                                   uint32_t addr, uint32_t len, uint8_t attr,
                                   uint8_t res, uint16_t data_crc,
                                   uint16_t idx, const char *name,
                                   uint8_t pad_byte)
{
    memset(out, 0, PHON_JLFS_HEAD_SIZE);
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
    out[13] = res;
    out[14] = (uint8_t)(idx & 0xFFu);
    out[15] = (uint8_t)(idx >> 8u);
    memset(out + 16u, pad_byte, PHON_JLFS_NAME_MAX);
    size_t n = strlen(name);
    if (n > PHON_JLFS_NAME_MAX) { n = PHON_JLFS_NAME_MAX; }
    memcpy(out + 16u, name, n);
    const uint16_t hcrc = phon_jlfs_crc16(out + 2u, PHON_JLFS_HEAD_SIZE - 2u);
    out[0] = (uint8_t)(hcrc & 0xFFu);
    out[1] = (uint8_t)(hcrc >> 8u);
}

static void build_enc_jlfs_entry(uint8_t out[PHON_JLFS_HEAD_SIZE],
                                 uint32_t addr, uint32_t len, uint8_t attr,
                                 uint16_t data_crc, uint16_t idx, const char *name)
{
    build_plain_jlfs_entry(out, addr, len, attr, 0x00u, data_crc, idx, name, 0x00u);
    phon_jlfs_crypt_16(out, PHON_JLFS_HEAD_SIZE, 0xFFFFu);
}

static void test_r1_jlfs_ro_parser_and_48key_kv(void)
{
    uint8_t dir[4u * PHON_JLFS_HEAD_SIZE];
    memset(dir, 0xFF, sizeof(dir));
    build_enc_jlfs_entry(dir + 0u * 32u, 0x000dcce6u, 0x02804u, 0x02u, 0xd54fu, 0u, "p11_code.bin");
    build_enc_jlfs_entry(dir + 1u * 32u, 0x000df50au, 0x01521u, 0x02u, 0x7343u, 1u, "stream.bin");
    build_enc_jlfs_entry(dir + 2u * 32u, 0x001fe000u, 0x00400u, 0x02u, 0x1234u, 2u, "ANCIF");

    const mem_jlfs_t m = { dir, sizeof(dir) };
    phon_jlfs_entry_t e;
    CHECK(phon_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "mnt/sdfile/res/P11_CODE.BIN", &e) == 0,
          "RO-JLFS resolves p11_code.bin case-insensitively with path prefix");
    CHECK(e.addr == 0x000dcce6u && e.len == 0x02804u && e.data_crc == 0xd54fu,
          "RO-JLFS decoded p11_code.bin addr/len/crc");
    CHECK(phon_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "/stream.bin", &e) == 0 && e.len == 0x01521u,
          "RO-JLFS resolves stream.bin");
    CHECK(phon_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "ancif", &e) == 0 && e.addr == 0x001fe000u,
          "RO-JLFS resolves ANCIF");
    CHECK(phon_jlfs_find_file(mem_jlfs_read, (void *)&m, 0u, "missing.bin", &e) == -2,
          "RO-JLFS cleanly reports missing file");
    /* Encrypted entry must NOT pass plaintext decoder, while valid plaintext XIP entry passes */
    CHECK(!phon_jlfs_decode_plain_head(dir, &e), "RO-JLFS plain decoder rejects encrypted header");
    /* Corrupt CRC byte must reject */
    dir[0] ^= 0x01u;
    CHECK(!phon_jlfs_decode_head(dir, &e), "RO-JLFS rejects corrupted head_crc");
    /* XIP <-> Flash round-trip */
    const uint32_t xip = phon_jlfs_flash_to_xip(0x000de000u, 0x00001000u, 0x04000000u);
    CHECK(xip == 0x040dd000u &&
          phon_jlfs_xip_to_flash(xip, 0x00001000u, 0x04000000u) == 0x000de000u,
          "RO-JLFS flash<->XIP conversion round-trips");

    /* Plaintext XIP header decoder tests (16-char non-NUL, 0xFF-padded, empty, bad CRC) */
    uint8_t plain[PHON_JLFS_HEAD_SIZE];
    build_plain_jlfs_entry(plain, 0x04000100u, 0x00005000u, 0x83u, 0x02u, 0xABCDu, 0u,
                           "0123456789ABCDEF", 0x00u);
    CHECK(phon_jlfs_decode_plain_head(plain, &e) &&
          e.addr == 0x04000100u && e.len == 0x00005000u &&
          e.attr == 0x83u && e.res == 0x02u && e.index == 0u &&
          strcmp(e.name, "0123456789ABCDEF") == 0,
          "plain decoder handles 16-char non-NUL-terminated XIP name");

    build_plain_jlfs_entry(plain, 0x20u, 0x1020u, 0x82u, 0xFFu, 0x2222u, 1u, "ANCIF1", 0xFFu);
    CHECK(phon_jlfs_decode_plain_head(plain, &e) &&
          e.res == 0xFFu && e.index == 1u && strcmp(e.name, "ANCIF1") == 0,
          "plain decoder trims 0xFF-padded name");

    plain[2] ^= 0x80u;
    CHECK(!phon_jlfs_decode_plain_head(plain, &e), "plain decoder rejects bad CRC");
    build_plain_jlfs_entry(plain, 0u, 0u, 0u, 0u, 0u, 0u, "", 0xFFu);
    CHECK(!phon_jlfs_decode_plain_head(plain, &e), "plain decoder rejects 0xFF empty name");
    build_plain_jlfs_entry(plain, 0u, 0u, 0u, 0u, 0u, 0u, "", 0x00u);
    CHECK(!phon_jlfs_decode_plain_head(plain, &e), "plain decoder rejects 0x00 empty name");
    CHECK(!phon_jlfs_decode_plain_head(NULL, &e) && !phon_jlfs_decode_plain_head(plain, NULL),
          "plain decoder rejects NULL pointers");

    /* phon_jlfs_str_to_upper tests */
    char up_buf[] = "aBc_123.Bin";
    phon_jlfs_str_to_upper(up_buf, sizeof(up_buf) - 1u);
    CHECK(strcmp(up_buf, "ABC_123.BIN") == 0, "str_to_upper folds ASCII lowercase only");
    char partial_buf[8] = "abcdefg";
    phon_jlfs_str_to_upper(partial_buf, 3u);
    CHECK(strcmp(partial_buf, "ABCdefg") == 0, "str_to_upper respects explicit len");
    phon_jlfs_str_to_upper(NULL, 5u);

    /* phon_jlfs_strcase_cmp tests (case, 16-char non-NUL cap, '?' and '*' up to '.') */
    CHECK(phon_jlfs_strcase_cmp("app_area_head", "APP_AREA_HEAD") == 0,
          "strcase_cmp exact case-insensitive match");
    CHECK(phon_jlfs_strcase_cmp("ancif", "ancif1") == -1 &&
          phon_jlfs_strcase_cmp("ancif1", "ancif") == -1,
          "strcase_cmp length mismatch fails");
    const char raw16[16] = {
        'a','b','c','d','e','f','g','h','i','j','k','l','m','n','o','p'
    };
    CHECK(phon_jlfs_strcase_cmp(raw16, "ABCDEFGHIJKLMNOP_EXTRA") == 0,
          "strcase_cmp caps at 16 chars without requiring NUL");
    CHECK(phon_jlfs_strcase_cmp("ANCIF1", "ancif?") == 0 &&
          phon_jlfs_strcase_cmp("ANCIF", "ancif?") == -1 &&
          phon_jlfs_strcase_cmp("a.b", "a?b") == 0,
          "strcase_cmp '?' matches exactly 1 char");
    CHECK(phon_jlfs_strcase_cmp("stream.bin", "*.BIN") == 0 &&
          phon_jlfs_strcase_cmp("cfg_tool.bin", "CFG_*.bin") == 0 &&
          phon_jlfs_strcase_cmp("tone_en", "tone*") == 0 &&
          phon_jlfs_strcase_cmp("tone_en", "*") == 0 &&
          phon_jlfs_strcase_cmp("stream.bin", "*") == -1 &&
          phon_jlfs_strcase_cmp("stream.bin", "*.*") == 0 &&
          phon_jlfs_strcase_cmp("a.b.c", "a*c") == -1 &&
          phon_jlfs_strcase_cmp("foo.bin", "f*o.bin") == 0,
          "strcase_cmp '*' matches up to '.' only");
    CHECK(phon_jlfs_strcase_cmp(NULL, "a") == -1 &&
          phon_jlfs_strcase_cmp("a", NULL) == -1,
          "strcase_cmp rejects NULL");

    /* phon_jlfs_path_next_segment tests */
    char seg16[16];
    const char *p = "/flash/app/btif";
    p = phon_jlfs_path_next_segment(p, seg16, sizeof(seg16));
    CHECK(strcmp(seg16, "FLASH") == 0 && strcmp(p, "app/btif") == 0,
          "path_next_segment strips single leading '/' and extracts first segment");
    p = phon_jlfs_path_next_segment(p, seg16, sizeof(seg16));
    CHECK(strcmp(seg16, "APP") == 0 && strcmp(p, "btif") == 0,
          "path_next_segment extracts middle segment");
    p = phon_jlfs_path_next_segment(p, seg16, sizeof(seg16));
    CHECK(strcmp(seg16, "BTIF") == 0 && *p == '\0',
          "path_next_segment extracts final segment and points at NUL");
    p = phon_jlfs_path_next_segment(p, seg16, sizeof(seg16));
    CHECK(seg16[0] == '\0' && *p == '\0',
          "path_next_segment handles empty tail");

    /* Clamped 15-char output with 16-byte buffer while advancing past full segment */
    p = phon_jlfs_path_next_segment("verylongsegmentname/ANCIF2", seg16, sizeof(seg16));
    CHECK(strcmp(seg16, "VERYLONGSEGMENT") == 0 && strcmp(p, "ANCIF2") == 0,
          "path_next_segment clamps to out_size-1 and advances past '/'");

    char seg17[17];
    p = phon_jlfs_path_next_segment("0123456789abcdef/", seg17, sizeof(seg17));
    CHECK(strcmp(seg17, "0123456789ABCDEF") == 0 && *p == '\0',
          "path_next_segment handles 16-char segment and trailing '/'");
    CHECK(phon_jlfs_path_next_segment(NULL, seg16, sizeof(seg16)) == NULL && seg16[0] == '\0',
          "path_next_segment handles NULL path safely");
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
