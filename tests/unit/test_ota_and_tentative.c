/*
 * Unit Tests: Dual-Bank NOR OTA, NIST P-256 ECDSA, Tentative Boot & Crash Store
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/bsp/board_pins.h"
#include "phon/hal/flash.h"
#include "phon/services/crash_store.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/usb_console.h"
#include "phon/sim/sim_harness.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
            exit(1);                                                          \
        }                                                                     \
    } while (0)

#define TEST_FW_SIZE 9000u

/* Public test vector only; real devices must configure their own release key. */
static const uint8_t k_test_public_key[64] = {
    0x60u, 0xFEu, 0xD4u, 0xBAu, 0x25u, 0x5Au, 0x9Du, 0x31u,
    0xC9u, 0x61u, 0xEBu, 0x74u, 0xC6u, 0x35u, 0x6Du, 0x68u,
    0xC0u, 0x49u, 0xB8u, 0x92u, 0x3Bu, 0x61u, 0xFAu, 0x6Cu,
    0xE6u, 0x69u, 0x62u, 0x2Eu, 0x60u, 0xF2u, 0x9Fu, 0xB6u,
    0x79u, 0x03u, 0xFEu, 0x10u, 0x08u, 0xB8u, 0xBCu, 0x99u,
    0xA4u, 0x1Au, 0xE9u, 0xE9u, 0x56u, 0x28u, 0xBCu, 0x64u,
    0xF2u, 0xF1u, 0xB2u, 0x0Cu, 0x2Du, 0x7Eu, 0x9Fu, 0x51u,
    0x77u, 0xA3u, 0xC2u, 0x94u, 0xD4u, 0x46u, 0x22u, 0x99u
};

static const uint8_t k_test_fw_sha256[32] = {
    0x34u, 0x65u, 0xFDu, 0x5Bu, 0x7Fu, 0xFAu, 0x07u, 0x63u,
    0x2Fu, 0x2Du, 0x8Fu, 0xCCu, 0x52u, 0x84u, 0x12u, 0xF9u,
    0xEFu, 0xDBu, 0xFCu, 0xDDu, 0xA0u, 0x3Cu, 0xD7u, 0xC1u,
    0xEBu, 0x4Bu, 0x58u, 0x46u, 0x38u, 0x61u, 0x90u, 0x90u
};

static const uint8_t k_test_fw_ecdsa_sig[64] = {
    0xEFu, 0xD4u, 0x8Bu, 0x2Au, 0xACu, 0xB6u, 0xA8u, 0xFDu,
    0x11u, 0x40u, 0xDDu, 0x9Cu, 0xD4u, 0x5Eu, 0x81u, 0xD6u,
    0x9Du, 0x2Cu, 0x87u, 0x7Bu, 0x56u, 0xAAu, 0xF9u, 0x91u,
    0xC3u, 0x4Du, 0x0Eu, 0xA8u, 0x4Eu, 0xAFu, 0x37u, 0x16u,
    0x5Bu, 0x3Cu, 0x97u, 0x9Bu, 0x0Bu, 0x3Fu, 0xDBu, 0x66u,
    0x56u, 0xEFu, 0xA0u, 0xCFu, 0x09u, 0xB5u, 0xFCu, 0x15u,
    0x2Cu, 0x5Bu, 0x37u, 0x20u, 0x51u, 0x6Bu, 0xB6u, 0x25u,
    0x11u, 0x1Bu, 0x0Du, 0x81u, 0xC0u, 0x4Du, 0x61u, 0xB4u
};

static void fill_fw(uint8_t *buf, size_t len)
{
    for (size_t i = 0u; i < len; i++) {
        buf[i] = (uint8_t)((i * 131u + 0x5Au) & 0xFFu);
    }
}

static void test_signed_dualbank_ota_and_readback_guard(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(7u);
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK1_BASE, "Bank 1 active");
    CHECK(phon_ota_get_passive_bank_base() == PHON_FLASH_BANK2_BASE, "Bank 2 passive");
    CHECK(PHON_FLASH_BANK_MAX_PAYLOAD == 0x000F7000u, "Bank max payload == 0x0F7000 (988 KB)");
    CHECK(PHON_FLASH_TENTATIVE_META_ADDR == 0x001F3000u, "Tentative boot guard @ 0x1F3000");
    CHECK(PHON_FLASH_CRASH_SECTOR_ADDR == 0x001F4000u, "Crash sector @ 0x1F4000");
    CHECK(PHON_FLASH_VM_ADDR == 0x001F5000u, "Protected VM partition @ 0x1F5000");

    /* Seed synthetic VM syscfg data at 0x1F5000 and verify HAL blocks erase/write >= 0x1F5000 */
    uint8_t *raw_vm = phon_sim_flash_raw_ptr();
    memset(&raw_vm[PHON_FLASH_VM_ADDR], 0x5Au, 64u);
    CHECK(phon_hal_flash_erase_4k(PHON_FLASH_VM_ADDR) != PHON_OK, "VM sector 0x1F5000 erase blocked");
    uint8_t zero_byte = 0x00u;
    CHECK(phon_hal_flash_write(PHON_FLASH_VM_ADDR, &zero_byte, 1u) != PHON_OK,
          "VM sector 0x1F5000 write blocked");

    static uint8_t fw[TEST_FW_SIZE];
    fill_fw(fw, sizeof(fw));
    uint8_t sha[32];
    phon_sha256_compute(fw, sizeof(fw), sha);
    CHECK(memcmp(sha, k_test_fw_sha256, 32u) == 0, "SHA-256 matches vector");
    uint16_t crc = phon_crc16_xmodem(fw, sizeof(fw));

    CHECK(phon_ota_is_signature_required(), "signed OTA required by default");
    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, NULL) == PHON_ERR_SIG,
          "unsigned OTA rejected by default");
    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, k_test_fw_ecdsa_sig) == PHON_ERR_SIG,
          "signed OTA rejected before a key is configured");
    const uint8_t empty_key[64] = {0};
    phon_ota_set_public_key(empty_key);
    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, k_test_fw_ecdsa_sig) == PHON_ERR_SIG,
          "all-zero key cannot authorize a signed OTA");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == 0u,
          "missing signature or configured key cannot erase passive bank");
    phon_ota_set_public_key(k_test_public_key);

    /* Oversized payload (> 0x0F7000) rejected before touching passive bank */
    CHECK(phon_ota_begin(PHON_FLASH_BANK_MAX_PAYLOAD + 1u, crc, sha, k_test_fw_ecdsa_sig) == PHON_ERR_ARG,
          "Oversized OTA payload (> 0x0F7000) rejected");

    /* Forged 1-bit-flipped ECDSA P-256 signature rejected BEFORE erase */
    uint8_t bad_sig[64];
    memcpy(bad_sig, k_test_fw_ecdsa_sig, 64u);
    bad_sig[12] ^= 0x01u;
    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, bad_sig) == PHON_ERR_SIG,
          "Forged signature rejected");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == 0u,
          "Passive bank untouched on bad signature");

    /* TOCTOU physical NOR readback bit-flip caught before h1000 commit */
    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, k_test_fw_ecdsa_sig) == PHON_OK, "OTA begin");
    for (uint32_t off = 0u; off < TEST_FW_SIZE; off += 500u) {
        uint32_t take = (TEST_FW_SIZE - off > 500u) ? 500u : (TEST_FW_SIZE - off);
        CHECK(phon_ota_write_chunk(off, &fw[off], take) == PHON_OK, "OTA chunk write");
    }
    uint8_t *nor = phon_sim_flash_raw_ptr();
    nor[PHON_FLASH_BANK2_PAYLOAD_ADDR + 123u] &= 0xFEu;
    if (nor[PHON_FLASH_BANK2_PAYLOAD_ADDR + 123u] == fw[123u]) {
        nor[PHON_FLASH_BANK2_PAYLOAD_ADDR + 124u] = 0x00u;
    }
    CHECK(phon_ota_finalize_and_arm_tentative() == PHON_ERR_CRC,
          "Readback corruption rejected before h1000 commit");
    CHECK(!phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Bank 2 h1000 remained uncommitted after readback error");

    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, k_test_fw_ecdsa_sig) == PHON_OK, "Retry OTA begin");
    CHECK(phon_ota_write_chunk(0u, fw, sizeof(fw)) == PHON_OK, "Retry OTA write");
    nor[PHON_FLASH_BANK1_PAYLOAD_ADDR] ^= 1u;
    CHECK(phon_ota_finalize_and_arm_tentative() == PHON_ERR_CRC,
          "Corrupt running bank cannot serve as a rollback fallback");
    CHECK(!phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL) &&
          phon_sim_flash_get_erase_count(PHON_FLASH_TENTATIVE_META_ADDR) == 0u,
          "Commit did not start after running-bank CRC failure");
    nor[PHON_FLASH_BANK1_PAYLOAD_ADDR] ^= 1u;

    /* Clean signed OTA -> Bank 2 commit (seq = 8) */
    CHECK(phon_ota_begin(TEST_FW_SIZE, crc, sha, k_test_fw_ecdsa_sig) == PHON_OK, "Clean OTA begin");
    for (uint32_t off = 0u; off < TEST_FW_SIZE; off += 400u) {
        uint32_t take = (TEST_FW_SIZE - off > 400u) ? 400u : (TEST_FW_SIZE - off);
        CHECK(phon_ota_write_chunk(off, &fw[off], take) == PHON_OK, "Clean OTA write");
    }
    CHECK(phon_ota_finalize_and_arm_tentative() == PHON_OK, "OTA finalize");

    phon_h1000_hdr_t b2;
    CHECK(phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, &b2), "Bank 2 h1000 valid");
    CHECK(b2.seq == 8u && b2.el == TEST_FW_SIZE, "Bank 2 seq=8");
    /* Oracle generated by pack_phon_fw.py jl_sector_crypt() and crc16_xmodem().
     * 9000 bytes crosses flash sectors and ends with an 8-byte cipher block. */
    CHECK(b2.ed == 0x5B70u, "h1000.ed is the decrypted payload CRC, including partial block");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_BANK1_BASE) == 0u, "Active Bank 1 never erased");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_TENTATIVE_META_ADDR) == 1u,
          "Tentative boot guard erased/armed at 0x1F3000");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_VM_ADDR) == 0u &&
          raw_vm[PHON_FLASH_VM_ADDR] == 0x5Au && raw_vm[PHON_FLASH_VM_ADDR + 63u] == 0x5Au,
          "VM partition at 0x1F5000 untouched by OTA & tentative boot");
}

static void test_tentative_boot_and_xip_safe_rollback(void)
{
    /* Verify 0x00*32 jl_crypt(0xFFFF) algebraic proof: eh=0xDFFF != 0xAC87 */
    uint8_t zeros[32] = {0}, dec[32];
    phon_jl_crypt(dec, zeros, 32u, PHON_H1000_JL_CRYPT_KEY);
    uint16_t eh = (uint16_t)((uint16_t)dec[0] | ((uint16_t)dec[1] << 8));
    CHECK(eh == PHON_H1000_ZEROED_DEC_EH, "0x00*32 decrypts to eh=0xDFFF");
    CHECK(phon_crc16_xmodem(&dec[2], 30u) == PHON_H1000_ZEROED_EXPECTED_CRC,
          "Expected CRC over dec[2..31] == 0xAC87");

    /* Simulate UBoot selecting newly flashed Bank 2 (from previous test) */
    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE, "UBoot chose Bank 2");
    CHECK(phon_tentative_is_pending(), "Tentative guard pending on Bank 2");
    const uint32_t fallback_erases = phon_sim_flash_get_erase_count(PHON_FLASH_BANK1_BASE);
    CHECK(phon_ota_reserve_rollback() == PHON_OK, "Rollback reserves both bank roles");
    CHECK(phon_ota_begin(TEST_FW_SIZE, 0u, k_test_fw_sha256, k_test_fw_ecdsa_sig) == PHON_ERR_BUSY,
          "Concurrent preparation cannot erase the reserved fallback");
    CHECK(phon_ota_finalize_start() == PHON_ERR_BUSY, "Concurrent commit cannot replace the fallback");
    phon_ota_release_bank();
    CHECK(phon_ota_begin(TEST_FW_SIZE, 0u, k_test_fw_sha256, k_test_fw_ecdsa_sig) == PHON_ERR_STATE &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK1_BASE) == fallback_erases,
          "An unconfirmed boot cannot prepare a new OTA over its fallback");

    /* First boot transitions 0xFF -> 0xFE; timeout at 15000 ms triggers XIP-safe rollback! */
    uint32_t b2_erases_before = phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE);
    uint8_t *nor = phon_sim_flash_raw_ptr();
    const uint32_t state_addr = PHON_FLASH_TENTATIVE_META_ADDR +
                                (uint32_t)offsetof(phon_tentative_meta_t, state_bits);
    phon_sim_flash_ignore_next_write(state_addr);
    CHECK(phon_tentative_early_boot_guard() == PHON_ERR_IO &&
          nor[state_addr] == PHON_TENTATIVE_STATE_ARMED,
          "Ignored BOOTING write is detected by readback");
    CHECK(phon_tentative_early_boot_guard() == PHON_OK &&
          nor[state_addr] == PHON_TENTATIVE_STATE_BOOTING, "First tentative boot 0xFF -> 0xFE");
    phon_sim_flash_ignore_next_write(state_addr);
    CHECK(phon_tentative_confirm_running_bank() == PHON_ERR_IO &&
          nor[state_addr] == PHON_TENTATIVE_STATE_BOOTING && phon_tentative_is_pending(),
          "Ignored confirmation is not reported as durable");
    CHECK(phon_tentative_check_timeout(14999u) == PHON_OK, "14.999s still within window");
    phon_sim_set_uptime_ms(15000u);
    CHECK(phon_tentative_confirm_running_bank() == PHON_ERR_STATE && phon_tentative_is_pending(),
          "Late readiness cannot confirm the bank before the app processes the timeout");
    uint8_t old_header[PHON_FLASH_BANK_HDR_SIZE];
    memcpy(old_header, &nor[PHON_FLASH_BANK2_BASE], sizeof(old_header));
    const uint32_t reboot_before = phon_sim_get_reboot_count();
    phon_sim_flash_ignore_next_write(PHON_FLASH_BANK2_BASE);
    CHECK(phon_tentative_check_timeout(15000u) == PHON_ERR_IO &&
          phon_sim_get_reboot_count() == reboot_before &&
          nor[state_addr] == PHON_TENTATIVE_STATE_BOOTING && phon_tentative_is_pending() &&
          memcmp(old_header, &nor[PHON_FLASH_BANK2_BASE], sizeof(old_header)) == 0 &&
          phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Ignored rollback write preserves valid header and never marks success or reboots");
    CHECK(phon_tentative_check_timeout(15999u) == PHON_OK &&
          phon_sim_get_reboot_count() == reboot_before,
          "Failed rollback waits for the one-second retry");
    CHECK(phon_tentative_check_timeout(16000u) == PHON_OK &&
          phon_sim_get_reboot_count() == reboot_before + 1u &&
          nor[state_addr] == PHON_TENTATIVE_STATE_ROLLED_BACK &&
          memcmp(zeros, &nor[PHON_FLASH_BANK2_BASE], sizeof(zeros)) == 0,
          "Retry durably zeroes the active header before reboot");
    CHECK(phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == b2_erases_before,
          "XIP-safe rollback performed ZERO 4K sector erases on active Bank 2");

    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK1_BASE,
          "UBoot fell back cleanly to Bank 1 after 0x00*32 rollback");
    CHECK(phon_ota_force_rollback() == PHON_ERR_STATE,
          "Refuses rollback when opposite bank has no valid fallback");
}

static void test_plaintext_crc_one_byte_tail(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    static uint8_t ciphertext[4097];
    fill_fw(ciphertext, sizeof(ciphertext));
    uint8_t sha[32];
    phon_sha256_compute(ciphertext, sizeof(ciphertext), sha);
    phon_ota_set_require_signature(false); /* Simulator transport test only. */
    CHECK(phon_ota_begin(sizeof(ciphertext), phon_crc16_xmodem(ciphertext, sizeof(ciphertext)),
                        sha, NULL) == PHON_OK, "begin odd-sized test image");
    for (uint32_t off = 0u; off < sizeof(ciphertext); off += 333u) {
        const uint32_t remain = (uint32_t)sizeof(ciphertext) - off;
        CHECK(phon_ota_write_chunk(off, &ciphertext[off], remain > 333u ? 333u : remain) == PHON_OK,
              "write odd-sized test image");
    }
    CHECK(phon_ota_finalize_and_arm_tentative() == PHON_OK, "finalize odd-sized test image");
    phon_h1000_hdr_t hdr;
    CHECK(phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, &hdr) && hdr.ed == 0x7853u,
          "h1000.ed matches independent packer CRC across 4 KiB and one-byte tail");
    phon_ota_set_require_signature(true);
}

static void test_interrupted_legacy_rollback_retries(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(3u);
    uint8_t image[512], sha[32];
    fill_fw(image, sizeof(image));
    phon_sha256_compute(image, sizeof(image), sha);
    phon_ota_set_require_signature(false);
    CHECK(phon_ota_begin(sizeof(image), phon_crc16_xmodem(image, sizeof(image)), sha, NULL) == PHON_OK &&
          phon_ota_write_chunk(0u, image, sizeof(image)) == PHON_OK &&
          phon_ota_finalize_and_arm_tentative() == PHON_OK,
          "Prepare a valid second bank for interrupted rollback");
    phon_ota_set_require_signature(true);
    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE, "New bank selected");

    uint8_t *nor = phon_sim_flash_raw_ptr();
    const uint32_t state_addr = PHON_FLASH_TENTATIVE_META_ADDR +
                                (uint32_t)offsetof(phon_tentative_meta_t, state_bits);
    nor[state_addr] &= PHON_TENTATIVE_STATE_ROLLED_BACK;
    CHECK(phon_tentative_is_pending(), "Legacy rolled-back state remains pending on selected target");
    const uint32_t reboot_before = phon_sim_get_reboot_count();
    phon_sim_flash_ignore_next_write(PHON_FLASH_BANK2_BASE);
    CHECK(phon_tentative_early_boot_guard() == PHON_ERR_IO &&
          phon_tentative_is_pending() && phon_sim_get_reboot_count() == reboot_before &&
          phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Interrupted legacy rollback remains pending when header write is ignored");
    CHECK(phon_tentative_early_boot_guard() == PHON_OK &&
          phon_sim_get_reboot_count() == reboot_before + 1u &&
          !phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Next boot retries and invalidates the legacy target");
    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK1_BASE && !phon_tentative_is_pending(),
          "Legacy recovery selects the valid fallback bank");
}

static void test_crash_store_ring(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    (void)phon_usb_console_init();
    phon_log("boot ok -> fault_test");

    uint32_t regs[16] = {0};
    for (uint32_t i = 0u; i < 34u; i++) {
        regs[0] = 0x1000u + i;
        phon_sim_advance_ms(10u);
        CHECK(phon_crash_record_save(regs, 0x04001234u + i, 0x04005678u, 0x70u) == PHON_OK,
              "Crash slot write");
    }

    phon_crash_record_t last;
    CHECK(phon_crash_read_last((uint8_t *)&last, sizeof(last)) == 128, "Read 128B crash record");
    CHECK(last.magic == PHON_CRASH_MAGIC && last.regs[0] == 0x1000u + 33u,
          "Wrap-around preserved latest slot 33");
    CHECK(strstr(last.last_log, "fault_test") != NULL, "Crash captured log tail");

    phon_crash_clear();
    CHECK(phon_crash_read_last((uint8_t *)&last, sizeof(last)) == 0, "Crash sector cleared");
}

static void test_staged_ota_drain_and_vm_write_block(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(2u);
    phon_ota_set_require_signature(false);

    static uint8_t img[9000];
    fill_fw(img, sizeof(img));
    uint8_t sha[32];
    phon_sha256_compute(img, sizeof(img), sha);
    CHECK(phon_ota_begin(sizeof(img), phon_crc16_xmodem(img, sizeof(img)), sha, NULL) == PHON_OK,
          "Begin OTA for staged drain test");
    phon_ota_set_staged_writes(true);

    const uint8_t *nor = phon_sim_flash_raw_ptr();
    CHECK(phon_ota_write_chunk(0u, img, 8192u) == PHON_OK, "Stage 8KB fill");
    CHECK(nor[PHON_FLASH_BANK2_BASE + PHON_FLASH_BANK_HDR_SIZE] == 0xFFu,
          "Staged write stays in RAM until poll");
    CHECK(phon_ota_write_chunk(8192u, &img[8192], 808u) == PHON_ERR_BUSY,
          "Full staging ring returns BUSY");

    CHECK(phon_ota_data_poll() == PHON_OK, "First app_core poll drains 2KB");
    CHECK(memcmp(&nor[PHON_FLASH_BANK2_BASE + PHON_FLASH_BANK_HDR_SIZE], img, 2048u) == 0,
          "First 2KB written to passive NOR");
    CHECK(phon_ota_write_chunk(8192u, &img[8192], 808u) == PHON_OK,
          "Remaining 808B accepted after 2KB drained");

    uint8_t vm_guard_probe[16] = {0xAAu};
    CHECK(phon_hal_flash_write(PHON_FLASH_VM_ADDR, vm_guard_probe, sizeof(vm_guard_probe)) != PHON_OK &&
          phon_hal_flash_erase_4k(PHON_FLASH_VM_ADDR) != PHON_OK &&
          phon_hal_flash_write(0x1FF000u, vm_guard_probe, sizeof(vm_guard_probe)) != PHON_OK,
          "[0x1F5000..0x200000) VM/BTIF write-block preserved");
    CHECK(phon_ota_finalize_and_arm_tentative() == PHON_OK,
          "Staged finalize flushes tail and arms tentative");
    phon_ota_set_require_signature(true);
}

static void test_bank_status_and_stale_tentative_switch(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(10u);

    uint8_t active = 0u;
    bool b1_ok = false, b2_ok = false;
    uint16_t b1_seq = 0u, b2_seq = 0u;
    phon_ota_get_bank_status(&active, &b1_ok, &b2_ok, &b1_seq, &b2_seq);
    CHECK(active == 1u && b1_ok && !b2_ok && b1_seq == 10u && b2_seq == 0u,
          "Initial bank status shows Bank 1 active seq=10, Bank 2 invalid");

    /* Stage valid Bank 2 image (seq=11) */
    static uint8_t img[4096];
    fill_fw(img, sizeof(img));
    uint8_t sha[32];
    phon_sha256_compute(img, sizeof(img), sha);
    phon_ota_set_require_signature(false);
    CHECK(phon_ota_begin(sizeof(img), phon_crc16_xmodem(img, sizeof(img)), sha, NULL) == PHON_OK &&
          phon_ota_write_chunk(0u, img, sizeof(img)) == PHON_OK &&
          phon_ota_finalize_and_arm_tentative() == PHON_OK,
          "Stage Bank 2 image");
    phon_ota_set_require_signature(true);

    /* Simulate stale ROLLED_BACK tentative state for Bank 2 while active is still Bank 1 */
    uint8_t *nor = phon_sim_flash_raw_ptr();
    const uint32_t state_addr = PHON_FLASH_TENTATIVE_META_ADDR +
                                (uint32_t)offsetof(phon_tentative_meta_t, state_bits);
    nor[state_addr] &= PHON_TENTATIVE_STATE_ROLLED_BACK;

    CHECK(phon_ota_switch_to_bank(2u) == PHON_OK, "Switch to Bank 2 promotes seq and clears stale meta");
    CHECK(nor[state_addr] == PHON_TENTATIVE_STATE_CONFIRMED,
          "Stale tentative metadata pointing to Bank 2 marked CONFIRMED");
    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE, "UBoot selects Bank 2");
    CHECK(phon_tentative_early_boot_guard() == PHON_OK &&
          phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE,
          "Early boot guard does not falsely roll back switched Bank 2");

    phon_ota_get_bank_status(&active, &b1_ok, &b2_ok, &b1_seq, &b2_seq);
    CHECK(active == 2u && b1_ok && b2_ok && b1_seq == 10u && b2_seq == 11u,
          "Both banks valid with Bank 2 active seq=11");
}

int main(void)
{
    test_signed_dualbank_ota_and_readback_guard();
    test_tentative_boot_and_xip_safe_rollback();
    test_plaintext_crc_one_byte_tail();
    test_interrupted_legacy_rollback_retries();
    test_crash_store_ring();
    test_staged_ota_drain_and_vm_write_block();
    test_bank_status_and_stale_tentative_switch();
    printf("PASS: test_ota_and_tentative\n");
    return 0;
}
