/*
 * Native Host Verification Suite for Haylou S40 Boot Rescue, Hardware BSP,
 * USB-C Composite Console, Persistent Crash Diagnostics (0x1F4000), and
 * Deblobbed Dual-Bank NOR Flash OTA Engine (0x1F5000 Tentative Boot Guard).
 *
 * Compile & run:
 *   clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *         -DS40_HOST_TEST=1 -Is40-firmware/include \
 *         s40-firmware/src/boot_and_bsp/app_main.c \
 *         s40-firmware/src/boot_and_bsp/s40_bsp.c \
 *         s40-firmware/src/boot_and_bsp/s40_usb_console.c \
 *         s40-firmware/src/boot_and_bsp/s40_dualbank_ota.c \
 *         s40-firmware/tests/test_ota_rescue.c -o test_ota_rescue
 */

#include "s40/s40_board.h"
#include "s40/s40_config.h"
#include "s40/s40_ota_rescue.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern void app_main(void);
extern const int config_asser;

static int g_checks_run = 0;

#define S40_TEST_ASSERT(cond, msg)                                              \
    do {                                                                        \
        g_checks_run++;                                                         \
        if (!(cond)) {                                                          \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));   \
            exit(1);                                                            \
        }                                                                       \
    } while (0)

/* Deterministic 9,000-byte (> 2 x 4 KB sectors) synthetic firmware payload */
#define TEST_FW_SIZE 9000u

static void fill_test_firmware(uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)((i * 131u + 0x5Au) & 0xFFu);
    }
}

/* Pre-verified NIST P-256 (secp256r1) signature over SHA-256(TEST_FW_9000) */
static const uint8_t k_test_fw_sha256[32] = {
    0x34u, 0x65u, 0xFDu, 0x5Bu, 0x7Fu, 0xFAu, 0x07u, 0x63u,
    0x2Fu, 0x2Du, 0x8Fu, 0xCCu, 0x52u, 0x84u, 0x12u, 0xF9u,
    0xEFu, 0xDBu, 0xFCu, 0xDDu, 0xA0u, 0x3Cu, 0xD7u, 0xC1u,
    0xEBu, 0x4Bu, 0x58u, 0x46u, 0x38u, 0x61u, 0x90u, 0x90u
};

static const uint8_t k_test_fw_ecdsa_sig[64] = {
    /* R */
    0xEFu, 0xD4u, 0x8Bu, 0x2Au, 0xACu, 0xB6u, 0xA8u, 0xFDu,
    0x11u, 0x40u, 0xDDu, 0x9Cu, 0xD4u, 0x5Eu, 0x81u, 0xD6u,
    0x9Du, 0x2Cu, 0x87u, 0x7Bu, 0x56u, 0xAAu, 0xF9u, 0x91u,
    0xC3u, 0x4Du, 0x0Eu, 0xA8u, 0x4Eu, 0xAFu, 0x37u, 0x16u,
    /* S */
    0x5Bu, 0x3Cu, 0x97u, 0x9Bu, 0x0Bu, 0x3Fu, 0xDBu, 0x66u,
    0x56u, 0xEFu, 0xA0u, 0xCFu, 0x09u, 0xB5u, 0xFCu, 0x15u,
    0x2Cu, 0x5Bu, 0x37u, 0x20u, 0x51u, 0x6Bu, 0xB6u, 0x25u,
    0x11u, 0x1Bu, 0x0Du, 0x81u, 0xC0u, 0x4Du, 0x61u, 0xB4u
};

/* ==========================================================================
 * Test 1: S40 Hardware BSP Electrical Safety Invariants & Pin Tables
 * ========================================================================== */
static void test_bsp_electrical_invariants(void)
{
    s40_host_flash_reset(5u);
    s40_host_set_mock_inputs(S40_ADKEY_MAX_ADC, S40_KEY_NONE, false);

    s40_early_boot_check();
    S40_TEST_ASSERT((s40_host_get_p11_wdt_con() & S40_P11_WDT_IRQ_MODE_BIT) == 0u,
                    "P11_WDT->CON bit 6 (0x40) must be cleared for non-maskable HW reset");
    S40_TEST_ASSERT(config_asser == 0, "config_asser must be 0");

    S40_TEST_ASSERT(s40_bsp_init() == S40_OK, "s40_bsp_init must succeed");
    S40_TEST_ASSERT(S40_CHARGER_MAX_MA == 20u && S40_CHARGER_FULL_V_ENUM == 8u,
                    "Charger must stay capped at 20 mA / 4.20V");
    S40_TEST_ASSERT(ANC_DUT_MIC_CMP_GAIN_ENABLE == 0,
                    "ANC_DUT_MIC_CMP_GAIN_ENABLE must be 0 to avoid VM ID 8 collision");

    /* PC03 hold HIGH, PC01 IMU VDD HIGH, PC07 RF bond never driven */
    S40_TEST_ASSERT(s40_host_get_pin_level(S40_PIN_POWER_HOLD) == true,
                    "PC03 power hold must be latched HIGH");
    S40_TEST_ASSERT(s40_host_get_pin_level(S40_PIN_IMU_VDD_EN) == true,
                    "PC01 IMU VDD must be latched HIGH");
    S40_TEST_ASSERT(s40_host_get_pin_level(S40_PIN_RF_CURRENT_BOND) == false,
                    "PC07 RF current-balance bond must never be driven externally");

    /* Capless differential DAC verification */
    const s40_dac_hw_cfg_t *dac = s40_board_get_dac_cfg();
    S40_TEST_ASSERT(dac->output_mode == 0x08u && dac->vcm_cap_en == 0u,
                    "DAC must be capless differential L+R (0x08, vcm_cap_en=0)");
    S40_TEST_ASSERT(dac->l_ana_gain == 3u && dac->r_ana_gain == 3u &&
                    dac->pa_isel0 == 4u && dac->pa_isel1 == 6u && dac->dcc_level == 14u,
                    "DAC analog gain / bias / DCC constants mismatch");

    /* 5 differential mics verification */
    uint32_t mic_cnt = 0u;
    const s40_mic_hw_cfg_t *mics = s40_board_get_mic_cfg(&mic_cnt);
    S40_TEST_ASSERT(mic_cnt == 5u, "Must expose all 5 differential mics");
    S40_TEST_ASSERT(mics[0].pin_pos == S40_IO_PORTA(5) && mics[0].pin_neg == S40_IO_PORTA(6) &&
                    mics[0].bias_pin == S40_IO_PORTD(9), "ADC0 ANCL_FF pinout mismatch");
    S40_TEST_ASSERT(mics[1].pin_pos == S40_IO_PORTA(3) && mics[1].pin_neg == S40_IO_PORTA(4),
                    "ADC1 ANCR_FF pinout mismatch");
    S40_TEST_ASSERT(mics[2].pin_pos == S40_IO_PORTD(7) && mics[2].pin_neg == S40_IO_PORTD(8) &&
                    mics[2].bias_pin == S40_IO_PORTD(2), "ADC2 Talk mic + PD02 bias mismatch");
    S40_TEST_ASSERT(mics[3].pin_pos == S40_IO_PORTA(1) && mics[3].pin_neg == S40_IO_PORTA(2),
                    "ADC3 ANCL_FB pinout mismatch");
    S40_TEST_ASSERT(mics[4].pin_pos == S40_IO_PORTD(3) && mics[4].pin_neg == S40_IO_PORTD(4),
                    "ADC4 ANCR_FB pinout mismatch");

    /* PB01 4-key resistor ladder + [ANC]+[Vol-] parallel chord ADC decode */
    S40_TEST_ASSERT(s40_board_decode_adkey_adc(0u)   == S40_KEY_POWER_PLAY, "0 Ohm -> Power");
    S40_TEST_ASSERT(s40_board_decode_adkey_adc(236u) == S40_KEY_ANC,        "3.0k -> ANC");
    S40_TEST_ASSERT(s40_board_decode_adkey_adc(391u) == S40_KEY_VOL_UP,     "6.2k -> Vol+");
    S40_TEST_ASSERT(s40_board_decode_adkey_adc(487u) == S40_KEY_VOL_DOWN,   "9.1k -> Vol-");
    S40_TEST_ASSERT(s40_board_decode_adkey_adc(188u) == S40_CHORD_ANC_PLUS_VOLDOWN,
                    "2.256k parallel (3.0k || 9.1k) -> [ANC]+[Vol-] rescue chord");
}

/* ==========================================================================
 * Test 2: Dual-Bank Streaming (+32 Offset), Signed P-256 & h1000 Generation
 * ========================================================================== */
static void test_dualbank_h1000_and_ecdsa_ota(void)
{
    s40_host_flash_reset(7u);
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE,
                    "Active bank must start at Bank 1 (0x001000)");
    S40_TEST_ASSERT(s40_ota_get_passive_bank_base() == S40_FLASH_BANK2_BASE,
                    "Passive bank must target Bank 2 (0x0FB000)");

    uint8_t fw[TEST_FW_SIZE];
    fill_test_firmware(fw, sizeof(fw));

    uint8_t calc_sha[32];
    s40_sha256_compute(fw, sizeof(fw), calc_sha);
    S40_TEST_ASSERT(memcmp(calc_sha, k_test_fw_sha256, 32u) == 0,
                    "Streaming SHA-256 must match reference digest");
    uint16_t fw_crc16 = s40_crc16_xmodem(fw, sizeof(fw));

    /* 1. Forged 1-bit-flipped ECDSA P-256 signature must be rejected upfront */
    uint8_t bad_sig[64];
    memcpy(bad_sig, k_test_fw_ecdsa_sig, 64u);
    bad_sig[17] ^= 0x01u;
    S40_TEST_ASSERT(s40_ota_begin(TEST_FW_SIZE, fw_crc16, calc_sha, bad_sig) ==
                        S40_ERR_SIGNATURE_INVALID,
                    "Corrupted ECDSA P-256 signature must be rejected before erase");
    S40_TEST_ASSERT(s40_host_get_erase_count(S40_FLASH_BANK2_BASE) == 0u,
                    "Rejected signature must not erase passive bank");

    /* 2. Valid ECDSA P-256 signed OTA across 3 x 4 KB NOR sectors */
    S40_TEST_ASSERT(s40_ota_begin(TEST_FW_SIZE, fw_crc16, calc_sha, k_test_fw_ecdsa_sig) == S40_OK,
                    "s40_ota_begin with valid NIST P-256 signature must succeed");

    uint32_t off = 0u;
    while (off < TEST_FW_SIZE) {
        uint32_t chunk = ((TEST_FW_SIZE - off) > 496u) ? 496u : (TEST_FW_SIZE - off);
        S40_TEST_ASSERT(s40_ota_write_chunk(off, &fw[off], chunk) == S40_OK,
                        "s40_ota_write_chunk must succeed");
        off += chunk;
    }

    /* Before finalize, passive h1000 at 0x0FB000 must still be erased (unbootable) */
    S40_TEST_ASSERT(s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL) == false,
                    "Passive bank h1000 must remain unbootable before finalize");

    /* Verify payload landed at passive_bank + 0x20 (+32 offset past h1000) */
    S40_TEST_ASSERT(memcmp(s40_host_flash_ptr() + S40_FLASH_BANK2_PAYLOAD_ADDR,
                           fw, TEST_FW_SIZE) == 0,
                    "Firmware payload must be written at passive_bank + 0x20");

    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_OK,
                    "s40_ota_finalize_and_arm_tentative must pass readback & commit h1000");

    /* Verify decrypted h1000 descriptor fields */
    s40_h1000_hdr_t b2_hdr;
    S40_TEST_ASSERT(s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, &b2_hdr) == true,
                    "Committed Bank 2 h1000 must validate cleanly");
    S40_TEST_ASSERT(b2_hdr.seq  == 8u,           "Bank 2 seq must equal active_seq (7) + 1 = 8");
    S40_TEST_ASSERT(b2_hdr.el   == TEST_FW_SIZE, "Bank 2 el must match image_size");
    S40_TEST_ASSERT(b2_hdr.ecrc == fw_crc16,     "Bank 2 ecrc must match payload CRC16");
    const uint8_t *hb = (const uint8_t *)&b2_hdr;
    S40_TEST_ASSERT(b2_hdr.ed == s40_crc16_xmodem(&hb[4], 28u), "h1000 ed must equal crc16(hdr[4:32])");
    S40_TEST_ASSERT(b2_hdr.eh == s40_crc16_xmodem(&hb[2], 30u), "h1000 eh must equal crc16(hdr[2:32])");

    /* Verify protected factory partitions (ANCIF 0x1FE000, key_mac 0x1FF000) untouched */
    S40_TEST_ASSERT(s40_host_get_erase_count(S40_FLASH_ANCIF_ADDR) == 0u &&
                    s40_host_get_erase_count(S40_FLASH_KEY_MAC_ADDR) == 0u,
                    "Factory ANCIF and MAC partitions must never be erased");
}

/* ==========================================================================
 * Test 3: Corrupt Chunk & Physical NOR Readback Bit-Rot Rejection
 * ========================================================================== */
static void test_corrupt_chunk_and_readback_rejection(void)
{
    s40_host_flash_reset(10u);

    uint8_t fw[2048];
    fill_test_firmware(fw, sizeof(fw));
    uint8_t sha[32];
    s40_sha256_compute(fw, sizeof(fw), sha);
    uint16_t crc = s40_crc16_xmodem(fw, sizeof(fw));

    /* Case A: Corrupted byte in wire stream */
    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "OTA begin");
    uint8_t bad_fw[2048];
    memcpy(bad_fw, fw, sizeof(fw));
    bad_fw[1025] ^= 0x80u;
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, bad_fw, sizeof(bad_fw)) == S40_OK, "Write corrupt");
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_ERR_CRC_MISMATCH,
                    "Corrupted wire chunk must be rejected on finalize");
    S40_TEST_ASSERT(s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL) == false,
                    "Corrupted OTA must NEVER write passive h1000");

    /* Case B: Out-of-order offset & oversize image rejection */
    S40_TEST_ASSERT(s40_ota_begin(S40_FLASH_BANK_MAX_PAYLOAD + 1u, crc, sha, NULL) ==
                        S40_ERR_IMAGE_TOO_LARGE,
                    "Image exceeding 0x0F9000 max bank cap must be rejected");
    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "OTA begin 2");
    S40_TEST_ASSERT(s40_ota_write_chunk(64u, fw, 64u) == S40_ERR_OFFSET_MISMATCH,
                    "Non-contiguous chunk offset must be rejected");

    /* Case C: Post-write physical NOR bit-rot caught by TOCTOU readback */
    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "OTA begin 3");
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, fw, sizeof(fw)) == S40_OK, "Write clean");
    /* Inject 1->0 bit flip directly into NOR flash after write_chunk finished */
    uint8_t *nor = s40_host_flash_ptr();
    nor[S40_FLASH_BANK2_PAYLOAD_ADDR + 333u] = 0x00u;
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_ERR_CRC_MISMATCH,
                    "TOCTOU NOR readback must detect post-write flash bit-rot");
    S40_TEST_ASSERT(s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL) == false,
                    "Readback failure must leave h1000 unwritten");
}

/* ==========================================================================
 * Test 4: XIP-Safe 0x00*32 Rollback (eh == 0xdfff != 0xac87, ZERO XIP Erase!)
 * ========================================================================== */
static void test_xip_safe_zero32_rollback(void)
{
    s40_host_flash_reset(3u);

    uint8_t fw[4500];
    fill_test_firmware(fw, sizeof(fw));
    uint8_t sha[32];
    s40_sha256_compute(fw, sizeof(fw), sha);
    uint16_t crc = s40_crc16_xmodem(fw, sizeof(fw));

    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "OTA begin");
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, fw, sizeof(fw)) == S40_OK, "OTA write");
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_OK, "OTA commit");

    /* Simulate reboot: uboot selects Bank 2 (seq=4 > Bank 1 seq=3) */
    s40_host_simulate_uboot_reset_and_select_bank();
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE,
                    "uboot must select newly committed Bank 2");

    uint32_t erases_before = s40_host_get_erase_count(S40_FLASH_BANK2_BASE);

    /* Trigger XIP-safe rollback while executing out of Bank 2 */
    S40_TEST_ASSERT(s40_ota_force_rollback() == S40_OK, "s40_ota_force_rollback must succeed");

    /* 1. Prove ZERO 4 KB sector erases occurred on the active XIP bank! */
    uint32_t erases_after = s40_host_get_erase_count(S40_FLASH_BANK2_BASE);
    S40_TEST_ASSERT(erases_after == erases_before,
                    "Rollback MUST NOT perform any 4 KB sector erase on XIP bank");

    /* 2. Prove Bank 2 payload at 0x0FB020..0x0FBFFF was NOT erased! */
    S40_TEST_ASSERT(memcmp(s40_host_flash_ptr() + S40_FLASH_BANK2_PAYLOAD_ADDR,
                           fw, sizeof(fw)) == 0,
                    "XIP code bytes at bank+0x20 must remain intact during rollback");

    /* 3. Prove 0x00*32 h1000 decrypts under jl_crypt(0xFFFF) to eh=0xdfff != 0xac87 */
    const uint8_t *raw_h1000 = s40_host_flash_ptr() + S40_FLASH_BANK2_BASE;
    for (unsigned i = 0; i < 32u; i++) {
        S40_TEST_ASSERT(raw_h1000[i] == 0x00u, "Rolled-back h1000 in NOR must be 0x00*32");
    }
    uint8_t dec_h1000[32];
    s40_jl_crypt(dec_h1000, raw_h1000, 32u, S40_H1000_JL_CRYPT_KEY);
    uint16_t dec_eh = (uint16_t)((uint16_t)dec_h1000[0] | ((uint16_t)dec_h1000[1] << 8));
    uint16_t exp_eh = s40_crc16_xmodem(&dec_h1000[2], 30u);
    S40_TEST_ASSERT(dec_eh == S40_H1000_ZEROED_DEC_EH,
                    "0x00*32 decrypted eh must equal 0xDFFF");
    S40_TEST_ASSERT(exp_eh == S40_H1000_ZEROED_EXPECTED_CRC,
                    "0x00*32 expected CRC must equal 0xAC87");
    S40_TEST_ASSERT(dec_eh != exp_eh, "0xDFFF != 0xAC87 invalidates bank deterministically");

    /* 4. Prove uboot restored previous working Bank 1 */
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE,
                    "After rollback reset, active bank must revert to Bank 1");
}

/* ==========================================================================
 * Test 5: Tentative Boot 15s Auto-Rollback vs Confirmed Healthy Boot
 * ========================================================================== */
static void test_tentative_boot_watchdog_and_confirmation(void)
{
    uint8_t fw[3000];
    fill_test_firmware(fw, sizeof(fw));
    uint8_t sha[32];
    s40_sha256_compute(fw, sizeof(fw), sha);
    uint16_t crc = s40_crc16_xmodem(fw, sizeof(fw));

    /* --- Scenario A: Unconfirmed firmware exceeds 15s watchdog -> Auto-Rollback --- */
    s40_host_flash_reset(20u);
    s40_host_set_mock_inputs(S40_ADKEY_MAX_ADC, S40_KEY_NONE, false);

    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "Scenario A begin");
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, fw, sizeof(fw)) == S40_OK, "Scenario A write");
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_OK, "Scenario A finalize");

    s40_host_simulate_uboot_reset_and_select_bank();
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE, "Booted Bank 2");

    /*
     * Simulate a broken wireless stack that boots BSP & runs the main loop
     * without btstack ever calling s40_ota_confirm_running_bank().
     */
    s40_early_boot_check(); /* Transitions 0x1F5000 state_bits 0xFF -> 0xFE */
    S40_TEST_ASSERT(s40_bsp_init() == S40_OK, "Scenario A BSP init");
    S40_TEST_ASSERT(s40_ota_is_tentative_pending() == true, "Bank 2 must be tentative");

    /* At 14.9 s, Bank 2 is still running */
    S40_TEST_ASSERT(s40_ota_check_tentative_timeout(14900u) == S40_OK, "14.9s tick");
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE,
                    "Before 15s deadline, tentative Bank 2 continues running");

    /* At 15.0 s without confirmation -> automatic XIP-safe rollback to Bank 1! */
    S40_TEST_ASSERT(s40_ota_check_tentative_timeout(15000u) == S40_OK, "15.0s deadline tick");
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE,
                    "At 15s unconfirmed deadline, must auto-rollback to Bank 1");

    /* --- Scenario B: Crash/WDT reset during tentative boot -> Pre-OS Rollback --- */
    s40_host_flash_reset(30u);
    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "Scenario B begin");
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, fw, sizeof(fw)) == S40_OK, "Scenario B write");
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_OK, "Scenario B finalize");
    s40_host_simulate_uboot_reset_and_select_bank();
    s40_early_boot_check(); /* 0xFF -> 0xFE */
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE, "Attempt 1 Bank 2");

    /* Simulate sudden P11_WDT reset before confirmation */
    s40_host_simulate_uboot_reset_and_select_bank();
    s40_early_boot_check(); /* Sees 0xFE -> immediate pre-OS rollback! */
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE,
                    "Second boot into unconfirmed bank must roll back pre-OS");

    /* --- Scenario C: Confirmed within 15s -> Stays on Bank 2 permanently --- */
    s40_host_flash_reset(40u);
    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), crc, sha, NULL) == S40_OK, "Scenario C begin");
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, fw, sizeof(fw)) == S40_OK, "Scenario C write");
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_OK, "Scenario C finalize");
    s40_host_simulate_uboot_reset_and_select_bank();
    app_main();
    uint32_t meta_erases = s40_host_get_erase_count(S40_FLASH_TENTATIVE_META_ADDR);

    s40_host_advance_uptime_ms(2500u);
    S40_TEST_ASSERT(s40_ota_confirm_running_bank() == S40_OK, "Confirm running bank");
    S40_TEST_ASSERT(s40_ota_is_tentative_pending() == false, "No longer tentative");
    S40_TEST_ASSERT(s40_host_get_erase_count(S40_FLASH_TENTATIVE_META_ADDR) == meta_erases,
                    "Confirming bank uses 1->0 NOR byte write without sector erase");

    s40_host_advance_uptime_ms(60000u);
    s40_app_step_once(s40_board_uptime_ms());
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE,
                    "Confirmed Bank 2 must stay active indefinitely");
}

/* ==========================================================================
 * Test 6: Pre-OS Button Chords ([ANC]+VBUS DFU & [ANC]+[Vol-] Rollback)
 *         + USB Console & Custom HID 0x53 0x34 0x30 0xDF Escape
 * ========================================================================== */
static void test_preos_chords_and_usb_rescue(void)
{
    /* 1. Pre-OS [ANC] + VBUS -> MaskROM USB DFU (nvram_set_boot_state(2)) */
    s40_host_flash_reset(1u);
    s40_host_set_mock_inputs(236u /* 3.0k ANC */, S40_KEY_NONE, true /* VBUS=1 */);
    s40_early_boot_check();
    S40_TEST_ASSERT(s40_host_get_boot_state_handover() == 2u,
                    "[ANC] + VBUS must set MaskROM boot state 2 (USB DFU)");

    /* 2. Pre-OS [ANC] + [Vol-] (ADC=188 parallel chord) -> Bank Rollback */
    s40_host_flash_reset(1u);
    uint8_t fw[1024];
    fill_test_firmware(fw, sizeof(fw));
    uint8_t sha[32];
    s40_sha256_compute(fw, sizeof(fw), sha);
    S40_TEST_ASSERT(s40_ota_begin(sizeof(fw), s40_crc16_xmodem(fw, sizeof(fw)), sha, NULL) == S40_OK,
                    "Seed Bank 2");
    S40_TEST_ASSERT(s40_ota_write_chunk(0u, fw, sizeof(fw)) == S40_OK, "Write Bank 2");
    S40_TEST_ASSERT(s40_ota_finalize_and_arm_tentative() == S40_OK, "Commit Bank 2");
    s40_host_simulate_uboot_reset_and_select_bank();
    S40_TEST_ASSERT(s40_ota_confirm_running_bank() == S40_OK, "Confirm Bank 2");

    s40_host_set_mock_inputs(188u /* 3.0k || 9.1k */, S40_KEY_NONE, false);
    s40_early_boot_check();
    S40_TEST_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK1_BASE,
                    "[ANC]+[Vol-] held at boot must roll back Bank 2 -> Bank 1");

    /* 3. Custom Vendor HID escape 0x53 0x34 0x30 0xDF -> MaskROM USB DFU */
    s40_host_flash_reset(1u);
    s40_host_set_mock_inputs(S40_ADKEY_MAX_ADC, S40_KEY_NONE, true);
    const uint8_t hid_dfu_escape[8] = {0x53u, 0x34u, 0x30u, 0xDFu, 0u, 0u, 0u, 0u};
    S40_TEST_ASSERT(s40_usb_custom_hid_rx(hid_dfu_escape, sizeof(hid_dfu_escape), NULL, 0u) == S40_OK,
                    "Custom HID 53 34 30 DF must succeed");
    S40_TEST_ASSERT(s40_host_get_boot_state_handover() == 2u,
                    "Custom HID 53 34 30 DF must jump to MaskROM USB DFU");

    /* 4. CDC ACM Console command parser verification */
    char resp[512];
    S40_TEST_ASSERT(s40_usb_console_handle_command("help", resp, sizeof(resp)) == S40_OK &&
                    strstr(resp, "dump_maskrom") != NULL, "CDC help command");
    S40_TEST_ASSERT(s40_usb_console_handle_command("status", resp, sizeof(resp)) == S40_OK &&
                    strstr(resp, "JL7083F6") != NULL, "CDC status command");
    S40_TEST_ASSERT(s40_usb_console_handle_command("dump_maskrom", resp, sizeof(resp)) == S40_OK &&
                    strstr(resp, "0x000fff78") != NULL, "CDC dump_maskrom command");
}

/* ==========================================================================
 * Test 7: Persistent Crash Record Slot (0x1F4000) Save, Append, Read & Clear
 * ========================================================================== */
static void test_crash_persistence_sector(void)
{
    s40_host_flash_reset(2u);
    s40_usb_console_init();

    s40_crash_record_t out;
    S40_TEST_ASSERT(s40_crash_read_last((uint8_t *)&out, sizeof(out)) == 0,
                    "Fresh crash sector 0x1F4000 must report 0 records");

    s40_log("bt_init ok; opening a2dp ldac 96k");
    uint32_t regs1[16];
    for (unsigned i = 0; i < 16u; i++) {
        regs1[i] = 0x11000000u + i;
    }
    S40_TEST_ASSERT(s40_crash_record_save(regs1, 0x04012340u, 0x04012000u, 0x00000070u) == S40_OK,
                    "First crash record save must succeed");

    /* Save a second crash record without erasing (append-only slot 1) */
    uint32_t erases_before = s40_host_get_erase_count(S40_FLASH_CRASH_SECTOR_ADDR);
    s40_log("; fault in eq dma");
    uint32_t regs2[16];
    for (unsigned i = 0; i < 16u; i++) {
        regs2[i] = 0x22000000u + i;
    }
    S40_TEST_ASSERT(s40_crash_record_save(regs2, 0x0405678Au, 0x04056002u, 0x00000071u) == S40_OK,
                    "Second crash record save must append to slot 1");
    S40_TEST_ASSERT(s40_host_get_erase_count(S40_FLASH_CRASH_SECTOR_ADDR) == erases_before,
                    "Appending into free 0x1F4000 slot must not erase sector");

    int got = s40_crash_read_last((uint8_t *)&out, sizeof(out));
    S40_TEST_ASSERT(got == (int)sizeof(s40_crash_record_t), "Must read full 128B crash record");
    S40_TEST_ASSERT(out.magic == S40_CRASH_MAGIC, "Crash magic mismatch");
    S40_TEST_ASSERT(out.reti == 0x0405678Au && out.rets == 0x04056002u && out.psr == 0x00000071u,
                    "Latest crash RETI/RETS/PSR must match second fault");
    S40_TEST_ASSERT(out.regs[0] == 0x22000000u && out.regs[15] == 0x2200000Fu,
                    "Saved R0..R15 registers mismatch");
    S40_TEST_ASSERT(strstr(out.last_log, "fault in eq dma") != NULL,
                    "Crash record must capture recent log ring tail");

    /* Verify CDC 'crash' and 'crash clear' commands */
    const char *cdc_script = "crash\ncrash clear\n";
    s40_usb_console_rx_bytes((const uint8_t *)cdc_script, strlen(cdc_script));
    char ring_dump[1024];
    (void)s40_usb_console_read_log_ring(ring_dump, sizeof(ring_dump));
    S40_TEST_ASSERT(strstr(ring_dump, "RETI=0x0405678a") != NULL,
                    "CDC crash command must format RETI hex address");
    S40_TEST_ASSERT(s40_crash_read_last((uint8_t *)&out, sizeof(out)) == 0,
                    "s40_crash_clear must erase 0x1F4000 cleanly");
}

int main(void)
{
    test_bsp_electrical_invariants();
    test_dualbank_h1000_and_ecdsa_ota();
    test_corrupt_chunk_and_readback_rejection();
    test_xip_safe_zero32_rollback();
    test_tentative_boot_watchdog_and_confirmation();
    test_preos_chords_and_usb_rescue();
    test_crash_persistence_sector();

    printf("PASS: test_ota_rescue (%d assertions verified, 0 errors)\n", g_checks_run);
    return 0;
}
