/*
 * Unit Tests: S40 BLE GATT v1 Wire Codec, Dispatcher, 0x42/0x43 Cue Config & OTA
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/bsp/board.h"
#include "phon/drivers/icm42607p.h"
#include "phon/hal/types.h"
#include "phon/hal/flash_layout.h"
#include "phon/board/descriptor.h"
#include "phon/proto/gatt_router.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/crash_store.h"
#include "phon/services/ota_dualbank.h"
#include "phon/services/smart_anc.h"
#include "phon/services/smart_sleep.h"
#include "phon/services/usb_console.h"
#include "phon/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern size_t phon_sim_anc_push_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                       const int16_t *rff, const int16_t *rfb, size_t frames);
extern size_t phon_sim_anc_feed_synth_4ch(size_t frames, int16_t amp, float freq_hz);
extern void   phon_sim_anc_get_channel_gains_q14(uint16_t *lff, uint16_t *lfb,
                                                uint16_t *rff, uint16_t *rfb);
extern bool   phon_sim_anc_get_drc(uint16_t *threshold_10b, uint8_t *ratio);
extern bool   phon_sim_anc_get_overlay(phon_anc_overlay_t *out);
extern bool   phon_sim_anc_is_dma_enabled(void);
extern uint8_t phon_sim_audio_get_media_duck_pct(void);

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
            exit(1);                                                          \
        }                                                                     \
    } while (0)

static void wr_f32_le(uint8_t *p, float f)
{
    uint32_t u = 0u;
    memcpy(&u, &f, sizeof(u));
    phon_wire_wr_le32(p, u);
}

static int exec_cmd(uint8_t seq, uint8_t op, const uint8_t *pl, uint16_t plen,
                    uint8_t *rsp, uint16_t *rsp_len)
{
    uint8_t req[PHON_GATT_MAX_FRAME_SIZE];
    int flen = phon_gatt_build_frame(seq, op, pl, plen, req, sizeof(req));
    CHECK(flen > 0, "Build GATT frame");
    *rsp_len = PHON_GATT_MAX_FRAME_SIZE;
    return phon_gatt_handle_packet(req, (uint16_t)flen, rsp, rsp_len);
}

static void test_crc_and_error_framing(void)
{
    const uint8_t vec[] = "123456789";
    CHECK(phon_crc16_ccitt(vec, 9u) == 0x29B1u, "CRC16-CCITT('123456789') == 0x29B1");

    uint8_t f[16];
    CHECK(phon_gatt_build_frame(1u, PHON_OP_GET_DEVICE_STATE, NULL, 0u, f, sizeof(f)) == 9,
          "GET_DEVICE_STATE frame == 9 bytes");
    CHECK(f[7] == 0xDEu && f[8] == 0x97u, "GET_DEVICE_STATE seq=1 CRC == 0x97DE LE");

    uint8_t rsp[64];
    uint16_t rlen = sizeof(rsp);
    f[8] ^= 0xFFu;
    CHECK(phon_gatt_handle_packet(f, 9u, rsp, &rlen) != 0, "Corrupted CRC rejected");
    CHECK(rsp[4] == (uint8_t)(PHON_OP_GET_DEVICE_STATE | PHON_RSP_FLAG) &&
          rsp[7] == PHON_GATT_STATUS_ERR_BAD_CRC, "ERR_BAD_CRC returned");

    rlen = sizeof(rsp);
    CHECK(exec_cmd(2u, 0x7Eu, NULL, 0u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_UNKNOWN_OP, "Unknown opcode -> 0x05");
}

static void test_state_anc_audio_auracast_peq_and_cues(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(3u);
    phon_sim_icm_configure_chip(PHON_IMU_WHOAMI_ICM42607P, 37, -1);
    CHECK(phon_bsp_init() == 0, "BSP init");
    CHECK(phon_audio_router_init() == 0, "Audio router init");
    CHECK(phon_smart_sleep_init(NULL) == 0, "Smart sleep init");
    phon_gatt_router_reset();
    CHECK(phon_bt_audio_mgr_init(phon_gatt_handle_packet, phon_gatt_handle_ota_stream) == 0, "BT init");

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* 0x01 GET_DEVICE_STATE (1B status + 24B snapshot = 25B payload -> 34B frame) */
    CHECK(exec_cmd(1u, PHON_OP_GET_DEVICE_STATE, NULL, 0u, rsp, &rlen) == 0, "GET_DEVICE_STATE");
    CHECK(rlen == (PHON_GATT_OVERHEAD_SIZE + 1u + PHON_DEVICE_STATE_WIRE_BYTES), "24B wire snapshot");
    CHECK(rsp[7] == PHON_GATT_STATUS_OK && rsp[11] == 1u, "Bank 1 active");

    /* 0x02 SET_ANC_MODE (+ ANC mode-change audio cues across all 4 modes) */
    uint8_t anc_pl[3] = {(uint8_t)PHON_ANC_ON, (uint8_t)PHON_ANC_DEPTH_MODERATE, 1u};
    CHECK(exec_cmd(2u, PHON_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0, "SET_ANC_MODE ON");
    uint16_t fade = 0u, wind = 0u;
    CHECK(phon_sim_anc_get_sdk_mode(&fade, &wind, NULL) == 2u &&
          fade == PHON_ANC_GAIN_Q14_MODERATE && wind == PHON_ANC_GAIN_Q14_MODERATE,
          "HAL ANC received MODERATE fade + wind Q14");
    CHECK(phon_cues_get_last_played() == PHON_CUE_ANC_ON, "GATT 0x02 played PHON_CUE_ANC_ON");

    uint32_t writes_before_same = phon_sim_audio_get_cue_write_count();
    anc_pl[1] = (uint8_t)PHON_ANC_DEPTH_DEEP;
    CHECK(exec_cmd(2u, PHON_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          phon_sim_audio_get_cue_write_count() == writes_before_same,
          "Same ANC mode depth update does not replay ANC cue");

    anc_pl[0] = (uint8_t)PHON_ANC_TRANSPARENCY;
    CHECK(exec_cmd(2u, PHON_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          phon_cues_get_last_played() == PHON_CUE_ANC_TRANSPARENCY,
          "GATT 0x02 played PHON_CUE_ANC_TRANSPARENCY");

    anc_pl[0] = (uint8_t)PHON_ANC_ADAPTIVE;
    CHECK(exec_cmd(2u, PHON_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          phon_cues_get_last_played() == PHON_CUE_ANC_ADAPTIVE,
          "GATT 0x02 played PHON_CUE_ANC_ADAPTIVE");

    anc_pl[0] = (uint8_t)PHON_ANC_OFF;
    CHECK(exec_cmd(2u, PHON_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          phon_cues_get_last_played() == PHON_CUE_ANC_OFF,
          "GATT 0x02 played PHON_CUE_ANC_OFF");

    /* 0x03 SET_AUDIO_MODE + 0x04 AURACAST_CONTROL */
    uint8_t mode_cis = (uint8_t)PHON_AUDIO_MODE_LE_UNICAST_CIS;
    CHECK(exec_cmd(3u, PHON_OP_SET_AUDIO_MODE, &mode_cis, 1u, rsp, &rlen) == 0, "SET_AUDIO_MODE CIS");
    CHECK(phon_cues_get_last_played() == PHON_CUE_MODE_LE_AUDIO, "Played MODE_LE_AUDIO cue");

    phon_bt_auracast_inject_source(0x123456u, -48, true, "Airport Gate B12");
    uint8_t get_src = (uint8_t)PHON_AURACAST_ACT_GET_SOURCES;
    CHECK(exec_cmd(4u, PHON_OP_AURACAST_CONTROL, &get_src, 1u, rsp, &rlen) == 0, "GET_SOURCES");
    CHECK(rsp[8] == 1u && phon_wire_rd_le32(&rsp[9]) == 0x123456u, "Discovered source serialized");

    uint8_t join_pl[22] = {(uint8_t)PHON_AURACAST_ACT_JOIN, 0x56u, 0x34u, 0x12u, 0x00u, 1u};
    memset(&join_pl[6], 0xAA, 16u);
    CHECK(exec_cmd(5u, PHON_OP_AURACAST_CONTROL, join_pl, sizeof(join_pl), rsp, &rlen) == 0, "JOIN");
    bool enc = false;
    CHECK(phon_sim_bt_get_auracast_joined_id(&enc, NULL) == 0x123456u && enc, "Auracast encrypted BIG joined");

    /* 0x10..0x13 64-Band Float PEQ -> phon_hal_eq_push_slots */
    uint8_t pre[8];
    wr_f32_le(&pre[0], -3.5f); wr_f32_le(&pre[4], -3.5f);
    CHECK(exec_cmd(6u, PHON_OP_PEQ_SET_PREAMP, pre, 8u, rsp, &rlen) == 0, "PEQ_SET_PREAMP");

    uint8_t comp_off = 0u;
    CHECK(exec_cmd(7u, PHON_OP_PEQ_DRIVER_COMP_TOGGLE, &comp_off, 1u, rsp, &rlen) == 0, "COMP_OFF");

    uint8_t batch[1u + PHON_GATT_PEQ_WIRE_BAND_BYTES];
    batch[0] = 1u; batch[1] = 0u; batch[2] = PHON_PEQ_CH_BOTH; batch[3] = 1u; batch[4] = PHON_BIQUAD_PEAKING;
    wr_f32_le(&batch[5], 2000.0f); wr_f32_le(&batch[9], 1.0f); wr_f32_le(&batch[13], 4.5f);
    CHECK(exec_cmd(8u, PHON_OP_PEQ_SET_BANDS_BATCH, batch, sizeof(batch), rsp, &rlen) == 0, "PEQ_BATCH");
    uint8_t requested_rate[4];
    phon_sim_eq_set_output_rate(48000u);
    phon_wire_wr_le32(requested_rate, 96000u);
    CHECK(exec_cmd(9u, PHON_OP_PEQ_COMMIT, requested_rate, sizeof(requested_rate), rsp, &rlen) == 0 &&
          phon_wire_rd_le32(&rsp[8]) == 48000u && phon_peq_get_sample_rate() == 48000u,
          "PEQ coefficients and response use the negotiated render rate");
    phon_wire_wr_le32(requested_rate, 1000u);
    CHECK(exec_cmd(9u, PHON_OP_PEQ_COMMIT, requested_rate, sizeof(requested_rate), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG, "PEQ rejects an out-of-range requested rate");
    phon_sim_eq_set_output_rate(0u);
    float pl = 0.0f, pr = 0.0f;
    CHECK(phon_sim_eq_get_pushed_count(&pl, &pr) == 64u && pl < -3.4f, "Pushed 64 SOS slots + preamp");

    /* 0x42 SET_CUE_CONFIG & 0x43 GET_CUE_CONFIG */
    CHECK(exec_cmd(10u, PHON_OP_GET_CUE_CONFIG, NULL, 0u, rsp, &rlen) == 0, "GET_CUE_CONFIG default");
    CHECK(rsp[8] == 1u && rsp[9] == 60u && phon_wire_rd_le32(&rsp[10]) == 0x0000FFFFu,
          "Default cue config: enabled=1 vol=60 mask=0xFFFF");

    uint8_t bad_cue[6] = {1u, 101u, 0xFFu, 0xFFu, 0u, 0u};
    CHECK(exec_cmd(11u, PHON_OP_SET_CUE_CONFIG, bad_cue, 6u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG, "vol_pct=101 rejected");

    uint8_t custom_cue[6] = {1u, 80u, 0x01u, 0x00u, 0x00u, 0x00u}; /* Only cue 1 enabled */
    CHECK(exec_cmd(12u, PHON_OP_SET_CUE_CONFIG, custom_cue, 6u, rsp, &rlen) == 0, "SET_CUE_CONFIG");
    uint32_t before = phon_sim_audio_get_cue_write_count();
    uint32_t played_before = phon_cues_get_played_count();
    CHECK(phon_cues_play(PHON_CUE_ANC_ON, false) == 0 &&
          phon_sim_audio_get_cue_write_count() == before &&
          phon_cues_get_played_count() == played_before, "Masked-out cue 6 suppressed");
    CHECK(phon_cues_play(PHON_CUE_POWER_ON, false) == 0 &&
          phon_sim_audio_get_cue_write_count() > before &&
          phon_cues_get_played_count() == played_before + 1u, "Enabled cue 1 rendered");
}

static void test_sliding_window_ota_and_crash_read(void)
{
    uint32_t regs[16] = {0xDEAD0001u};
    CHECK(phon_crash_record_save(regs, 0x04002222u, 0x04003333u, 0x10u) == 0, "Save crash");

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    CHECK(exec_cmd(20u, PHON_OP_READ_CRASH_DUMP, NULL, 0u, rsp, &rlen) == 0, "READ_CRASH_DUMP");
    CHECK(phon_wire_rd_le16(&rsp[8]) == 128u && phon_wire_rd_le16(&rsp[10]) == 128u, "128B crash dump");

    static uint8_t img[5000];
    for (size_t i = 0u; i < sizeof(img); i++) { img[i] = (uint8_t)(i ^ 0x5Cu); }
    uint8_t begin_pl[39];
    phon_wire_wr_le32(&begin_pl[0], sizeof(img));
    phon_wire_wr_le16(&begin_pl[4], phon_crc16_xmodem(img, sizeof(img)));
    begin_pl[6] = 0u;
    phon_sha256_compute(img, sizeof(img), &begin_pl[7]);

    uint8_t *flash = phon_sim_flash_raw_ptr();
    memset(&flash[PHON_FLASH_BANK2_BASE], 0xA5, PHON_FLASH_BANK_HDR_SIZE);
    uint8_t old_header[PHON_FLASH_BANK_HDR_SIZE];
    memcpy(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header));
    const uint32_t erase_before = phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE);
    (void)exec_cmd(21u, PHON_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING,
          "Unsigned OTA is queued for signature validation");
    uint8_t early_data[5] = {0u, 0u, 0u, 0u, 0x5Au};
    CHECK(exec_cmd(22u, PHON_OP_OTA_DATA, early_data, sizeof(early_data), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_STATE, "OTA data rejected before preparation");
    (void)exec_cmd(23u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Pending preparation leaves the passive header intact");
    phon_gatt_ota_prepare_poll();
    CHECK(exec_cmd(24u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Unsigned OTA rejected before erasing the passive bank");
    uint8_t signed_pl[103];
    memcpy(signed_pl, begin_pl, sizeof(begin_pl));
    signed_pl[6] = 1u;
    memset(&signed_pl[39], 0x5A, 64u);
    (void)exec_cmd(25u, PHON_OP_OTA_BEGIN, signed_pl, sizeof(signed_pl), rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING,
          "Signed manifest is queued for signature validation");
    phon_gatt_ota_prepare_poll();
    CHECK(exec_cmd(26u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Invalid signed manifest rejected before erasing the passive bank");
    /* Explicit simulator-only opt-out while exercising the transport. */
    phon_ota_set_require_signature(false);
    (void)exec_cmd(27u, PHON_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[7] == PHON_GATT_STATUS_PENDING &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[PHON_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Valid OTA is queued without erasing");
    phon_gatt_ota_prepare_poll();
    CHECK(exec_cmd(28u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK && rlen == PHON_GATT_OVERHEAD_SIZE + 5u &&
          phon_wire_rd_le16(&rsp[8]) == PHON_GATT_OTA_WINDOW_BYTES &&
          phon_wire_rd_le16(&rsp[10]) == PHON_GATT_OTA_MAX_CHUNK_BYTES &&
          phon_sim_flash_get_erase_count(PHON_FLASH_BANK2_BASE) == erase_before + 1u,
          "Prepared OTA reports its transport limits");
    uint32_t n0 = 0u, n1 = 0u;
    (void)phon_gatt_get_last_notification(NULL, 0u, &n0);
    for (size_t off = 0u; off < sizeof(img); off += 500u) {
        CHECK(phon_gatt_handle_ota_stream(&img[off], 500u) == 0, "OTA stream 500B");
    }
    uint8_t nbuf[32];
    (void)phon_gatt_get_last_notification(nbuf, sizeof(nbuf), &n1);
    CHECK((n1 - n0) == 2u && nbuf[7] == PHON_EVT_OTA_WINDOW_ACK && nbuf[13] == 100u,
          "Emitted 4KB window ACK + final 100% ACK");
    (void)exec_cmd(29u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 29u &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "OTA_FINALIZE starts asynchronously");
    CHECK(!phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Pending finalize has not committed the passive bank");
    (void)exec_cmd(30u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 30u &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "Repeated finalize remains pending");
    phon_ota_finalize_poll();
    CHECK(phon_ota_finalize_status() == PHON_ERR_BUSY &&
          !phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Partial readback leaves the passive bank uncommitted");
    for (unsigned i = 0u; i < 1024u && phon_ota_finalize_status() == PHON_ERR_BUSY; ++i) {
        phon_ota_finalize_poll();
    }
    CHECK(phon_ota_finalize_status() == PHON_OK, "Finalize completes within the poll bound");
    CHECK(exec_cmd(31u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 5u && rsp[3] == 31u &&
          rsp[7] == PHON_GATT_STATUS_OK && phon_wire_rd_le32(&rsp[8]) == sizeof(img),
          "Completed finalize reports the written offset");
    CHECK(phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, NULL),
          "Finalize commits the passive bank after polling");
}

static void test_peq_unavailable_does_not_break_audio(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_sim_eq_set_unavailable(true);
    CHECK(phon_bsp_init() == PHON_OK, "BSP init without PEQ backend");
    CHECK(phon_audio_router_init() == PHON_OK, "Audio starts without PEQ backend");
    CHECK(phon_audio_router_open_stream(PHON_STREAM_A2DP, 48000u, 24u) == PHON_OK,
          "A2DP route remains available without PEQ backend");
    phon_gatt_router_reset();
    CHECK(phon_bt_audio_mgr_init(phon_gatt_handle_packet, phon_gatt_handle_ota_stream) == PHON_OK,
          "Bluetooth manager initialized for idle PEQ diagnostic");

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen;
    CHECK(exec_cmd(1u, PHON_OP_PEQ_COMMIT, NULL, 0u, rsp, &rlen) != PHON_OK &&
          rsp[7] == PHON_GATT_STATUS_ERR_HW_FAIL, "Unsupported PEQ commit reports failure");
    const bool original = phon_peq_get_driver_comp_enabled();
    const uint8_t toggle = original ? 0u : 1u;
    CHECK(exec_cmd(2u, PHON_OP_PEQ_DRIVER_COMP_TOGGLE, &toggle, 1u, rsp, &rlen) != PHON_OK &&
          rsp[7] == PHON_GATT_STATUS_ERR_HW_FAIL &&
          phon_peq_get_driver_comp_enabled() == original,
          "Unsupported compensation change leaves the previous staged state");
    CHECK(phon_cues_play(PHON_CUE_POWER_ON, false) == PHON_OK, "Cues work without PEQ backend");

    char response[512];
    CHECK(phon_usb_console_handle_command("peq selftest", response, sizeof(response)) == PHON_ERR_NOSUP &&
          strstr(response, "PEQ selftest unavailable") != NULL,
          "Simulator does not claim a physical EQ test passed");
}

static void test_anc_factory_diagnostics(void)
{
    phon_sim_flash_reset_with_bank1(1u);
    CHECK(phon_anc_mgr_init() == PHON_OK, "ANC manager initialized");

    /* A 988-byte factory record crosses multiple diagnostic read chunks. */
    uint8_t *coeff = phon_sim_flash_raw_ptr() + PHON_FLASH_ANCIF1_ADDR;
    memset(coeff, 0, 988u);
    phon_wire_wr_le32(coeff, 984u);
    phon_wire_wr_le16(coeff + 6, 0x98c1u);
    phon_wire_wr_le16(coeff + 8, 978u);
    memcpy(coeff + 10, "ANCCOEF01\0", 10u);
    phon_wire_wr_le16(coeff + 20, 0x00a4u);
    phon_wire_wr_le16(coeff + 22, 1u);
    for (size_t i = 24u; i < 988u; ++i) {
        coeff[i] = (uint8_t)i;
    }
    phon_wire_wr_le16(coeff + 4, phon_crc16_xmodem(coeff + 6, 982u));
    CHECK(phon_anc_verify_coeff_partition(coeff, 988u) == PHON_OK, "Whole-record coefficient oracle");

    phon_anc_diag_t diag;
    phon_anc_get_diagnostics(&diag);
    CHECK(diag.gains_result == PHON_OK && diag.coefficients_result == PHON_OK &&
          !diag.backend_ready, "ANC diagnostics show valid factory data and unavailable hardware");
    CHECK(diag.gains_vfs.result == PHON_ERR_NOSUP &&
          diag.coefficients_vfs.result == PHON_ERR_NOSUP,
          "Host simulation reports that the SDK resource mapping is unavailable");
    CHECK(diag.gains_db.result == PHON_ERR_NOSUP &&
          diag.coefficients_db.result == PHON_ERR_NOSUP,
          "Host simulation reports that the SDK ANC database is unavailable");
    char response[512];
    CHECK(phon_usb_console_handle_command("anc diag", response, sizeof(response)) == PHON_OK &&
          strstr(response, "ANC vfs gain rc=-95") != NULL &&
          strstr(response, "ANC vfs coeff rc=-95") != NULL &&
          strstr(response, "ANC db gain rc=-95") != NULL &&
          strstr(response, "coeff rc=-95") != NULL,
          "ANC console diagnostic reports both SDK resource and database results");
    coeff[987] ^= 1u;
    phon_anc_get_diagnostics(&diag);
    CHECK(diag.coefficients_result == PHON_ERR_CRC,
          "ANC diagnostics detect corruption after multiple read chunks");
    CHECK(diag.coefficients_db.result == PHON_ERR_CRC,
          "ANC database is not entered after coefficient CRC failure");
    coeff[987] ^= 1u;
    phon_wire_wr_le32(coeff, UINT32_MAX);
    CHECK(phon_anc_verify_coeff_partition(coeff, 988u) == PHON_ERR_ARG,
          "Reject wrapped coefficient length before reading the payload");
    phon_wire_wr_le32(coeff, 984u);
    uint8_t *gains = phon_sim_flash_raw_ptr() + PHON_FLASH_ANCIF_ADDR;
    gains[25] ^= 1u;
    phon_anc_get_diagnostics(&diag);
    CHECK(diag.gains_result == PHON_ERR_CRC && diag.gains_db.result == PHON_ERR_CRC,
          "ANC database rechecks factory gains after manager initialization");
}

static void test_get_capabilities_0x05(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t factory_bands = (uint8_t)phon_driver_curve_get_bands(NULL, PHON_DRIVER_COMP_BANDS);
    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    CHECK(exec_cmd(40u, PHON_OP_GET_CAPABILITIES, NULL, 0u, rsp, &rlen) == 0,
          "GET_CAPABILITIES succeeds");
    CHECK(rlen == PHON_GATT_OVERHEAD_SIZE + 1u + PHON_CAPABILITIES_WIRE_BYTES &&
          rsp[7] == PHON_GATT_STATUS_OK, "GET_CAPABILITIES 16B payload length");
    CHECK(phon_wire_rd_le16(&rsp[8]) == bd->bt_model_id &&
          rsp[10] == PHON_HW_REV &&
          rsp[11] == PHON_MAX_PEQ_BANDS &&
          rsp[12] == factory_bands &&
          rsp[13] == PHON_ANC_DEPTH_LEVELS &&
          rsp[14] == (uint8_t)bd->bt_supported_codecs &&
          rsp[15] == 0u,
          "GET_CAPABILITIES header fields match board descriptor");
    const uint64_t feats = (uint64_t)phon_wire_rd_le32(&rsp[16]) |
                           ((uint64_t)phon_wire_rd_le32(&rsp[20]) << 32);
    CHECK(feats == bd->bt_feature_flags, "GET_CAPABILITIES feature_flags match board descriptor");
    CHECK((feats & PHON_CAP_FEAT_ANC_ADAPTIVE) != 0ULL &&
          (feats & PHON_CAP_FEAT_ANC_WIND_CANCEL) != 0ULL &&
          (feats & PHON_CAP_FEAT_QUIET_ROOM_ANC) != 0ULL &&
          (feats & PHON_CAP_FEAT_TRANSPARENCY_PROFILES) != 0ULL,
          "Smart ANC v2 capability bits enabled");
    uint8_t extra = 1u;
    CHECK(exec_cmd(41u, PHON_OP_GET_CAPABILITIES, &extra, 1u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG, "GET_CAPABILITIES rejects payload");
}

static void test_staged_gatt_ota_offload_and_backpressure(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_gatt_router_reset();
    phon_ota_set_require_signature(false);

    static uint8_t img[9000];
    for (size_t i = 0u; i < sizeof(img); ++i) { img[i] = (uint8_t)((i * 7u) ^ 0x3Au); }
    uint8_t begin_pl[39];
    phon_wire_wr_le32(&begin_pl[0], sizeof(img));
    phon_wire_wr_le16(&begin_pl[4], phon_crc16_xmodem(img, sizeof(img)));
    begin_pl[6] = 0u;
    phon_sha256_compute(img, sizeof(img), &begin_pl[7]);

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    (void)exec_cmd(50u, PHON_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rsp[7] == PHON_GATT_STATUS_PENDING, "Staged OTA begin queued");
    phon_gatt_ota_prepare_poll();
    CHECK(exec_cmd(51u, PHON_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK, "Staged OTA begin acked");

    uint32_t off = 0u;
    uint8_t pkt[4u + 256u];
    while (off < 8192u) {
        const uint32_t take = (8192u - off > 256u) ? 256u : (8192u - off);
        phon_wire_wr_le32(&pkt[0], off);
        memcpy(&pkt[4], &img[off], take);
        CHECK(exec_cmd(52u, PHON_OP_OTA_DATA, pkt, (uint16_t)(4u + take), rsp, &rlen) == 0 &&
              rsp[7] == PHON_GATT_STATUS_OK, "Stage first 8KB chunk in RAM");
        off += take;
    }
    const uint8_t *flash = phon_sim_flash_raw_ptr();
    CHECK(flash[PHON_FLASH_BANK2_BASE + PHON_FLASH_BANK_HDR_SIZE] == 0xFFu,
          "OTA_DATA did not write NOR directly in ATT callback");

    const uint32_t probe = 256u;
    phon_wire_wr_le32(&pkt[0], off);
    memcpy(&pkt[4], &img[off], probe);
    CHECK(exec_cmd(53u, PHON_OP_OTA_DATA, pkt, (uint16_t)(4u + probe), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_PENDING, "Stage full returns 0x0A pending");

    phon_gatt_ota_prepare_poll();
    CHECK(memcmp(&flash[PHON_FLASH_BANK2_BASE + PHON_FLASH_BANK_HDR_SIZE], img, 2048u) == 0,
          "app_core poll drained staged OTA slice to passive NOR");
    while (off < sizeof(img)) {
        const uint32_t take = ((uint32_t)sizeof(img) - off > 256u)
                                  ? 256u : ((uint32_t)sizeof(img) - off);
        phon_wire_wr_le32(&pkt[0], off);
        memcpy(&pkt[4], &img[off], take);
        CHECK(exec_cmd(54u, PHON_OP_OTA_DATA, pkt, (uint16_t)(4u + take), rsp, &rlen) == 0 &&
              rsp[7] == PHON_GATT_STATUS_OK, "Remaining OTA chunk accepted after drain");
        off += take;
    }

    (void)exec_cmd(55u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rsp[7] == PHON_GATT_STATUS_PENDING, "Finalize enters flush + verify");
    for (int t = 0; t < 32; ++t) {
        phon_ota_finalize_poll();
        if (phon_ota_finalize_status() != PHON_ERR_BUSY) { break; }
    }
    CHECK(exec_cmd(56u, PHON_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK, "Staged GATT OTA finalizes cleanly");
    phon_ota_set_require_signature(true);
}

static void test_smart_anc_and_fit_calib_0x21_0x24(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    CHECK(phon_bsp_init() == 0, "BSP init for Smart ANC");
    CHECK(phon_audio_router_init() == 0, "Audio router init for Smart ANC");
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* 0x22 GET_CFG default 24B */
    CHECK(exec_cmd(60u, PHON_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 1u + PHON_SMART_ANC_CFG_WIRE_BYTES &&
          rsp[8] == PHON_QUIET_MODE_AUTO && rsp[13] == 55u && rsp[18] == 0u && rsp[20] == 0u,
          "GET_CFG returns 24B default Smart ANC config");

    /* 0x21 SET_CFG validation + round-trip */
    uint8_t cfg[PHON_SMART_ANC_CFG_WIRE_BYTES];
    memcpy(cfg, &rsp[8], sizeof(cfg));
    CHECK(exec_cmd(61u, PHON_OP_SMART_ANC_SET_CFG, cfg, 23u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG, "SET_CFG rejects short payload");

    cfg[0] = 5u;
    CHECK(exec_cmd(62u, PHON_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG, "SET_CFG rejects invalid quiet_room_mode");

    cfg[0] = PHON_QUIET_MODE_MANUAL_GEEK;
    phon_wire_wr_le16(&cfg[1], 12000u);
    phon_wire_wr_le16(&cfg[3], 8000u);
    cfg[6] = PHON_WIND_MODE_MANUAL_CUT;
    cfg[8] = PHON_HOOD_MODE_ON;
    cfg[17] = PHON_TRANS_PROFILE_VOICE_BOOST;
    phon_wire_wr_le16(&cfg[18], 19661u);
    cfg[20] = 1u; cfg[22] = 4u; cfg[23] = 65u;
    CHECK(exec_cmd(63u, PHON_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 1u + PHON_SMART_ANC_CFG_WIRE_BYTES &&
          phon_wire_rd_le16(&rsp[9]) == 12000u && rsp[25] == PHON_TRANS_PROFILE_VOICE_BOOST,
          "SET_CFG round-trips Geek + VoiceBoost + SpeakToChat");

    /* 0x02 SET_ANC_MODE(ADAPTIVE, wind=1) preserves user quiet_room_mode & WIND_MANUAL_CUT */
    uint8_t anc_adapt[3] = {(uint8_t)PHON_ANC_ADAPTIVE, (uint8_t)PHON_ANC_DEPTH_DEEP, 1u};
    CHECK(exec_cmd(64u, PHON_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "SET_ANC_MODE ADAPTIVE");
    CHECK(exec_cmd(65u, PHON_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_QUIET_MODE_MANUAL_GEEK && rsp[14] == PHON_WIND_MODE_MANUAL_CUT,
          "ADAPTIVE preserves MANUAL_GEEK and WIND_MANUAL_CUT");

    /* Balanced & Deep quiet_room_mode also preserved across ANC mode switches + KV round-trip */
    cfg[0] = PHON_QUIET_MODE_BALANCED;
    cfg[6] = PHON_WIND_MODE_MANUAL_CUT;
    cfg[10] = 0u; /* anti_shock_en = 0 */
    cfg[20] = 1u; /* speak_to_chat_en = 1 */
    cfg[22] = 7u; /* speak_hold_s = 7 */
    CHECK(exec_cmd(65u, PHON_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0,
          "SET_CFG Balanced + ManualWind + SpeakToChat");
    CHECK(exec_cmd(65u, PHON_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "Re-enter ADAPTIVE");
    CHECK(exec_cmd(65u, PHON_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_QUIET_MODE_BALANCED && rsp[14] == PHON_WIND_MODE_MANUAL_CUT,
          "ADAPTIVE preserves BALANCED + WIND_MANUAL_CUT");

    phon_proto_kv_flush_now();
    (void)phon_smart_anc_init(); /* Reset RAM state to defaults (AUTO, speak=0) */
    phon_proto_restore_saved_configs();
    CHECK(exec_cmd(65u, PHON_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_QUIET_MODE_BALANCED &&
          rsp[14] == PHON_WIND_MODE_MANUAL_CUT &&
          rsp[18] == 0u &&
          rsp[28] == 1u &&
          rsp[30] == 7u,
          "Smart ANC config persists and restores cleanly from KV flash");

    /* 0x23 GET_TELEM 24B */
    CHECK(exec_cmd(66u, PHON_OP_SMART_ANC_GET_TELEM, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 1u + PHON_SMART_ANC_TELEM_WIRE_BYTES,
          "GET_TELEM returns 24B payload");

    /* 0x24 FIT_CALIB_CMD */
    uint8_t anc_off[3] = {(uint8_t)PHON_ANC_OFF, (uint8_t)PHON_ANC_DEPTH_DEEP, 0u};
    CHECK(exec_cmd(67u, PHON_OP_SET_ANC_MODE, anc_off, 3u, rsp, &rlen) == 0, "ANC_OFF");
    uint8_t fit_req[4] = {PHON_FIT_ACT_CAPTURE_REF, 1u, 40u, 0u};
    CHECK(exec_cmd(68u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 1u + PHON_FIT_CALIB_RSP_WIRE_BYTES &&
          rsp[8] == PHON_FIT_STATE_ANC_REQUIRED,
          "FIT_CALIB CAPTURE_REF requires ANC_ON (state=5)");

    CHECK(exec_cmd(69u, PHON_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "ANC ADAPTIVE ON");
    fit_req[0] = PHON_FIT_ACT_RUN_CHECK;
    CHECK(exec_cmd(70u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_FIT_STATE_REF_MISSING,
          "FIT_CALIB RUN_CHECK without reference returns REF_MISSING (state=6)");

    fit_req[0] = PHON_FIT_ACT_SET_COMP_CFG; fit_req[1] = 0u; fit_req[2] = 35u;
    CHECK(exec_cmd(71u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          (rsp[9] & PHON_FIT_RSP_FLAG_COMP_ENABLED) == 0u && rsp[10] == 35u,
          "FIT_CALIB SET_COMP_CFG updates comp_enabled & max_boost_db_x10");

    /* Smart ANC USB CLI sanity */
    char cli_out[256];
    CHECK(phon_usb_console_handle_command("anc smart qr quiet", cli_out, sizeof(cli_out)) == 0 &&
          strstr(cli_out, "SMART") != NULL, "CLI anc smart qr quiet");
    CHECK(phon_usb_console_handle_command("anc hum off", cli_out, sizeof(cli_out)) == 0 &&
          strstr(cli_out, "HUM en=0") != NULL, "CLI anc hum off");
    CHECK(phon_usb_console_handle_command("anc fit reset", cli_out, sizeof(cli_out)) == 0 &&
          strstr(cli_out, "FIT state=0") != NULL, "CLI anc fit reset");
}

static void pump_fit_probe_ms(uint32_t *now_ms, uint32_t total_ms, float l_scale, float r_scale)
{
    int16_t lr[960 * 2], lff[960], lfb[960], rff[960], rfb[960];
    uint32_t idx = 0u;
    for (uint32_t t = 0u; t < total_ms; t += 20u) {
        phon_fit_dsp_synth_probe_stereo(idx, PHON_SMART_ANC_FS_HZ, lr, 938u);
        idx += 938u;
        for (size_t i = 0u; i < 938u; i++) {
            lff[i] = 0; rff[i] = 0;
            lfb[i] = (int16_t)((float)lr[2u * i] * l_scale);
            rfb[i] = (int16_t)((float)lr[2u * i + 1u] * r_scale);
        }
        (void)phon_sim_anc_push_dma_4ch(lff, lfb, rff, rfb, 938u);
        *now_ms += 20u;
        phon_sim_set_uptime_ms(*now_ms);
        (void)phon_smart_anc_tick(*now_ms);
    }
}

static void test_smart_anc_dma_fit_hum_voice_and_speak(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    CHECK(phon_bsp_init() == 0 && phon_audio_router_init() == 0, "Init for Smart ANC DMA e2e");
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t anc_adapt[3] = {(uint8_t)PHON_ANC_ADAPTIVE, (uint8_t)PHON_ANC_DEPTH_DEEP, 1u};
    CHECK(exec_cmd(80u, PHON_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "ADAPTIVE ON");

    uint32_t now_ms = 100u;
    phon_sim_set_uptime_ms(now_ms);
    (void)phon_smart_anc_tick(now_ms);
    CHECK(phon_sim_anc_is_dma_enabled(), "DMA enabled during ANC_ADAPTIVE");

    /* 1. Hum Tracker (opt-in) locks onto 120 Hz tone + sets FB[5] overlay */
    CHECK(exec_cmd(79u, PHON_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0, "GET_CFG before hum");
    uint8_t hum_cfg[PHON_SMART_ANC_CFG_WIRE_BYTES];
    memcpy(hum_cfg, &rsp[8], sizeof(hum_cfg));
    hum_cfg[12] = 1u; /* opt-in hum_en = 1 */
    CHECK(exec_cmd(80u, PHON_OP_SMART_ANC_SET_CFG, hum_cfg, sizeof(hum_cfg), rsp, &rlen) == 0, "Enable hum_en");
    uint32_t hum_sample = 0u;
    int16_t hff[960], hfb[960];
    for (int i = 0; i < 40; i++) {
        const float w = 2.0f * 3.14159265f * 120.0f / (float)PHON_SMART_ANC_FS_HZ;
        for (size_t k = 0u; k < 938u; k++) {
            int16_t v = (int16_t)(4500.0f * sinf(w * (float)(hum_sample + k)));
            hff[k] = v; hfb[k] = (int16_t)(v / 4);
        }
        hum_sample += 938u;
        (void)phon_sim_anc_push_dma_4ch(hff, hfb, hff, hfb, 938u);
        now_ms += 20u;
        phon_sim_set_uptime_ms(now_ms);
        (void)phon_smart_anc_tick(now_ms);
    }
    CHECK(exec_cmd(81u, PHON_OP_SMART_ANC_GET_TELEM, NULL, 0u, rsp, &rlen) == 0, "GET_TELEM hum");
    uint16_t hum_hz = phon_wire_rd_le16(&rsp[16]);
    uint8_t flags = rsp[19];
    uint32_t dma_cnt = phon_wire_rd_le32(&rsp[28]);
    phon_anc_overlay_t ov;
    CHECK((flags & PHON_SMART_ANC_FLAG_HUM_ACTIVE) != 0u && hum_hz >= 110u && hum_hz <= 130u &&
          dma_cnt > 10000u && phon_sim_anc_get_overlay(&ov) && ov.fb_extra[0][0].enabled,
          "Hum tracker locked ~120 Hz and pushed FB[5] overlay");

    /* 2. Transparency Voice Boost & Custom Gain */
    uint8_t anc_trans[3] = {(uint8_t)PHON_ANC_TRANSPARENCY, (uint8_t)PHON_ANC_DEPTH_DEEP, 0u};
    CHECK(exec_cmd(82u, PHON_OP_SET_ANC_MODE, anc_trans, 3u, rsp, &rlen) == 0, "TRANS ON");
    CHECK(exec_cmd(83u, PHON_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0, "GET_CFG");
    uint8_t cfg[PHON_SMART_ANC_CFG_WIRE_BYTES];
    memcpy(cfg, &rsp[8], sizeof(cfg));
    cfg[17] = PHON_TRANS_PROFILE_VOICE_BOOST;
    CHECK(exec_cmd(84u, PHON_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0, "SET VOICE_BOOST");
    now_ms += 120u; phon_sim_set_uptime_ms(now_ms);
    (void)phon_smart_anc_tick(now_ms);
    uint16_t g_lff = 0u, g_lfb = 0u, g_rff = 0u, g_rfb = 0u;
    phon_sim_anc_get_channel_gains_q14(&g_lff, &g_lfb, &g_rff, &g_rfb);
    CHECK(g_lff == 19661u && phon_sim_anc_get_overlay(&ov) &&
          ov.trans_extra[0][0].enabled && ov.trans_extra[0][1].enabled && ov.trans_extra[0][2].enabled,
          "Transparency VOICE_BOOST sets 120% gain and TRANS[7..9] overlay");

    /* 3. Fit Calibration: CAPTURE_REF -> 80 ms mute + 80 ms pre-warm PREPARE -> RUN_CHECK -> per-ear PEQ */
    CHECK(exec_cmd(85u, PHON_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "Back to ADAPTIVE");
    now_ms += 20u; phon_sim_set_uptime_ms(now_ms);
    (void)phon_smart_anc_tick(now_ms);
    const uint32_t cue_writes_before_fit = phon_sim_audio_get_cue_write_count();
    uint8_t fit_req[4] = {PHON_FIT_ACT_CAPTURE_REF, 1u, 40u, 0u};
    CHECK(exec_cmd(86u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_FIT_STATE_CAPTURING_REF && phon_fit_calib_is_running(),
          "CAPTURE_REF started");
    now_ms += 60u; phon_sim_set_uptime_ms(now_ms);
    (void)phon_smart_anc_tick(now_ms);
    CHECK(phon_sim_audio_get_cue_write_count() == cue_writes_before_fit,
          "Fit PREPARE holds cue open for first 80 ms while A2DP/ANC settles");
    now_ms += 40u; phon_sim_set_uptime_ms(now_ms);
    (void)phon_smart_anc_tick(now_ms);
    CHECK(phon_sim_audio_get_cue_write_count() > cue_writes_before_fit,
          "Fit PREPARE pre-warms cue DAC with zero-PCM silence at t >= 80 ms");
    pump_fit_probe_ms(&now_ms, 1140u, 1.0f, 1.0f);
    fit_req[0] = PHON_FIT_ACT_GET_STATUS;
    CHECK(exec_cmd(87u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_FIT_STATE_READY && (rsp[9] & PHON_FIT_RSP_FLAG_REF_VALID) != 0u,
          "CAPTURE_REF finished READY with ref_valid");

    fit_req[0] = PHON_FIT_ACT_RUN_CHECK;
    CHECK(exec_cmd(88u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_FIT_STATE_CHECKING, "RUN_CHECK started");
    now_ms += 100u; phon_sim_set_uptime_ms(now_ms);
    (void)phon_smart_anc_tick(now_ms);
    pump_fit_probe_ms(&now_ms, 1140u, 0.45f, 1.0f);
    fit_req[0] = PHON_FIT_ACT_GET_STATUS;
    CHECK(exec_cmd(89u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == PHON_FIT_STATE_READY && rsp[11] < rsp[12] && rsp[18] > 0u && rsp[19] == 0u,
          "RUN_CHECK detects Left leak & applies asymmetric L>0 / R=0 Fit PEQ boost");
    float slot_l[5], slot_r[5];
    bool found_asym_fit_slot = false;
    for (uint8_t slot = 0u; slot < 64u; slot++) {
        if (phon_sim_eq_get_slot(slot, slot_l, slot_r) == 0 && slot_l[0] != slot_r[0]) {
            found_asym_fit_slot = true;
            break;
        }
    }
    CHECK(found_asym_fit_slot, "Hardware PEQ slot differs L vs R after asymmetric Fit compensation");

    /* 4. Speak-to-Chat temporary Transparency + media ducking + clean restore */
    cfg[20] = 1u; cfg[21] = 80u; cfg[22] = 2u; cfg[23] = 75u;
    CHECK(exec_cmd(90u, PHON_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0, "Enable Speak-to-Chat");
    int16_t z[64], voice[64];
    memset(z, 0, sizeof(z));
    for (size_t i = 0u; i < 64u; i++) {
        voice[i] = (int16_t)(8000.0f * sinf(2.0f * 3.14159265f * 250.0f * (float)i / 46875.0f));
    }
    for (int t = 0; t < 250; t += 20) {
        for (int c = 0; c < 14; c++) { (void)phon_sim_anc_push_dma_4ch(z, voice, z, voice, 64u); }
        now_ms += 20u; phon_sim_set_uptime_ms(now_ms);
        (void)phon_smart_anc_tick(now_ms);
    }
    CHECK(phon_anc_get_mode() == PHON_ANC_TRANSPARENCY && phon_sim_audio_get_media_duck_pct() == 75u,
          "Speak-to-Chat switched to Transparency + 75% media duck");
    for (int t = 0; t < 2400; t += 20) {
        for (int c = 0; c < 14; c++) { (void)phon_sim_anc_push_dma_4ch(z, z, z, z, 64u); }
        now_ms += 20u; phon_sim_set_uptime_ms(now_ms);
        (void)phon_smart_anc_tick(now_ms);
    }
    CHECK(phon_anc_get_mode() == PHON_ANC_ADAPTIVE && phon_sim_audio_get_media_duck_pct() == 0u,
          "Speak-to-Chat restored ANC_ADAPTIVE + 0% duck after 2s hold");

    /* 5. Studio PEQ (0x14) + Fit Calibration (0x24) + Driver Comp (0x13) compose without clobber */
    uint8_t studio_req[13u + PHON_GATT_PEQ_WIRE_BAND_BYTES];
    memset(studio_req, 0, sizeof(studio_req));
    studio_req[0]  = PHON_PEQ_STUDIO_ACT_LIVE_DELTA_APPLY;
    studio_req[1]  = PHON_PEQ_STUDIO_REQ_APPLY_PREAMP;
    studio_req[12] = 1u; /* 1 user band at slot 0 */
    uint32_t pre_bits = 0u, fc_bits = 0u, q_bits = 0u, g_bits = 0u;
    const float pre_v = -3.0f, fc_v = 1000.0f, q_v = 1.4f, g_v = 6.0f;
    memcpy(&pre_bits, &pre_v, 4u);
    memcpy(&fc_bits,  &fc_v,  4u);
    memcpy(&q_bits,   &q_v,   4u);
    memcpy(&g_bits,   &g_v,   4u);
    phon_wire_wr_le32(&studio_req[4], pre_bits);
    phon_wire_wr_le32(&studio_req[8], pre_bits);
    uint8_t *wb = &studio_req[13];
    wb[0] = 0u; wb[1] = PHON_PEQ_CH_BOTH; wb[2] = 1u; wb[3] = PHON_BIQUAD_PEAKING;
    phon_wire_wr_le32(&wb[4], fc_bits);
    phon_wire_wr_le32(&wb[8], q_bits);
    phon_wire_wr_le32(&wb[12], g_bits);
    CHECK(exec_cmd(91u, PHON_OP_PEQ_STUDIO_CMD, studio_req, sizeof(studio_req), rsp, &rlen) == 0,
          "Apply 0x14 Studio user band +6 dB @ 1kHz");
    float st_sos_before[5];
    memcpy(st_sos_before, phon_peq_get_slots_l()[0], sizeof(st_sos_before));
    CHECK(st_sos_before[0] > 1.01f && st_sos_before[1] != 0.0f,
          "Studio user band compiled in slot 0");

    /* Trigger Fit Comp update via 0x24 SET_COMP_CFG -> must preserve Studio slot 0 & preamp */
    fit_req[0] = PHON_FIT_ACT_SET_COMP_CFG; fit_req[1] = 1u; fit_req[2] = 40u;
    CHECK(exec_cmd(92u, PHON_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0, "Re-apply Fit Comp");
    float pl_chk = 0.0f, pr_chk = 0.0f;
    const float base_gain = phon_driver_curve_global_gain_db();
    (void)phon_peq_get_preamp(&pl_chk, &pr_chk);
    CHECK(memcmp(st_sos_before, phon_peq_get_slots_l()[0], sizeof(st_sos_before)) == 0 &&
          fabsf(pl_chk - (-3.0f + base_gain)) < 1.0e-4f,
          "Fit Comp update preserves Studio PEQ bands and (-3 + Base) preamp");

    /* Toggle 0x13 Driver Comp OFF while Studio active -> syncs Studio Base layer cleanly */
    uint8_t comp_off = 0u;
    CHECK(exec_cmd(93u, PHON_OP_PEQ_DRIVER_COMP_TOGGLE, &comp_off, 1u, rsp, &rlen) == 0 &&
          memcmp(st_sos_before, phon_peq_get_slots_l()[0], sizeof(st_sos_before)) == 0,
          "0x13 Driver Comp OFF syncs Studio Base layer without wiping user band");
    (void)phon_peq_get_preamp(&pl_chk, &pr_chk);
    CHECK(fabsf(pl_chk - (-3.0f)) < 1.0e-4f,
          "0x13 Driver Comp OFF preserves exact -3 dB user preamp");

    /* #273 regression (a): AUTO_PREAMP + APPLY_PREAMP(-5.0) + +5 dB peak must NOT double-count to -10 dB */
    studio_req[1] = PHON_PEQ_STUDIO_REQ_REPLACE_ALL |
                    PHON_PEQ_STUDIO_REQ_AUTO_PREAMP |
                    PHON_PEQ_STUDIO_REQ_APPLY_PREAMP;
    const float pre_dup = -5.0f, g_five = 5.0f;
    memcpy(&pre_bits, &pre_dup, 4u);
    memcpy(&g_bits,   &g_five,  4u);
    phon_wire_wr_le32(&studio_req[4], pre_bits);
    phon_wire_wr_le32(&studio_req[8], pre_bits);
    phon_wire_wr_le32(&wb[12], g_bits);
    CHECK(exec_cmd(97u, PHON_OP_PEQ_STUDIO_CMD, studio_req, sizeof(studio_req), rsp, &rlen) == 0,
          "Apply 0x14 Studio +5 dB peak with AUTO_PREAMP + APPLY_PREAMP(-5.0)");
    uint8_t get_st[1] = {PHON_PEQ_STUDIO_ACT_GET_STATE};
    CHECK(exec_cmd(98u, PHON_OP_PEQ_STUDIO_CMD, get_st, 1u, rsp, &rlen) == 0,
          "GET_STATE after AUTO_PREAMP + APPLY_PREAMP");
    uint32_t wl_bits = phon_wire_rd_le32(&rsp[12]);
    float wire_pre_l = 0.0f;
    memcpy(&wire_pre_l, &wl_bits, 4u);
    (void)phon_peq_get_preamp(&pl_chk, &pr_chk);
    CHECK(fabsf(wire_pre_l - (-5.0f)) < 0.25f && fabsf(pl_chk - (-5.0f)) < 0.25f,
          "AUTO_PREAMP clears manual_preamp so +5 dB peak yields ~-5 dB (no -10 dB double-count)");

    /* #273/#291 regression (b): Flat EQ with BASE enabled + AUTO_PREAMP reports 0.0 dB wire & HW preamp */
    uint8_t comp_on = 1u;
    CHECK(exec_cmd(99u, PHON_OP_PEQ_DRIVER_COMP_TOGGLE, &comp_on, 1u, rsp, &rlen) == 0,
          "Re-enable 0x13 Driver Comp (mode-5 BASE 0.0 dB)");
    uint8_t rst_flat[1] = {PHON_PEQ_STUDIO_ACT_RESET_FLAT};
    CHECK(exec_cmd(100u, PHON_OP_PEQ_STUDIO_CMD, rst_flat, 1u, rsp, &rlen) == 0,
          "RESET_FLAT with BASE enabled");
    CHECK(exec_cmd(101u, PHON_OP_PEQ_STUDIO_CMD, get_st, 1u, rsp, &rlen) == 0,
          "GET_STATE on flat EQ with BASE enabled");
    wl_bits = phon_wire_rd_le32(&rsp[12]);
    memcpy(&wire_pre_l, &wl_bits, 4u);
    (void)phon_peq_get_preamp(&pl_chk, &pr_chk);
    CHECK(fabsf(wire_pre_l) < 1.0e-4f && fabsf(pl_chk - base_gain) < 1.0e-4f,
          "GET_STATE reports 0.0 dB on flat EQ and hardware DSP matches BASE gain");

    /* 6. Convolver 0x16 auto-load default preset on enable & built-in presets [0x05, 0..2] */
    uint8_t conv_en[4] = {PHON_CONV_ACT_SET_PARAMS, 1u, 65u, 0u};
    CHECK(exec_cmd(94u, PHON_OP_CONVOLVER_CMD, conv_en, 4u, rsp, &rlen) == 0 &&
          rsp[8] == 1u && rsp[9] == 2u && phon_wire_rd_le16(&rsp[12]) == 256u,
          "0x16 SET_PARAMS(en=1) auto-loads 256-tap Studio Nearfield when taps==0");
    uint8_t conv_p1[2] = {0x05u, 1u};
    CHECK(exec_cmd(95u, PHON_OP_CONVOLVER_CMD, conv_p1, 2u, rsp, &rlen) == 0 &&
          rsp[8] == 1u && rsp[9] == 2u && phon_wire_rd_le16(&rsp[12]) == 384u,
          "0x16 [0x05, 1] loads 384-tap Warm Mastering Room preset");
    uint8_t conv_clr[1] = {PHON_CONV_ACT_CLEAR_IR};
    CHECK(exec_cmd(96u, PHON_OP_CONVOLVER_CMD, conv_clr, 1u, rsp, &rlen) == 0 &&
          rsp[8] == 0u && phon_wire_rd_le16(&rsp[12]) == 0u,
          "0x16 [0x05] 1-byte CLEAR_IR clears loaded taps");
}

static void write_f32_le(uint8_t *dst, float v)
{
    uint32_t bits = 0u;
    memcpy(&bits, &v, sizeof(bits));
    phon_wire_wr_le32(dst, bits);
}

static float read_f32_le(const uint8_t *src)
{
    uint32_t bits = phon_wire_rd_le32(src);
    float v = 0.0f;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static void test_peq_studio_get_bands_and_persist_0x14(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    CHECK(phon_bsp_init() == 0 && phon_audio_router_init() == 0, "Init for 0x14 GET_BANDS & persist");
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* Invalid GET_BANDS length rejected */
    uint8_t bad_get[1] = {PHON_PEQ_STUDIO_ACT_GET_BANDS};
    CHECK(exec_cmd(110u, PHON_OP_PEQ_STUDIO_CMD, bad_get, 1u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG, "0x14 GET_BANDS rejects plen != 2");

    /* Apply 32 bands (20 with REPLACE_ALL + 12 appended) covering legacy/USER/AUTOEQ/EMULATION */
    uint8_t req[13u + 20u * PHON_GATT_PEQ_WIRE_BAND_BYTES];
    memset(req, 0, sizeof(req));
    req[0] = PHON_PEQ_STUDIO_ACT_LIVE_DELTA_APPLY;
    req[1] = PHON_PEQ_STUDIO_REQ_AUTO_PREAMP | PHON_PEQ_STUDIO_REQ_REPLACE_ALL;
    req[12] = 20u;
    for (uint8_t i = 0u; i < 20u; i++) {
        uint8_t *b = &req[13u + (uint16_t)i * PHON_GATT_PEQ_WIRE_BAND_BYTES];
        b[0] = i;
        b[1] = (i == 3u) ? PHON_PEQ_CH_LEFT : PHON_PEQ_CH_BOTH;
        if (i == 0u)      { b[2] = 0x01u; } /* legacy USER enabled */
        else if (i == 1u) { b[2] = (uint8_t)(0x01u | (PHON_PEQ_STUDIO_LAYER_TAG_USER << 4u)); }
        else if (i == 2u) { b[2] = (uint8_t)(0x01u | (PHON_PEQ_STUDIO_LAYER_TAG_AUTOEQ << 4u)); }
        else if (i == 3u) { b[2] = (uint8_t)(0x01u | (PHON_PEQ_STUDIO_LAYER_TAG_EMULATION << 4u)); }
        else if (i == 4u) { b[2] = (uint8_t)(0x00u | (PHON_PEQ_STUDIO_LAYER_TAG_EMULATION << 4u)); }
        else              { b[2] = (uint8_t)(0x01u | (PHON_PEQ_STUDIO_LAYER_TAG_USER << 4u)); }
        b[3] = (uint8_t)PHON_BIQUAD_PEAKING;
        write_f32_le(&b[4], 60.0f + (float)i * 50.0f);
        write_f32_le(&b[8], 1.2f);
        write_f32_le(&b[12], 1.5f);
    }
    CHECK(exec_cmd(111u, PHON_OP_PEQ_STUDIO_CMD, req, sizeof(req), rsp, &rlen) == 0,
          "0x14 LIVE_DELTA_APPLY batch 1 (20 bands)");

    /* Save first 20 bands, then add unsaved band & verify REVERT_SAVED still works live */
    uint8_t save_cmd[1] = {PHON_PEQ_STUDIO_ACT_SAVE_TO_FLASH};
    CHECK(exec_cmd(112u, PHON_OP_PEQ_STUDIO_CMD, save_cmd, 1u, rsp, &rlen) == 0, "SAVE 20 bands");

    uint8_t req2[13u + 12u * PHON_GATT_PEQ_WIRE_BAND_BYTES];
    memset(req2, 0, sizeof(req2));
    req2[0] = PHON_PEQ_STUDIO_ACT_LIVE_DELTA_APPLY;
    req2[1] = PHON_PEQ_STUDIO_REQ_AUTO_PREAMP;
    req2[12] = 12u;
    for (uint8_t i = 0u; i < 12u; i++) {
        uint8_t *b = &req2[13u + (uint16_t)i * PHON_GATT_PEQ_WIRE_BAND_BYTES];
        b[0] = (uint8_t)(20u + i);
        b[1] = PHON_PEQ_CH_BOTH;
        b[2] = (uint8_t)(0x01u | (PHON_PEQ_STUDIO_LAYER_TAG_AUTOEQ << 4u));
        b[3] = (uint8_t)PHON_BIQUAD_PEAKING;
        write_f32_le(&b[4], 1500.0f + (float)i * 100.0f);
        write_f32_le(&b[8], 1.4f);
        write_f32_le(&b[12], -1.0f);
    }
    CHECK(exec_cmd(113u, PHON_OP_PEQ_STUDIO_CMD, req2, sizeof(req2), rsp, &rlen) == 0,
          "0x14 LIVE_DELTA_APPLY batch 2 (+12 unsaved bands = 32 total)");

    /* REVERT_SAVED restores back to 20 bands before flush */
    uint8_t rev_cmd[1] = {PHON_PEQ_STUDIO_ACT_REVERT_SAVED};
    CHECK(exec_cmd(114u, PHON_OP_PEQ_STUDIO_CMD, rev_cmd, 1u, rsp, &rlen) == 0, "REVERT_SAVED");
    uint8_t get_b[2] = {PHON_PEQ_STUDIO_ACT_GET_BANDS, 0u};
    CHECK(exec_cmd(115u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 && rsp[8] == 20u,
          "REVERT_SAVED still restores saved 20 bands during live editing");

    /* Re-apply batch 2 (+12 unsaved bands -> 32 total, dirty=1) and verify chunked GET_BANDS */
    CHECK(exec_cmd(116u, PHON_OP_PEQ_STUDIO_CMD, req2, sizeof(req2), rsp, &rlen) == 0,
          "Re-apply +12 unsaved bands (32 total)");
    get_b[1] = 0u;
    CHECK(exec_cmd(117u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 &&
          rsp[8] == 32u && rsp[9] == 0u && rsp[10] == 28u &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 1u + 4u + 28u * PHON_GATT_PEQ_WIRE_BAND_BYTES,
          "GET_BANDS chunk 0 returns 28 of 32 bands");
    const uint8_t *b0 = &rsp[12u + 0u * 16u];
    const uint8_t *b1 = &rsp[12u + 1u * 16u];
    const uint8_t *b2 = &rsp[12u + 2u * 16u];
    const uint8_t *b3 = &rsp[12u + 3u * 16u];
    const uint8_t *b4 = &rsp[12u + 4u * 16u];
    CHECK(b0[0] == 0u && b0[2] == 0x11u &&
          b1[0] == 1u && b1[2] == 0x11u &&
          b2[0] == 2u && b2[2] == 0x21u &&
          b3[0] == 3u && b3[1] == PHON_PEQ_CH_LEFT && b3[2] == 0x31u &&
          fabsf(read_f32_le(&b3[4]) - 210.0f) < 1.0e-3f &&
          b4[0] == 4u && b4[2] == 0x30u,
          "GET_BANDS preserves legacy->USER, USER, AUTOEQ, EMULATION(en/dis) tags & fields");

    get_b[1] = 28u;
    CHECK(exec_cmd(118u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 &&
          rsp[8] == 32u && rsp[9] == 28u && rsp[10] == 4u &&
          rsp[12u] == 28u && rsp[12u + 2u] == 0x21u && rsp[12u + 3u * 16u] == 31u,
          "GET_BANDS chunk 1 returns tail 4 bands (slots 28..31)");
    get_b[1] = 32u;
    CHECK(exec_cmd(119u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 &&
          rsp[8] == 32u && rsp[9] == 32u && rsp[10] == 0u,
          "GET_BANDS past end returns chunk_count=0");

    /* phon_proto_kv_flush_now() auto-commits unsaved live edits on graceful power-off */
    phon_proto_kv_flush_now();
    phon_gatt_router_reset();
    phon_proto_restore_saved_configs();
    get_b[1] = 0u;
    CHECK(exec_cmd(120u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 &&
          rsp[8] == 32u && rsp[10] == 28u &&
          rsp[12u + 2u * 16u + 2u] == 0x21u &&
          rsp[12u + 3u * 16u + 2u] == 0x31u &&
          rsp[12u + 4u * 16u + 2u] == 0x30u,
          "phon_proto_kv_flush_now auto-commits unsaved bands & layer tags across reboot");

    /* 0x13 Stock Base toggle persists across reboot without losing bands */
    uint8_t comp_off = 0u;
    CHECK(exec_cmd(121u, PHON_OP_PEQ_DRIVER_COMP_TOGGLE, &comp_off, 1u, rsp, &rlen) == 0 &&
          rsp[8] == 0u, "0x13 toggle Base OFF");
    phon_proto_kv_flush_now();
    phon_gatt_router_reset();
    phon_proto_restore_saved_configs();
    uint8_t get_st[1] = {PHON_PEQ_STUDIO_ACT_GET_STATE};
    CHECK(exec_cmd(122u, PHON_OP_PEQ_STUDIO_CMD, get_st, 1u, rsp, &rlen) == 0 &&
          (rsp[8] & PHON_PEQ_STUDIO_RSP_FACTORY_COMP) == 0u,
          "0x13 Base OFF persists across reboot");
    CHECK(exec_cmd(123u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 && rsp[8] == 32u,
          "All 32 Studio bands remain intact after 0x13 Base toggle persist");

    /* 0x14 RESET_FLAT persists across reboot */
    uint8_t rst_flat[1] = {PHON_PEQ_STUDIO_ACT_RESET_FLAT};
    CHECK(exec_cmd(124u, PHON_OP_PEQ_STUDIO_CMD, rst_flat, 1u, rsp, &rlen) == 0 &&
          (rsp[10] & PHON_PEQ_STUDIO_RSP_DIRTY) == 0u,
          "RESET_FLAT commits clean saved state");
    phon_proto_kv_flush_now();
    phon_gatt_router_reset();
    phon_proto_restore_saved_configs();
    CHECK(exec_cmd(125u, PHON_OP_PEQ_STUDIO_CMD, get_b, 2u, rsp, &rlen) == 0 &&
          rsp[8] == 0u && rsp[10] == 0u,
          "RESET_FLAT persists 0 bands across reboot");
}

static void test_stage2_kv_anc_cues_ota_busy_abort_and_a2dp_notify(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_gatt_router_reset();
    CHECK(phon_bt_audio_mgr_init(NULL, NULL) == 0, "init bt_audio_mgr");

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* 1. ANC (0x02) + Cues (0x42) persist across KV flush & simulated reboot */
    uint8_t anc_req[3] = { (uint8_t)PHON_ANC_TRANSPARENCY, (uint8_t)PHON_ANC_DEPTH_MODERATE, 1u };
    CHECK(exec_cmd(201u, PHON_OP_SET_ANC_MODE, anc_req, 3u, rsp, &rlen) == 0, "0x02 SET_ANC");
    uint8_t cue_req[PHON_CUE_CONFIG_WIRE_BYTES] = { 1u, 72u, 0xA5u, 0x00u, 0x00u, 0x00u };
    CHECK(exec_cmd(202u, PHON_OP_SET_CUE_CONFIG, cue_req, sizeof(cue_req), rsp, &rlen) == 0, "0x42 SET_CUES");
    phon_proto_kv_flush_now();

    phon_anc_mgr_init();
    phon_cues_set_config(false, 10u, 0u);
    phon_gatt_router_reset();
    phon_proto_restore_saved_configs();

    CHECK(exec_cmd(203u, PHON_OP_GET_DEVICE_STATE, NULL, 0u, rsp, &rlen) == 0, "0x01 GET_STATE post-restore");
    CHECK(rsp[7u + 15u] == (uint8_t)PHON_ANC_TRANSPARENCY &&
          rsp[7u + 16u] == (uint8_t)PHON_ANC_DEPTH_MODERATE &&
          rsp[7u + 17u] == 1u,
          "ANC config restored from KV across reboot");
    CHECK(exec_cmd(204u, PHON_OP_GET_CUE_CONFIG, NULL, 0u, rsp, &rlen) == 0, "0x43 GET_CUES post-restore");
    CHECK(rsp[8] == 1u && rsp[9] == 72u && phon_wire_rd_le32(&rsp[10]) == 0xA5u,
          "Cue config restored from KV across reboot");

    /* 2. A2DP format change emits AUDIO_MODE (0x04) telemetry */
    uint8_t evt_id = 0u;
    uint8_t evt_pl[16];
    uint32_t evt_cnt0 = 0u, evt_cnt1 = 0u;
    (void)phon_sim_gatt_get_last_telemetry(&evt_id, evt_pl, sizeof(evt_pl), &evt_cnt0);
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_FORMAT, ((uint32_t)PHON_CODEC_AAC << 24u) | 48000u);
    uint16_t evt_len = phon_sim_gatt_get_last_telemetry(&evt_id, evt_pl, sizeof(evt_pl), &evt_cnt1);
    CHECK(evt_cnt1 > evt_cnt0 && evt_id == 0x04u && evt_len == 6u &&
          evt_pl[1] == (uint8_t)PHON_CODEC_AAC &&
          phon_wire_rd_le32(&evt_pl[2]) == 48000u,
          "A2DP format update emits 0x04 telemetry");

    /* 3. OTA busy rejects mutating opcodes while allowing reads; 0x30 {0xAB} aborts cleanly */
    uint8_t ota_begin_pl[39];
    memset(ota_begin_pl, 0, sizeof(ota_begin_pl));
    phon_wire_wr_le32(&ota_begin_pl[0], 4096u);
    phon_wire_wr_le16(&ota_begin_pl[4], 0x1234u);
    (void)exec_cmd(205u, PHON_OP_OTA_BEGIN, ota_begin_pl, 39u, rsp, &rlen);
    CHECK(phon_gatt_ota_is_busy(), "OTA prepare marks router busy");

    uint8_t anc_block[3] = { (uint8_t)PHON_ANC_OFF, (uint8_t)PHON_ANC_DEPTH_MILD, 0u };
    CHECK(exec_cmd(206u, PHON_OP_SET_ANC_MODE, anc_block, 3u, rsp, &rlen) != 0 &&
          rsp[7] == (uint8_t)PHON_GATT_STATUS_ERR_STATE,
          "0x02 rejected with ERR_STATE while OTA busy");
    CHECK(exec_cmd(207u, PHON_OP_GET_DEVICE_STATE, NULL, 0u, rsp, &rlen) == 0,
          "0x01 read still permitted while OTA busy");

    uint8_t ota_abort_pl[1] = { 0xABu };
    CHECK(exec_cmd(208u, PHON_OP_OTA_BEGIN, ota_abort_pl, 1u, rsp, &rlen) == 0,
          "0x30 {0xAB} cooperative abort succeeds");
    CHECK(!phon_gatt_ota_is_busy(), "OTA abort clears busy state");
    CHECK(exec_cmd(209u, PHON_OP_SET_ANC_MODE, anc_block, 3u, rsp, &rlen) == 0,
          "0x02 permitted again after cooperative OTA abort");
}

static void test_device_name_0x06(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const char *def_name = bd->bt_name_classic;

    /* 1. GET default device name */
    CHECK(exec_cmd(210u, PHON_OP_DEVICE_NAME, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK,
          "0x06 GET default name succeeds");
    const uint16_t def_len = phon_wire_rd_le16(&rsp[5]) - 1u;
    CHECK(def_len == strlen(def_name) &&
          memcmp(&rsp[8], def_name, def_len) == 0,
          "0x06 GET returns board default name");

    /* 2. SET trimmed UTF-8 name */
    const char *raw_name = "  Studio S40 \xD0\x9C  ";
    const char *expected = "Studio S40 \xD0\x9C";
    CHECK(exec_cmd(211u, PHON_OP_DEVICE_NAME,
                   (const uint8_t *)raw_name, (uint16_t)strlen(raw_name),
                   rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK,
          "0x06 SET trimmed UTF-8 name succeeds");
    const uint16_t set_len = phon_wire_rd_le16(&rsp[5]) - 1u;
    CHECK(set_len == strlen(expected) &&
          memcmp(&rsp[8], expected, set_len) == 0,
          "0x06 SET echoes trimmed active UTF-8 name");

    /* 3. Reject empty/whitespace, control byte, and >28-byte payload */
    const char *spaces = "   ";
    CHECK(exec_cmd(212u, PHON_OP_DEVICE_NAME, (const uint8_t *)spaces, 3u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x06 rejects whitespace-only name");
    const uint8_t ctrl[4] = { 'A', 'B', 0x07u, 'C' };
    CHECK(exec_cmd(213u, PHON_OP_DEVICE_NAME, ctrl, 4u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x06 rejects control byte");
    uint8_t too_long[PHON_DEVICE_NAME_MAX_BYTES + 1u];
    memset(too_long, 'X', sizeof(too_long));
    CHECK(exec_cmd(214u, PHON_OP_DEVICE_NAME, too_long, (uint16_t)sizeof(too_long), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x06 rejects >28B name");

    /* 4. Flush to Flash KV, simulate reboot reset, and verify restore */
    phon_proto_kv_flush_now();
    CHECK(phon_hal_bt_set_device_name(def_name) == PHON_OK,
          "reset RAM name to default before KV reload");
    CHECK(strcmp(phon_hal_bt_get_device_name(), def_name) == 0,
          "RAM name reset to default before KV load");
    phon_proto_restore_saved_device_name();
    CHECK(exec_cmd(215u, PHON_OP_DEVICE_NAME, NULL, 0u, rsp, &rlen) == 0 &&
          phon_wire_rd_le16(&rsp[5]) - 1u == strlen(expected) &&
          memcmp(&rsp[8], expected, strlen(expected)) == 0,
          "0x06 name persists in Flash KV across reboot");
}

static void test_build_info_0x07(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(5u);
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t extra = 0x01u;
    CHECK(exec_cmd(220u, PHON_OP_GET_BUILD_INFO, &extra, 1u, rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x07 rejects non-empty payload");

    CHECK(exec_cmd(221u, PHON_OP_GET_BUILD_INFO, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK,
          "0x07 GET_BUILD_INFO succeeds");
    const uint8_t expected_bflags =
        (uint8_t)((PHON_BUILD_IS_RELEASE ? PHON_BUILD_FLAG_RELEASE : 0u) |
                  (PHON_BUILD_IS_DIRTY ? PHON_BUILD_FLAG_DIRTY : 0u));
    CHECK(rsp[8] == (uint8_t)PHON_BUILD_VER_MAJOR &&
          rsp[9] == (uint8_t)PHON_BUILD_VER_MINOR &&
          rsp[10] == (uint8_t)PHON_BUILD_VER_PATCH &&
          rsp[11] == expected_bflags &&
          rsp[12] == 1u &&
          rsp[13] == PHON_BANK_FLAG_BANK1_VALID &&
          phon_wire_rd_le16(&rsp[14]) == 5u &&
          phon_wire_rd_le16(&rsp[16]) == 0u,
          "0x07 fixed build & bank status header matches");

    const uint8_t ver_len = rsp[18];
    size_t exp_ver_len = strlen(PHON_BUILD_STR);
    if (exp_ver_len > PHON_BUILD_STR_MAX_BYTES) { exp_ver_len = PHON_BUILD_STR_MAX_BYTES; }
    CHECK(ver_len == exp_ver_len &&
          memcmp(&rsp[19], PHON_BUILD_STR, ver_len) == 0,
          "0x07 returns compiled build string");

    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint8_t model_len = rsp[19u + ver_len];
    CHECK(model_len == strlen(bd->model_name) &&
          memcmp(&rsp[20u + ver_len], bd->model_name, model_len) == 0,
          "0x07 returns board model name");

    CHECK(exec_cmd(222u, PHON_OP_GET_DEVICE_STATE, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[8] == (uint8_t)PHON_BUILD_VER_MAJOR &&
          rsp[9] == (uint8_t)PHON_BUILD_VER_MINOR &&
          rsp[10] == (uint8_t)PHON_BUILD_VER_PATCH,
          "0x01 GET_DEVICE_STATE emits PHON_FW_VER_*");

    /* Verify 0x07 and 0x38 are allowed while OTA is busy */
    uint8_t ota_begin_pl[39];
    memset(ota_begin_pl, 0, sizeof(ota_begin_pl));
    phon_wire_wr_le32(&ota_begin_pl[0], 4096u);
    phon_wire_wr_le16(&ota_begin_pl[4], 0x1234u);
    (void)exec_cmd(223u, PHON_OP_OTA_BEGIN, ota_begin_pl, sizeof(ota_begin_pl), rsp, &rlen);
    CHECK(phon_gatt_ota_is_busy(), "OTA busy armed");
    CHECK(exec_cmd(224u, PHON_OP_GET_BUILD_INFO, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK,
          "0x07 allowed while OTA busy");
    uint8_t log_req[4] = { 0u, 0u, 64u, 0u };
    CHECK(exec_cmd(225u, PHON_OP_READ_DEVICE_LOGS, log_req, sizeof(log_req), rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK,
          "0x38 allowed while OTA busy");
    uint8_t ota_abort[1] = { 0xABu };
    CHECK(exec_cmd(226u, PHON_OP_OTA_BEGIN, ota_abort, 1u, rsp, &rlen) == 0, "OTA abort");
}

static void test_switch_bank_0x37(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(3u);
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* Reject malformed args & empty passive bank */
    uint8_t bad_short[4] = { 2u, 'B', 'N', 'K' };
    CHECK(exec_cmd(230u, PHON_OP_SWITCH_BANK, bad_short, sizeof(bad_short), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x37 rejects short payload");

    uint8_t bad_bank[5] = { 3u, 'B', 'N', 'K', '!' };
    CHECK(exec_cmd(231u, PHON_OP_SWITCH_BANK, bad_bank, sizeof(bad_bank), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x37 rejects invalid bank index 3");

    uint8_t bad_magic[5] = { 2u, 'B', 'A', 'D', '!' };
    CHECK(exec_cmd(232u, PHON_OP_SWITCH_BANK, bad_magic, sizeof(bad_magic), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x37 rejects invalid magic");

    uint8_t sw_b2[5] = { 2u, 'B', 'N', 'K', '!' };
    uint8_t sw_b1[5] = { 1u, 'B', 'N', 'K', '!' };
    CHECK(exec_cmd(233u, PHON_OP_SWITCH_BANK, sw_b2, sizeof(sw_b2), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_STATE,
          "0x37 rejects switching to empty Bank 2");

    /* Flash valid firmware into Bank 2 (seq = 4) and confirm it */
    static uint8_t img[4608];
    for (size_t i = 0u; i < sizeof(img); ++i) { img[i] = (uint8_t)(i * 17u + 3u); }
    uint8_t sha[32];
    phon_sha256_compute(img, sizeof(img), sha);
    phon_ota_set_require_signature(false);
    CHECK(phon_ota_begin(sizeof(img), phon_crc16_xmodem(img, sizeof(img)), sha, NULL) == PHON_OK &&
          phon_ota_write_chunk(0u, img, sizeof(img)) == PHON_OK &&
          phon_ota_finalize_and_arm_tentative() == PHON_OK,
          "Stage valid Bank 2 image");
    phon_ota_set_require_signature(true);

    phon_sim_flash_select_bank_like_uboot();
    CHECK(phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE, "Booted into Bank 2");
    CHECK(phon_tentative_early_boot_guard() == PHON_OK, "Early boot guard armed");
    CHECK(exec_cmd(234u, PHON_OP_SWITCH_BANK, sw_b1, sizeof(sw_b1), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_STATE,
          "0x37 rejected while tentative boot is pending");
    CHECK(phon_tentative_confirm_running_bank() == PHON_OK, "Confirm Bank 2");

    /* Same-bank switch is a safe no-op with zero reboots */
    const uint32_t reboots0 = phon_sim_get_reboot_count();
    CHECK(exec_cmd(235u, PHON_OP_SWITCH_BANK, sw_b2, sizeof(sw_b2), rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK &&
          phon_sim_get_reboot_count() == reboots0,
          "0x37 to active Bank 2 is a safe no-op");

    /* Switch Bank 2 (seq=4) -> Bank 1 (seq=5), non-destructive */
    CHECK(exec_cmd(236u, PHON_OP_SWITCH_BANK, sw_b1, sizeof(sw_b1), rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK &&
          phon_sim_get_reboot_count() == reboots0 + 1u &&
          phon_ota_get_active_bank_base() == PHON_FLASH_BANK1_BASE,
          "0x37 switches Bank 2 -> Bank 1 and reboots");

    phon_h1000_hdr_t h1, h2;
    CHECK(phon_ota_read_and_validate_h1000(PHON_FLASH_BANK1_BASE, &h1) && h1.seq == 5u &&
          phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, &h2) && h2.seq == 4u,
          "Both Bank 1 (seq=5) and Bank 2 (seq=4) remain 100% valid");
    CHECK(exec_cmd(237u, PHON_OP_GET_BUILD_INFO, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[12] == 1u &&
          rsp[13] == (PHON_BANK_FLAG_BANK1_VALID | PHON_BANK_FLAG_BANK2_VALID) &&
          phon_wire_rd_le16(&rsp[14]) == 5u &&
          phon_wire_rd_le16(&rsp[16]) == 4u,
          "0x07 reports Bank 1 active, both valid, seq 5 & 4");

    /* Switch back Bank 1 (seq=5) -> Bank 2 (seq=6), non-destructive */
    CHECK(exec_cmd(238u, PHON_OP_SWITCH_BANK, sw_b2, sizeof(sw_b2), rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK &&
          phon_sim_get_reboot_count() == reboots0 + 2u &&
          phon_ota_get_active_bank_base() == PHON_FLASH_BANK2_BASE,
          "0x37 switches back Bank 1 -> Bank 2 and reboots");
    CHECK(phon_ota_read_and_validate_h1000(PHON_FLASH_BANK1_BASE, &h1) && h1.seq == 5u &&
          phon_ota_read_and_validate_h1000(PHON_FLASH_BANK2_BASE, &h2) && h2.seq == 6u,
          "Both Bank 1 (seq=5) and Bank 2 (seq=6) remain 100% valid after switchback");
}

static void test_read_device_logs_0x38(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_gatt_router_reset();
    (void)phon_usb_console_init();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t bad_arg[1] = { 0u };
    CHECK(exec_cmd(240u, PHON_OP_READ_DEVICE_LOGS, bad_arg, sizeof(bad_arg), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x38 rejects invalid arg length");

    phon_sim_set_uptime_ms(12345u);
    phon_log("alpha line\n");
    phon_sim_advance_ms(678u);
    phon_log("[+00013.023] already_ts\n");
    phon_log("[00013.023] zero_ts\n");
    phon_log("beta line\n");

    char assembled[4096];
    uint32_t off = 0u;
    uint16_t expected_total = 0u;
    for (unsigned page = 0u; page < 32u; ++page) {
        uint8_t req[4];
        phon_wire_wr_le16(&req[0], (uint16_t)off);
        phon_wire_wr_le16(&req[2], 24u);
        CHECK(exec_cmd(241u, PHON_OP_READ_DEVICE_LOGS, req, sizeof(req), rsp, &rlen) == 0 &&
              rsp[7] == PHON_GATT_STATUS_OK,
              "0x38 paginated read succeeds");
        const uint16_t total = phon_wire_rd_le16(&rsp[8]);
        const uint16_t slice = phon_wire_rd_le16(&rsp[10]);
        if (page == 0u) { expected_total = total; }
        CHECK(total == expected_total && total > 0u, "0x38 total remains stable across pages");
        CHECK(off + slice <= sizeof(assembled) - 1u, "0x38 fits assembled buffer");
        if (slice == 0u) { break; }
        memcpy(&assembled[off], &rsp[12], slice);
        off += slice;
        if (off >= total) { break; }
    }
    assembled[off] = '\0';
    CHECK(off == expected_total, "0x38 reassembled full log snapshot");
    CHECK(strstr(assembled, "[00012.345] alpha line\n") != NULL &&
          strstr(assembled, "[+00013.023] already_ts\n") != NULL &&
          strstr(assembled, "[00013.023] zero_ts\n") != NULL &&
          strstr(assembled, "[00013.023] beta line\n") != NULL &&
          strstr(assembled, "] [+") == NULL &&
          strstr(assembled, "] [0") == NULL,
          "0x38 timestamps added once at start-of-line without double prefixing");

    /* Snapshot read must not advance g_log_read_pos */
    char ring_drain[512];
    const size_t drained = phon_usb_console_read_log_ring(ring_drain, sizeof(ring_drain));
    CHECK(drained == expected_total &&
          memcmp(ring_drain, assembled, drained) == 0,
          "0x38 snapshot does not consume USB console read cursor");

    /* Ring wrap-around safety (> 4096 bytes) */
    for (unsigned i = 0u; i < 160u; ++i) {
        phon_sim_advance_ms(5u);
        phon_log("wrap-%04u-payload-0123456789abcdef\n", i);
    }
    off = 0u;
    expected_total = 0u;
    for (unsigned page = 0u; page < 32u; ++page) {
        uint8_t req[4];
        phon_wire_wr_le16(&req[0], (uint16_t)off);
        phon_wire_wr_le16(&req[2], 502u);
        CHECK(exec_cmd(242u, PHON_OP_READ_DEVICE_LOGS, req, sizeof(req), rsp, &rlen) == 0 &&
              rsp[7] == PHON_GATT_STATUS_OK,
              "0x38 wrapped ring paginated read succeeds");
        const uint16_t total = phon_wire_rd_le16(&rsp[8]);
        const uint16_t slice = phon_wire_rd_le16(&rsp[10]);
        if (page == 0u) { expected_total = total; }
        CHECK(total == 4095u && total == expected_total, "4KB ring capped at 4095 live bytes");
        if (slice == 0u) { break; }
        memcpy(&assembled[off], &rsp[12], slice);
        off += slice;
        if (off >= total) { break; }
    }
    assembled[off] = '\0';
    CHECK(off == 4095u && strstr(assembled, "wrap-0159-payload-0123456789abcdef\n") != NULL,
          "0x38 wrapped ring preserves latest entries intact");

    uint8_t oob_req[4];
    phon_wire_wr_le16(&oob_req[0], 4095u);
    phon_wire_wr_le16(&oob_req[2], 128u);
    CHECK(exec_cmd(243u, PHON_OP_READ_DEVICE_LOGS, oob_req, sizeof(oob_req), rsp, &rlen) == 0 &&
          phon_wire_rd_le16(&rsp[8]) == 4095u && phon_wire_rd_le16(&rsp[10]) == 0u,
          "0x38 offset == total returns slice=0");
}

static void test_pnp_id_cfg_0x08(void)
{
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    phon_gatt_router_reset();

    uint8_t rsp[PHON_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* 1. Default GET returns spoof OFF + factory defaults */
    CHECK(exec_cmd(250u, PHON_OP_PNP_ID_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK &&
          rlen == PHON_GATT_OVERHEAD_SIZE + 1u + PHON_PNP_CFG_WIRE_BYTES &&
          rsp[8] == 0u && rsp[9] == PHON_BT_PNP_DEFAULT_SRC &&
          phon_wire_rd_le16(&rsp[10]) == PHON_BT_PNP_DEFAULT_VID &&
          phon_wire_rd_le16(&rsp[12]) == PHON_BT_PNP_DEFAULT_PID &&
          phon_wire_rd_le16(&rsp[14]) == PHON_BT_PNP_DEFAULT_VER,
          "0x08 GET default PnP ID (spoof OFF)");

    /* 2. Invalid lengths and invalid field values rejected */
    uint8_t bad_len[3] = { 1u, 1u, 0x4Cu };
    CHECK(exec_cmd(251u, PHON_OP_PNP_ID_CFG, bad_len, sizeof(bad_len), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x08 rejects invalid payload length");
    uint8_t bad_src[PHON_PNP_CFG_WIRE_BYTES] = { 1u, 0x03u, 0x4Cu, 0x00u, 0x0Au, 0x20u, 0x00u, 0x01u };
    CHECK(exec_cmd(252u, PHON_OP_PNP_ID_CFG, bad_src, sizeof(bad_src), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x08 rejects invalid vendor_id_source");
    uint8_t bad_vid[PHON_PNP_CFG_WIRE_BYTES] = { 1u, 0x01u, 0xFFu, 0xFFu, 0x0Au, 0x20u, 0x00u, 0x01u };
    CHECK(exec_cmd(253u, PHON_OP_PNP_ID_CFG, bad_vid, sizeof(bad_vid), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_INVALID_ARG,
          "0x08 rejects 0xFFFF vendor_id");

    /* 3. SET Apple AirPods Max spoof (0x01 / 0x004C / 0x200A / 0x0100) + persist across reboot */
    uint8_t set_apple[PHON_PNP_CFG_WIRE_BYTES] = {
        1u, PHON_PNP_SRC_BT_SIG, 0x4Cu, 0x00u, 0x0Au, 0x20u, 0x00u, 0x01u
    };
    CHECK(exec_cmd(254u, PHON_OP_PNP_ID_CFG, set_apple, sizeof(set_apple), rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK &&
          rsp[8] == 1u && rsp[9] == PHON_PNP_SRC_BT_SIG &&
          phon_wire_rd_le16(&rsp[10]) == 0x004Cu &&
          phon_wire_rd_le16(&rsp[12]) == 0x200Au &&
          phon_wire_rd_le16(&rsp[14]) == 0x0100u,
          "0x08 SET Apple VID/PID spoof succeeds");

    phon_proto_kv_flush_now();
    phon_bt_pnp_cfg_t clear_ram = { false, PHON_BT_PNP_DEFAULT_SRC, PHON_BT_PNP_DEFAULT_VID,
                                    PHON_BT_PNP_DEFAULT_PID, PHON_BT_PNP_DEFAULT_VER };
    CHECK(phon_hal_bt_set_pnp_id(&clear_ram) == PHON_OK, "Reset RAM PnP before restore");
    phon_proto_restore_saved_pnp_id();
    CHECK(exec_cmd(255u, PHON_OP_PNP_ID_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[8] == 1u && rsp[9] == PHON_PNP_SRC_BT_SIG &&
          phon_wire_rd_le16(&rsp[10]) == 0x004Cu &&
          phon_wire_rd_le16(&rsp[12]) == 0x200Au &&
          phon_wire_rd_le16(&rsp[14]) == 0x0100u,
          "0x08 restored persisted PnP spoof from NOR KV");

    /* 4. OTA-busy allows GET (plen==0) and blocks SET (plen==8) */
    phon_gatt_ota_session_start(4096u);
    CHECK(exec_cmd(246u, PHON_OP_PNP_ID_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == PHON_GATT_STATUS_OK,
          "0x08 GET allowed while OTA busy");
    CHECK(exec_cmd(247u, PHON_OP_PNP_ID_CFG, set_apple, sizeof(set_apple), rsp, &rlen) != 0 &&
          rsp[7] == PHON_GATT_STATUS_ERR_STATE,
          "0x08 SET blocked while OTA busy");
    phon_gatt_ota_session_close();

    /* 5. Disable spoof restores factory defaults */
    uint8_t set_off[PHON_PNP_CFG_WIRE_BYTES] = { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };
    CHECK(exec_cmd(248u, PHON_OP_PNP_ID_CFG, set_off, sizeof(set_off), rsp, &rlen) == 0 &&
          rsp[8] == 0u && rsp[9] == PHON_BT_PNP_DEFAULT_SRC &&
          phon_wire_rd_le16(&rsp[10]) == PHON_BT_PNP_DEFAULT_VID &&
          phon_wire_rd_le16(&rsp[12]) == PHON_BT_PNP_DEFAULT_PID &&
          phon_wire_rd_le16(&rsp[14]) == PHON_BT_PNP_DEFAULT_VER,
          "0x08 SET enabled=0 restores default PnP ID");
}

int main(void)
{
    test_crc_and_error_framing();
    test_state_anc_audio_auracast_peq_and_cues();
    test_sliding_window_ota_and_crash_read();
    test_anc_factory_diagnostics();
    test_peq_unavailable_does_not_break_audio();
    test_get_capabilities_0x05();
    test_staged_gatt_ota_offload_and_backpressure();
    test_smart_anc_and_fit_calib_0x21_0x24();
    test_smart_anc_dma_fit_hum_voice_and_speak();
    test_peq_studio_get_bands_and_persist_0x14();
    test_stage2_kv_anc_cues_ota_busy_abort_and_a2dp_notify();
    test_device_name_0x06();
    test_build_info_0x07();
    test_switch_bank_0x37();
    test_read_device_logs_0x38();
    test_pnp_id_cfg_0x08();
    printf("PASS: test_gatt_proto\n");
    return 0;
}
