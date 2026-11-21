/*
 * Unit Tests: S40 BLE GATT v1 Wire Codec, Dispatcher, 0x42/0x43 Cue Config & OTA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/bsp/board.h"
#include "s40/hal/types.h"
#include "s40/hal/flash_layout.h"
#include "s40/proto/gatt_router.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/crash_store.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_anc.h"
#include "s40/services/smart_sleep.h"
#include "s40/services/usb_console.h"
#include "s40/sim/sim_harness.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern size_t s40_sim_anc_push_dma_4ch(const int16_t *lff, const int16_t *lfb,
                                       const int16_t *rff, const int16_t *rfb, size_t frames);
extern size_t s40_sim_anc_feed_synth_4ch(size_t frames, int16_t amp, float freq_hz);
extern void   s40_sim_anc_get_channel_gains_q14(uint16_t *lff, uint16_t *lfb,
                                                uint16_t *rff, uint16_t *rfb);
extern bool   s40_sim_anc_get_drc(uint16_t *threshold_10b, uint8_t *ratio);
extern bool   s40_sim_anc_get_overlay(s40_anc_overlay_t *out);
extern bool   s40_sim_anc_is_dma_enabled(void);
extern uint8_t s40_sim_audio_get_media_duck_pct(void);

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
    s40_wire_wr_le32(p, u);
}

static int exec_cmd(uint8_t seq, uint8_t op, const uint8_t *pl, uint16_t plen,
                    uint8_t *rsp, uint16_t *rsp_len)
{
    uint8_t req[S40_GATT_MAX_FRAME_SIZE];
    int flen = s40_gatt_build_frame(seq, op, pl, plen, req, sizeof(req));
    CHECK(flen > 0, "Build GATT frame");
    *rsp_len = S40_GATT_MAX_FRAME_SIZE;
    return s40_gatt_handle_packet(req, (uint16_t)flen, rsp, rsp_len);
}

static void test_crc_and_error_framing(void)
{
    const uint8_t vec[] = "123456789";
    CHECK(s40_crc16_ccitt(vec, 9u) == 0x29B1u, "CRC16-CCITT('123456789') == 0x29B1");

    uint8_t f[16];
    CHECK(s40_gatt_build_frame(1u, S40_OP_GET_DEVICE_STATE, NULL, 0u, f, sizeof(f)) == 9,
          "GET_DEVICE_STATE frame == 9 bytes");
    CHECK(f[7] == 0x23u && f[8] == 0x01u, "GET_DEVICE_STATE seq=1 CRC == 0x0123 LE");

    uint8_t rsp[64];
    uint16_t rlen = sizeof(rsp);
    f[8] ^= 0xFFu;
    CHECK(s40_gatt_handle_packet(f, 9u, rsp, &rlen) != 0, "Corrupted CRC rejected");
    CHECK(rsp[4] == (uint8_t)(S40_OP_GET_DEVICE_STATE | S40_GATT_OP_RSP_FLAG) &&
          rsp[7] == S40_GATT_STATUS_ERR_BAD_CRC, "ERR_BAD_CRC returned");

    rlen = sizeof(rsp);
    CHECK(exec_cmd(2u, 0x7Eu, NULL, 0u, rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_UNKNOWN_OP, "Unknown opcode -> 0x05");
}

static void test_state_anc_audio_auracast_peq_and_cues(void)
{
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(3u);
    s40_sim_icm_configure_chip(S40_IMU_WHOAMI_ICM42607P, 37, -1);
    CHECK(s40_bsp_init() == 0, "BSP init");
    CHECK(s40_audio_router_init() == 0, "Audio router init");
    CHECK(s40_smart_sleep_init(NULL) == 0, "Smart sleep init");
    s40_gatt_router_reset();
    CHECK(s40_bt_audio_mgr_init(s40_gatt_handle_packet, s40_gatt_handle_ota_stream) == 0, "BT init");

    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* 0x01 GET_DEVICE_STATE (1B status + 24B snapshot = 25B payload -> 34B frame) */
    CHECK(exec_cmd(1u, S40_OP_GET_DEVICE_STATE, NULL, 0u, rsp, &rlen) == 0, "GET_DEVICE_STATE");
    CHECK(rlen == (S40_GATT_OVERHEAD_SIZE + 1u + S40_DEVICE_STATE_WIRE_BYTES), "24B wire snapshot");
    CHECK(rsp[7] == S40_GATT_STATUS_OK && rsp[11] == 1u, "Bank 1 active");

    /* 0x02 SET_ANC_MODE (+ ANC mode-change audio cues across all 4 modes) */
    uint8_t anc_pl[3] = {(uint8_t)S40_ANC_ON, (uint8_t)S40_ANC_DEPTH_MODERATE, 1u};
    CHECK(exec_cmd(2u, S40_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0, "SET_ANC_MODE ON");
    uint16_t fade = 0u, wind = 0u;
    CHECK(s40_sim_anc_get_sdk_mode(&fade, &wind, NULL) == 2u &&
          fade == S40_ANC_GAIN_Q14_MODERATE && wind == S40_ANC_GAIN_Q14_MODERATE,
          "HAL ANC received MODERATE fade + wind Q14");
    CHECK(s40_cues_get_last_played() == S40_CUE_ANC_ON, "GATT 0x02 played S40_CUE_ANC_ON");

    uint32_t writes_before_same = s40_sim_audio_get_cue_write_count();
    anc_pl[1] = (uint8_t)S40_ANC_DEPTH_DEEP;
    CHECK(exec_cmd(2u, S40_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          s40_sim_audio_get_cue_write_count() == writes_before_same,
          "Same ANC mode depth update does not replay ANC cue");

    anc_pl[0] = (uint8_t)S40_ANC_TRANSPARENCY;
    CHECK(exec_cmd(2u, S40_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          s40_cues_get_last_played() == S40_CUE_ANC_TRANSPARENCY,
          "GATT 0x02 played S40_CUE_ANC_TRANSPARENCY");

    anc_pl[0] = (uint8_t)S40_ANC_ADAPTIVE;
    CHECK(exec_cmd(2u, S40_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          s40_cues_get_last_played() == S40_CUE_ANC_ADAPTIVE,
          "GATT 0x02 played S40_CUE_ANC_ADAPTIVE");

    anc_pl[0] = (uint8_t)S40_ANC_OFF;
    CHECK(exec_cmd(2u, S40_OP_SET_ANC_MODE, anc_pl, 3u, rsp, &rlen) == 0 &&
          s40_cues_get_last_played() == S40_CUE_ANC_OFF,
          "GATT 0x02 played S40_CUE_ANC_OFF");

    /* 0x03 SET_AUDIO_MODE + 0x04 AURACAST_CONTROL */
    uint8_t mode_cis = (uint8_t)S40_AUDIO_MODE_LE_UNICAST_CIS;
    CHECK(exec_cmd(3u, S40_OP_SET_AUDIO_MODE, &mode_cis, 1u, rsp, &rlen) == 0, "SET_AUDIO_MODE CIS");
    CHECK(s40_cues_get_last_played() == S40_CUE_MODE_LE_AUDIO, "Played MODE_LE_AUDIO cue");

    s40_bt_auracast_inject_source(0x123456u, -48, true, "Airport Gate B12");
    uint8_t get_src = (uint8_t)S40_AURACAST_ACT_GET_SOURCES;
    CHECK(exec_cmd(4u, S40_OP_AURACAST_CONTROL, &get_src, 1u, rsp, &rlen) == 0, "GET_SOURCES");
    CHECK(rsp[8] == 1u && s40_wire_rd_le32(&rsp[9]) == 0x123456u, "Discovered source serialized");

    uint8_t join_pl[22] = {(uint8_t)S40_AURACAST_ACT_JOIN, 0x56u, 0x34u, 0x12u, 0x00u, 1u};
    memset(&join_pl[6], 0xAA, 16u);
    CHECK(exec_cmd(5u, S40_OP_AURACAST_CONTROL, join_pl, sizeof(join_pl), rsp, &rlen) == 0, "JOIN");
    bool enc = false;
    CHECK(s40_sim_bt_get_auracast_joined_id(&enc, NULL) == 0x123456u && enc, "Auracast encrypted BIG joined");

    /* 0x10..0x13 64-Band Float PEQ -> s40_hal_eq_push_slots */
    uint8_t pre[8];
    wr_f32_le(&pre[0], -3.5f); wr_f32_le(&pre[4], -3.5f);
    CHECK(exec_cmd(6u, S40_OP_PEQ_SET_PREAMP, pre, 8u, rsp, &rlen) == 0, "PEQ_SET_PREAMP");

    uint8_t comp_off = 0u;
    CHECK(exec_cmd(7u, S40_OP_PEQ_DRIVER_COMP_TOGGLE, &comp_off, 1u, rsp, &rlen) == 0, "COMP_OFF");

    uint8_t batch[1u + S40_GATT_PEQ_WIRE_BAND_BYTES];
    batch[0] = 1u; batch[1] = 0u; batch[2] = S40_PEQ_CH_BOTH; batch[3] = 1u; batch[4] = S40_BIQUAD_PEAKING;
    wr_f32_le(&batch[5], 2000.0f); wr_f32_le(&batch[9], 1.0f); wr_f32_le(&batch[13], 4.5f);
    CHECK(exec_cmd(8u, S40_OP_PEQ_SET_BANDS_BATCH, batch, sizeof(batch), rsp, &rlen) == 0, "PEQ_BATCH");
    uint8_t requested_rate[4];
    s40_sim_eq_set_output_rate(48000u);
    s40_wire_wr_le32(requested_rate, 96000u);
    CHECK(exec_cmd(9u, S40_OP_PEQ_COMMIT, requested_rate, sizeof(requested_rate), rsp, &rlen) == 0 &&
          s40_wire_rd_le32(&rsp[8]) == 48000u && s40_peq_get_sample_rate() == 48000u,
          "PEQ coefficients and response use the negotiated render rate");
    s40_wire_wr_le32(requested_rate, 1000u);
    CHECK(exec_cmd(9u, S40_OP_PEQ_COMMIT, requested_rate, sizeof(requested_rate), rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG, "PEQ rejects an out-of-range requested rate");
    s40_sim_eq_set_output_rate(0u);
    float pl = 0.0f, pr = 0.0f;
    CHECK(s40_sim_eq_get_pushed_count(&pl, &pr) == 64u && pl < -3.4f, "Pushed 64 SOS slots + preamp");

    /* 0x42 SET_CUE_CONFIG & 0x43 GET_CUE_CONFIG */
    CHECK(exec_cmd(10u, S40_OP_GET_CUE_CONFIG, NULL, 0u, rsp, &rlen) == 0, "GET_CUE_CONFIG default");
    CHECK(rsp[8] == 1u && rsp[9] == 60u && s40_wire_rd_le32(&rsp[10]) == 0x0000FFFFu,
          "Default cue config: enabled=1 vol=60 mask=0xFFFF");

    uint8_t bad_cue[6] = {1u, 101u, 0xFFu, 0xFFu, 0u, 0u};
    CHECK(exec_cmd(11u, S40_OP_SET_CUE_CONFIG, bad_cue, 6u, rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG, "vol_pct=101 rejected");

    uint8_t custom_cue[6] = {1u, 80u, 0x01u, 0x00u, 0x00u, 0x00u}; /* Only cue 1 enabled */
    CHECK(exec_cmd(12u, S40_OP_SET_CUE_CONFIG, custom_cue, 6u, rsp, &rlen) == 0, "SET_CUE_CONFIG");
    uint32_t before = s40_sim_audio_get_cue_write_count();
    uint32_t played_before = s40_cues_get_played_count();
    CHECK(s40_cues_play(S40_CUE_ANC_ON, false) == 0 &&
          s40_sim_audio_get_cue_write_count() == before &&
          s40_cues_get_played_count() == played_before, "Masked-out cue 6 suppressed");
    CHECK(s40_cues_play(S40_CUE_POWER_ON, false) == 0 &&
          s40_sim_audio_get_cue_write_count() > before &&
          s40_cues_get_played_count() == played_before + 1u, "Enabled cue 1 rendered");
}

static void test_sliding_window_ota_and_crash_read(void)
{
    uint32_t regs[16] = {0xDEAD0001u};
    CHECK(s40_crash_record_save(regs, 0x04002222u, 0x04003333u, 0x10u) == 0, "Save crash");

    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    CHECK(exec_cmd(20u, S40_OP_READ_CRASH_DUMP, NULL, 0u, rsp, &rlen) == 0, "READ_CRASH_DUMP");
    CHECK(s40_wire_rd_le16(&rsp[8]) == 128u && s40_wire_rd_le16(&rsp[10]) == 128u, "128B crash dump");

    static uint8_t img[5000];
    for (size_t i = 0u; i < sizeof(img); i++) { img[i] = (uint8_t)(i ^ 0x5Cu); }
    uint8_t begin_pl[39];
    s40_wire_wr_le32(&begin_pl[0], sizeof(img));
    s40_wire_wr_le16(&begin_pl[4], s40_crc16_xmodem(img, sizeof(img)));
    begin_pl[6] = 0u;
    s40_sha256_compute(img, sizeof(img), &begin_pl[7]);

    uint8_t *flash = s40_sim_flash_raw_ptr();
    memset(&flash[S40_FLASH_BANK2_BASE], 0xA5, S40_FLASH_BANK_HDR_SIZE);
    uint8_t old_header[S40_FLASH_BANK_HDR_SIZE];
    memcpy(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header));
    const uint32_t erase_before = s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE);
    (void)exec_cmd(21u, S40_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u && rsp[7] == S40_GATT_STATUS_PENDING,
          "Unsigned OTA is queued for signature validation");
    uint8_t early_data[5] = {0u, 0u, 0u, 0u, 0x5Au};
    CHECK(exec_cmd(22u, S40_OP_OTA_DATA, early_data, sizeof(early_data), rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_STATE, "OTA data rejected before preparation");
    (void)exec_cmd(23u, S40_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen);
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u && rsp[7] == S40_GATT_STATUS_PENDING &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Pending preparation leaves the passive header intact");
    s40_gatt_ota_prepare_poll();
    CHECK(exec_cmd(24u, S40_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Unsigned OTA rejected before erasing the passive bank");
    uint8_t signed_pl[103];
    memcpy(signed_pl, begin_pl, sizeof(begin_pl));
    signed_pl[6] = 1u;
    memset(&signed_pl[39], 0x5A, 64u);
    (void)exec_cmd(25u, S40_OP_OTA_BEGIN, signed_pl, sizeof(signed_pl), rsp, &rlen);
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u && rsp[7] == S40_GATT_STATUS_PENDING,
          "Signed manifest is queued for signature validation");
    s40_gatt_ota_prepare_poll();
    CHECK(exec_cmd(26u, S40_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Invalid signed manifest rejected before erasing the passive bank");
    /* Explicit simulator-only opt-out while exercising the transport. */
    s40_ota_set_require_signature(false);
    (void)exec_cmd(27u, S40_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u && rsp[7] == S40_GATT_STATUS_PENDING &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before &&
          memcmp(old_header, &flash[S40_FLASH_BANK2_BASE], sizeof(old_header)) == 0,
          "Valid OTA is queued without erasing");
    s40_gatt_ota_prepare_poll();
    CHECK(exec_cmd(28u, S40_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == S40_GATT_STATUS_OK && rlen == S40_GATT_OVERHEAD_SIZE + 5u &&
          s40_wire_rd_le16(&rsp[8]) == S40_GATT_OTA_WINDOW_BYTES &&
          s40_wire_rd_le16(&rsp[10]) == S40_GATT_OTA_MAX_CHUNK_BYTES &&
          s40_sim_flash_get_erase_count(S40_FLASH_BANK2_BASE) == erase_before + 1u,
          "Prepared OTA reports its transport limits");
    uint32_t n0 = 0u, n1 = 0u;
    (void)s40_gatt_get_last_notification(NULL, 0u, &n0);
    for (size_t off = 0u; off < sizeof(img); off += 500u) {
        CHECK(s40_gatt_handle_ota_stream(&img[off], 500u) == 0, "OTA stream 500B");
    }
    uint8_t nbuf[32];
    (void)s40_gatt_get_last_notification(nbuf, sizeof(nbuf), &n1);
    CHECK((n1 - n0) == 2u && nbuf[7] == S40_EVT_OTA_WINDOW_ACK && nbuf[13] == 100u,
          "Emitted 4KB window ACK + final 100% ACK");
    (void)exec_cmd(29u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 29u &&
          rsp[7] == S40_GATT_STATUS_PENDING, "OTA_FINALIZE starts asynchronously");
    CHECK(!s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL),
          "Pending finalize has not committed the passive bank");
    (void)exec_cmd(30u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u && rsp[3] == 30u &&
          rsp[7] == S40_GATT_STATUS_PENDING, "Repeated finalize remains pending");
    s40_ota_finalize_poll();
    CHECK(s40_ota_finalize_status() == S40_ERR_BUSY &&
          !s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL),
          "Partial readback leaves the passive bank uncommitted");
    for (unsigned i = 0u; i < 1024u && s40_ota_finalize_status() == S40_ERR_BUSY; ++i) {
        s40_ota_finalize_poll();
    }
    CHECK(s40_ota_finalize_status() == S40_OK, "Finalize completes within the poll bound");
    CHECK(exec_cmd(31u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == S40_GATT_OVERHEAD_SIZE + 5u && rsp[3] == 31u &&
          rsp[7] == S40_GATT_STATUS_OK && s40_wire_rd_le32(&rsp[8]) == sizeof(img),
          "Completed finalize reports the written offset");
    CHECK(s40_ota_read_and_validate_h1000(S40_FLASH_BANK2_BASE, NULL),
          "Finalize commits the passive bank after polling");
}

static void test_peq_unavailable_does_not_break_audio(void)
{
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(1u);
    s40_sim_eq_set_unavailable(true);
    CHECK(s40_bsp_init() == S40_OK, "BSP init without PEQ backend");
    CHECK(s40_audio_router_init() == S40_OK, "Audio starts without PEQ backend");
    CHECK(s40_audio_router_open_stream(S40_STREAM_A2DP, 48000u, 24u) == S40_OK,
          "A2DP route remains available without PEQ backend");
    s40_gatt_router_reset();
    CHECK(s40_bt_audio_mgr_init(s40_gatt_handle_packet, s40_gatt_handle_ota_stream) == S40_OK,
          "Bluetooth manager initialized for idle PEQ diagnostic");

    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen;
    CHECK(exec_cmd(1u, S40_OP_PEQ_COMMIT, NULL, 0u, rsp, &rlen) != S40_OK &&
          rsp[7] == S40_GATT_STATUS_ERR_HW_FAIL, "Unsupported PEQ commit reports failure");
    const bool original = s40_peq_get_driver_comp_enabled();
    const uint8_t toggle = original ? 0u : 1u;
    CHECK(exec_cmd(2u, S40_OP_PEQ_DRIVER_COMP_TOGGLE, &toggle, 1u, rsp, &rlen) != S40_OK &&
          rsp[7] == S40_GATT_STATUS_ERR_HW_FAIL &&
          s40_peq_get_driver_comp_enabled() == original,
          "Unsupported compensation change leaves the previous staged state");
    CHECK(s40_cues_play(S40_CUE_POWER_ON, false) == S40_OK, "Cues work without PEQ backend");

    char response[512];
    CHECK(s40_usb_console_handle_command("peq selftest", response, sizeof(response)) == S40_ERR_NOSUP &&
          strstr(response, "PEQ selftest unavailable") != NULL,
          "Simulator does not claim a physical EQ test passed");
}

static void test_anc_factory_diagnostics(void)
{
    s40_sim_flash_reset_with_bank1(1u);
    CHECK(s40_anc_mgr_init() == S40_OK, "ANC manager initialized");

    /* A 988-byte factory record crosses multiple diagnostic read chunks. */
    uint8_t *coeff = s40_sim_flash_raw_ptr() + S40_FLASH_ANCIF1_ADDR;
    memset(coeff, 0, 988u);
    s40_wire_wr_le32(coeff, 984u);
    s40_wire_wr_le16(coeff + 6, 0x98c1u);
    s40_wire_wr_le16(coeff + 8, 978u);
    memcpy(coeff + 10, "ANCCOEF01\0", 10u);
    s40_wire_wr_le16(coeff + 20, 0x00a4u);
    s40_wire_wr_le16(coeff + 22, 1u);
    for (size_t i = 24u; i < 988u; ++i) {
        coeff[i] = (uint8_t)i;
    }
    s40_wire_wr_le16(coeff + 4, s40_crc16_xmodem(coeff + 6, 982u));
    CHECK(s40_anc_verify_coeff_partition(coeff, 988u) == S40_OK, "Whole-record coefficient oracle");

    s40_anc_diag_t diag;
    s40_anc_get_diagnostics(&diag);
    CHECK(diag.gains_result == S40_OK && diag.coefficients_result == S40_OK &&
          !diag.backend_ready, "ANC diagnostics show valid factory data and unavailable hardware");
    CHECK(diag.gains_vfs.result == S40_ERR_NOSUP &&
          diag.coefficients_vfs.result == S40_ERR_NOSUP,
          "Host simulation reports that the SDK resource mapping is unavailable");
    CHECK(diag.gains_db.result == S40_ERR_NOSUP &&
          diag.coefficients_db.result == S40_ERR_NOSUP,
          "Host simulation reports that the SDK ANC database is unavailable");
    char response[512];
    CHECK(s40_usb_console_handle_command("anc diag", response, sizeof(response)) == S40_OK &&
          strstr(response, "ANC vfs gain rc=-95") != NULL &&
          strstr(response, "ANC vfs coeff rc=-95") != NULL &&
          strstr(response, "ANC db gain rc=-95") != NULL &&
          strstr(response, "coeff rc=-95") != NULL,
          "ANC console diagnostic reports both SDK resource and database results");
    coeff[987] ^= 1u;
    s40_anc_get_diagnostics(&diag);
    CHECK(diag.coefficients_result == S40_ERR_CRC,
          "ANC diagnostics detect corruption after multiple read chunks");
    CHECK(diag.coefficients_db.result == S40_ERR_CRC,
          "ANC database is not entered after coefficient CRC failure");
    coeff[987] ^= 1u;
    s40_wire_wr_le32(coeff, UINT32_MAX);
    CHECK(s40_anc_verify_coeff_partition(coeff, 988u) == S40_ERR_ARG,
          "Reject wrapped coefficient length before reading the payload");
    s40_wire_wr_le32(coeff, 984u);
    uint8_t *gains = s40_sim_flash_raw_ptr() + S40_FLASH_ANCIF_ADDR;
    gains[25] ^= 1u;
    s40_anc_get_diagnostics(&diag);
    CHECK(diag.gains_result == S40_ERR_CRC && diag.gains_db.result == S40_ERR_CRC,
          "ANC database rechecks factory gains after manager initialization");
}

static void test_get_capabilities_0x05(void)
{
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    CHECK(exec_cmd(40u, S40_OP_GET_CAPABILITIES, NULL, 0u, rsp, &rlen) == 0,
          "GET_CAPABILITIES succeeds");
    CHECK(rlen == S40_GATT_OVERHEAD_SIZE + 1u + S40_CAPABILITIES_WIRE_BYTES &&
          rsp[7] == S40_GATT_STATUS_OK, "GET_CAPABILITIES 16B payload length");
    CHECK(s40_wire_rd_le16(&rsp[8]) == S40_OPENFW_MODEL_ID_S40 &&
          rsp[10] == S40_OPENFW_HW_REV &&
          rsp[11] == S40_OPENFW_MAX_PEQ_BANDS &&
          rsp[12] == S40_OPENFW_FACTORY_PEQ_BANDS &&
          rsp[13] == S40_OPENFW_ANC_DEPTH_LEVELS &&
          rsp[14] == S40_S40_SUPPORTED_CODECS &&
          rsp[15] == 0u,
          "GET_CAPABILITIES header fields match S40 OpenFW spec");
    const uint64_t feats = (uint64_t)s40_wire_rd_le32(&rsp[16]) |
                           ((uint64_t)s40_wire_rd_le32(&rsp[20]) << 32);
    CHECK(feats == S40_S40_FEATURE_FLAGS, "GET_CAPABILITIES feature_flags match");
    CHECK((feats & S40_CAP_FEAT_ANC_ADAPTIVE) != 0ULL &&
          (feats & S40_CAP_FEAT_ANC_WIND_CANCEL) != 0ULL &&
          (feats & S40_CAP_FEAT_QUIET_ROOM_ANC) != 0ULL &&
          (feats & S40_CAP_FEAT_TRANSPARENCY_PROFILES) != 0ULL,
          "Smart ANC v2 capability bits enabled");
    uint8_t extra = 1u;
    CHECK(exec_cmd(41u, S40_OP_GET_CAPABILITIES, &extra, 1u, rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG, "GET_CAPABILITIES rejects payload");
}

static void test_staged_gatt_ota_offload_and_backpressure(void)
{
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(1u);
    s40_gatt_router_reset();
    s40_ota_set_require_signature(false);

    static uint8_t img[9000];
    for (size_t i = 0u; i < sizeof(img); ++i) { img[i] = (uint8_t)((i * 7u) ^ 0x3Au); }
    uint8_t begin_pl[39];
    s40_wire_wr_le32(&begin_pl[0], sizeof(img));
    s40_wire_wr_le16(&begin_pl[4], s40_crc16_xmodem(img, sizeof(img)));
    begin_pl[6] = 0u;
    s40_sha256_compute(img, sizeof(img), &begin_pl[7]);

    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    (void)exec_cmd(50u, S40_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen);
    CHECK(rsp[7] == S40_GATT_STATUS_PENDING, "Staged OTA begin queued");
    s40_gatt_ota_prepare_poll();
    CHECK(exec_cmd(51u, S40_OP_OTA_BEGIN, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == S40_GATT_STATUS_OK, "Staged OTA begin acked");

    uint32_t off = 0u;
    uint8_t pkt[4u + 256u];
    while (off < 8192u) {
        const uint32_t take = (8192u - off > 256u) ? 256u : (8192u - off);
        s40_wire_wr_le32(&pkt[0], off);
        memcpy(&pkt[4], &img[off], take);
        CHECK(exec_cmd(52u, S40_OP_OTA_DATA, pkt, (uint16_t)(4u + take), rsp, &rlen) == 0 &&
              rsp[7] == S40_GATT_STATUS_OK, "Stage first 8KB chunk in RAM");
        off += take;
    }
    const uint8_t *flash = s40_sim_flash_raw_ptr();
    CHECK(flash[S40_FLASH_BANK2_BASE + S40_FLASH_BANK_HDR_SIZE] == 0xFFu,
          "OTA_DATA did not write NOR directly in ATT callback");

    const uint32_t probe = 256u;
    s40_wire_wr_le32(&pkt[0], off);
    memcpy(&pkt[4], &img[off], probe);
    CHECK(exec_cmd(53u, S40_OP_OTA_DATA, pkt, (uint16_t)(4u + probe), rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_PENDING, "Stage full returns 0x0A pending");

    s40_gatt_ota_prepare_poll();
    CHECK(memcmp(&flash[S40_FLASH_BANK2_BASE + S40_FLASH_BANK_HDR_SIZE], img, 2048u) == 0,
          "app_core poll drained staged OTA slice to passive NOR");
    while (off < sizeof(img)) {
        const uint32_t take = ((uint32_t)sizeof(img) - off > 256u)
                                  ? 256u : ((uint32_t)sizeof(img) - off);
        s40_wire_wr_le32(&pkt[0], off);
        memcpy(&pkt[4], &img[off], take);
        CHECK(exec_cmd(54u, S40_OP_OTA_DATA, pkt, (uint16_t)(4u + take), rsp, &rlen) == 0 &&
              rsp[7] == S40_GATT_STATUS_OK, "Remaining OTA chunk accepted after drain");
        off += take;
    }

    (void)exec_cmd(55u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen);
    CHECK(rsp[7] == S40_GATT_STATUS_PENDING, "Finalize enters flush + verify");
    for (int t = 0; t < 32; ++t) {
        s40_ota_finalize_poll();
        if (s40_ota_finalize_status() != S40_ERR_BUSY) { break; }
    }
    CHECK(exec_cmd(56u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[7] == S40_GATT_STATUS_OK, "Staged GATT OTA finalizes cleanly");
    s40_ota_set_require_signature(true);
}

static void test_smart_anc_and_fit_calib_0x21_0x24(void)
{
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(1u);
    CHECK(s40_bsp_init() == 0, "BSP init for Smart ANC");
    CHECK(s40_audio_router_init() == 0, "Audio router init for Smart ANC");
    s40_gatt_router_reset();

    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;

    /* 0x22 GET_CFG default 24B */
    CHECK(exec_cmd(60u, S40_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == S40_GATT_OVERHEAD_SIZE + 1u + S40_SMART_ANC_CFG_WIRE_BYTES &&
          rsp[8] == S40_QUIET_MODE_AUTO && rsp[13] == 35u,
          "GET_CFG returns 24B default Smart ANC config");

    /* 0x21 SET_CFG validation + round-trip */
    uint8_t cfg[S40_SMART_ANC_CFG_WIRE_BYTES];
    memcpy(cfg, &rsp[8], sizeof(cfg));
    CHECK(exec_cmd(61u, S40_OP_SMART_ANC_SET_CFG, cfg, 23u, rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG, "SET_CFG rejects short payload");

    cfg[0] = 5u;
    CHECK(exec_cmd(62u, S40_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) != 0 &&
          rsp[7] == S40_GATT_STATUS_ERR_INVALID_ARG, "SET_CFG rejects invalid quiet_room_mode");

    cfg[0] = S40_QUIET_MODE_MANUAL_GEEK;
    s40_wire_wr_le16(&cfg[1], 12000u);
    s40_wire_wr_le16(&cfg[3], 8000u);
    cfg[6] = S40_WIND_MODE_MANUAL_CUT;
    cfg[8] = S40_HOOD_MODE_ON;
    cfg[17] = S40_TRANS_PROFILE_VOICE_BOOST;
    s40_wire_wr_le16(&cfg[18], 19661u);
    cfg[20] = 1u; cfg[22] = 4u; cfg[23] = 65u;
    CHECK(exec_cmd(63u, S40_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0 &&
          rlen == S40_GATT_OVERHEAD_SIZE + 1u + S40_SMART_ANC_CFG_WIRE_BYTES &&
          s40_wire_rd_le16(&rsp[9]) == 12000u && rsp[25] == S40_TRANS_PROFILE_VOICE_BOOST,
          "SET_CFG round-trips Geek + VoiceBoost + SpeakToChat");

    /* 0x02 SET_ANC_MODE(ADAPTIVE) switches quiet_room_mode back to AUTO */
    uint8_t anc_adapt[3] = {(uint8_t)S40_ANC_ADAPTIVE, (uint8_t)S40_ANC_DEPTH_DEEP, 1u};
    CHECK(exec_cmd(64u, S40_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "SET_ANC_MODE ADAPTIVE");
    CHECK(exec_cmd(65u, S40_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0 &&
          rsp[8] == S40_QUIET_MODE_AUTO, "ADAPTIVE switches quiet_room_mode to AUTO");

    /* 0x23 GET_TELEM 24B */
    CHECK(exec_cmd(66u, S40_OP_SMART_ANC_GET_TELEM, NULL, 0u, rsp, &rlen) == 0 &&
          rlen == S40_GATT_OVERHEAD_SIZE + 1u + S40_SMART_ANC_TELEM_WIRE_BYTES,
          "GET_TELEM returns 24B payload");

    /* 0x24 FIT_CALIB_CMD */
    uint8_t anc_off[3] = {(uint8_t)S40_ANC_OFF, (uint8_t)S40_ANC_DEPTH_DEEP, 0u};
    CHECK(exec_cmd(67u, S40_OP_SET_ANC_MODE, anc_off, 3u, rsp, &rlen) == 0, "ANC_OFF");
    uint8_t fit_req[4] = {S40_FIT_ACT_CAPTURE_REF, 1u, 40u, 0u};
    CHECK(exec_cmd(68u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rlen == S40_GATT_OVERHEAD_SIZE + 1u + S40_FIT_CALIB_RSP_WIRE_BYTES &&
          rsp[8] == S40_FIT_STATE_ANC_REQUIRED,
          "FIT_CALIB CAPTURE_REF requires ANC_ON (state=5)");

    CHECK(exec_cmd(69u, S40_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "ANC ADAPTIVE ON");
    fit_req[0] = S40_FIT_ACT_RUN_CHECK;
    CHECK(exec_cmd(70u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == S40_FIT_STATE_REF_MISSING,
          "FIT_CALIB RUN_CHECK without reference returns REF_MISSING (state=6)");

    fit_req[0] = S40_FIT_ACT_SET_COMP_CFG; fit_req[1] = 0u; fit_req[2] = 35u;
    CHECK(exec_cmd(71u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          (rsp[9] & S40_FIT_RSP_FLAG_COMP_ENABLED) == 0u && rsp[10] == 35u,
          "FIT_CALIB SET_COMP_CFG updates comp_enabled & max_boost_db_x10");

    /* Smart ANC USB CLI sanity */
    char cli_out[256];
    CHECK(s40_usb_console_handle_command("anc smart qr quiet", cli_out, sizeof(cli_out)) == 0 &&
          strstr(cli_out, "SMART") != NULL, "CLI anc smart qr quiet");
    CHECK(s40_usb_console_handle_command("anc hum off", cli_out, sizeof(cli_out)) == 0 &&
          strstr(cli_out, "HUM en=0") != NULL, "CLI anc hum off");
    CHECK(s40_usb_console_handle_command("anc fit reset", cli_out, sizeof(cli_out)) == 0 &&
          strstr(cli_out, "FIT state=0") != NULL, "CLI anc fit reset");
}

static void pump_fit_probe_ms(uint32_t *now_ms, uint32_t total_ms, float l_scale, float r_scale)
{
    int16_t lr[960 * 2], lff[960], lfb[960], rff[960], rfb[960];
    uint32_t idx = 0u;
    for (uint32_t t = 0u; t < total_ms; t += 20u) {
        s40_fit_dsp_synth_probe_stereo(idx, S40_SMART_ANC_FS_HZ, lr, 938u);
        idx += 938u;
        for (size_t i = 0u; i < 938u; i++) {
            lff[i] = 0; rff[i] = 0;
            lfb[i] = (int16_t)((float)lr[2u * i] * l_scale);
            rfb[i] = (int16_t)((float)lr[2u * i + 1u] * r_scale);
        }
        (void)s40_sim_anc_push_dma_4ch(lff, lfb, rff, rfb, 938u);
        *now_ms += 20u;
        s40_sim_set_uptime_ms(*now_ms);
        (void)s40_smart_anc_tick(*now_ms);
    }
}

static void test_smart_anc_dma_fit_hum_voice_and_speak(void)
{
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(1u);
    CHECK(s40_bsp_init() == 0 && s40_audio_router_init() == 0, "Init for Smart ANC DMA e2e");
    s40_gatt_router_reset();

    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rlen = 0u;
    uint8_t anc_adapt[3] = {(uint8_t)S40_ANC_ADAPTIVE, (uint8_t)S40_ANC_DEPTH_DEEP, 1u};
    CHECK(exec_cmd(80u, S40_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "ADAPTIVE ON");

    uint32_t now_ms = 100u;
    s40_sim_set_uptime_ms(now_ms);
    (void)s40_smart_anc_tick(now_ms);
    CHECK(s40_sim_anc_is_dma_enabled(), "DMA enabled during ANC_ADAPTIVE");

    /* 1. Hum Tracker locks onto 120 Hz tone + sets FB[5] overlay */
    uint32_t hum_sample = 0u;
    int16_t hff[960], hfb[960];
    for (int i = 0; i < 40; i++) {
        const float w = 2.0f * 3.14159265f * 120.0f / (float)S40_SMART_ANC_FS_HZ;
        for (size_t k = 0u; k < 938u; k++) {
            int16_t v = (int16_t)(4500.0f * sinf(w * (float)(hum_sample + k)));
            hff[k] = v; hfb[k] = (int16_t)(v / 4);
        }
        hum_sample += 938u;
        (void)s40_sim_anc_push_dma_4ch(hff, hfb, hff, hfb, 938u);
        now_ms += 20u;
        s40_sim_set_uptime_ms(now_ms);
        (void)s40_smart_anc_tick(now_ms);
    }
    CHECK(exec_cmd(81u, S40_OP_SMART_ANC_GET_TELEM, NULL, 0u, rsp, &rlen) == 0, "GET_TELEM hum");
    uint16_t hum_hz = s40_wire_rd_le16(&rsp[16]);
    uint8_t flags = rsp[19];
    uint32_t dma_cnt = s40_wire_rd_le32(&rsp[28]);
    s40_anc_overlay_t ov;
    CHECK((flags & S40_SMART_ANC_FLAG_HUM_ACTIVE) != 0u && hum_hz >= 110u && hum_hz <= 130u &&
          dma_cnt > 10000u && s40_sim_anc_get_overlay(&ov) && ov.fb_extra[0][0].enabled,
          "Hum tracker locked ~120 Hz and pushed FB[5] overlay");

    /* 2. Transparency Voice Boost & Custom Gain */
    uint8_t anc_trans[3] = {(uint8_t)S40_ANC_TRANSPARENCY, (uint8_t)S40_ANC_DEPTH_DEEP, 0u};
    CHECK(exec_cmd(82u, S40_OP_SET_ANC_MODE, anc_trans, 3u, rsp, &rlen) == 0, "TRANS ON");
    CHECK(exec_cmd(83u, S40_OP_SMART_ANC_GET_CFG, NULL, 0u, rsp, &rlen) == 0, "GET_CFG");
    uint8_t cfg[S40_SMART_ANC_CFG_WIRE_BYTES];
    memcpy(cfg, &rsp[8], sizeof(cfg));
    cfg[17] = S40_TRANS_PROFILE_VOICE_BOOST;
    CHECK(exec_cmd(84u, S40_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0, "SET VOICE_BOOST");
    now_ms += 120u; s40_sim_set_uptime_ms(now_ms);
    (void)s40_smart_anc_tick(now_ms);
    uint16_t g_lff = 0u, g_lfb = 0u, g_rff = 0u, g_rfb = 0u;
    s40_sim_anc_get_channel_gains_q14(&g_lff, &g_lfb, &g_rff, &g_rfb);
    CHECK(g_lff == 19661u && s40_sim_anc_get_overlay(&ov) &&
          ov.trans_extra[0][0].enabled && ov.trans_extra[0][1].enabled && ov.trans_extra[0][2].enabled,
          "Transparency VOICE_BOOST sets 120% gain and TRANS[7..9] overlay");

    /* 3. Fit Calibration: CAPTURE_REF -> RUN_CHECK (L leak 0.45x, R sealed 1.0x) -> per-ear PEQ */
    CHECK(exec_cmd(85u, S40_OP_SET_ANC_MODE, anc_adapt, 3u, rsp, &rlen) == 0, "Back to ADAPTIVE");
    now_ms += 20u; s40_sim_set_uptime_ms(now_ms);
    (void)s40_smart_anc_tick(now_ms);
    uint8_t fit_req[4] = {S40_FIT_ACT_CAPTURE_REF, 1u, 40u, 0u};
    CHECK(exec_cmd(86u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == S40_FIT_STATE_CAPTURING_REF, "CAPTURE_REF started");
    now_ms += 20u; s40_sim_set_uptime_ms(now_ms);
    (void)s40_smart_anc_tick(now_ms);
    pump_fit_probe_ms(&now_ms, 960u, 1.0f, 1.0f);
    fit_req[0] = S40_FIT_ACT_GET_STATUS;
    CHECK(exec_cmd(87u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == S40_FIT_STATE_READY && (rsp[9] & S40_FIT_RSP_FLAG_REF_VALID) != 0u,
          "CAPTURE_REF finished READY with ref_valid");

    fit_req[0] = S40_FIT_ACT_RUN_CHECK;
    CHECK(exec_cmd(88u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == S40_FIT_STATE_CHECKING, "RUN_CHECK started");
    now_ms += 20u; s40_sim_set_uptime_ms(now_ms);
    (void)s40_smart_anc_tick(now_ms);
    pump_fit_probe_ms(&now_ms, 960u, 0.45f, 1.0f);
    fit_req[0] = S40_FIT_ACT_GET_STATUS;
    CHECK(exec_cmd(89u, S40_OP_FIT_CALIB_CMD, fit_req, 4u, rsp, &rlen) == 0 &&
          rsp[8] == S40_FIT_STATE_READY && rsp[11] < rsp[12] && rsp[18] > 0u && rsp[19] == 0u,
          "RUN_CHECK detects Left leak & applies asymmetric L>0 / R=0 Fit PEQ boost");
    float slot_l[5], slot_r[5];
    CHECK(s40_sim_eq_get_slot(10u, slot_l, slot_r) == 0 && slot_l[0] != slot_r[0],
          "Hardware PEQ slot 10 differs L vs R after asymmetric Fit compensation");

    /* 4. Speak-to-Chat temporary Transparency + media ducking + clean restore */
    cfg[20] = 1u; cfg[21] = 80u; cfg[22] = 2u; cfg[23] = 75u;
    CHECK(exec_cmd(90u, S40_OP_SMART_ANC_SET_CFG, cfg, sizeof(cfg), rsp, &rlen) == 0, "Enable Speak-to-Chat");
    int16_t z[64], voice[64];
    memset(z, 0, sizeof(z));
    for (size_t i = 0u; i < 64u; i++) {
        voice[i] = (int16_t)(8000.0f * sinf(2.0f * 3.14159265f * 250.0f * (float)i / 46875.0f));
    }
    for (int t = 0; t < 250; t += 20) {
        for (int c = 0; c < 14; c++) { (void)s40_sim_anc_push_dma_4ch(z, voice, z, voice, 64u); }
        now_ms += 20u; s40_sim_set_uptime_ms(now_ms);
        (void)s40_smart_anc_tick(now_ms);
    }
    CHECK(s40_anc_get_mode() == S40_ANC_TRANSPARENCY && s40_sim_audio_get_media_duck_pct() == 75u,
          "Speak-to-Chat switched to Transparency + 75% media duck");
    for (int t = 0; t < 2400; t += 20) {
        for (int c = 0; c < 14; c++) { (void)s40_sim_anc_push_dma_4ch(z, z, z, z, 64u); }
        now_ms += 20u; s40_sim_set_uptime_ms(now_ms);
        (void)s40_smart_anc_tick(now_ms);
    }
    CHECK(s40_anc_get_mode() == S40_ANC_ADAPTIVE && s40_sim_audio_get_media_duck_pct() == 0u,
          "Speak-to-Chat restored ANC_ADAPTIVE + 0% duck after 2s hold");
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
    printf("PASS: test_gatt_proto\n");
    return 0;
}
