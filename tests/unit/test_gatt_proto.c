/*
 * Unit Tests: S40 BLE GATT v1 Wire Codec, Dispatcher, 0x42/0x43 Cue Config & OTA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/bsp/board.h"
#include "s40/proto/gatt_router.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/crash_store.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_sleep.h"
#include "s40/sim/sim_harness.h"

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
    CHECK(exec_cmd(9u, S40_OP_PEQ_COMMIT, NULL, 0u, rsp, &rlen) == 0, "PEQ_COMMIT");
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
    CHECK(s40_cues_play(S40_CUE_ANC_ON, false) == 0 &&
          s40_sim_audio_get_cue_write_count() == before, "Masked-out cue 6 suppressed");
    CHECK(s40_cues_play(S40_CUE_POWER_ON, false) == 0 &&
          s40_sim_audio_get_cue_write_count() == before + 1u, "Enabled cue 1 rendered");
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

    CHECK(exec_cmd(21u, S40_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rlen) == 0, "OTA_BEGIN");
    uint32_t n0 = 0u, n1 = 0u;
    (void)s40_gatt_get_last_notification(NULL, 0u, &n0);
    for (size_t off = 0u; off < sizeof(img); off += 500u) {
        CHECK(s40_gatt_handle_ota_stream(&img[off], 500u) == 0, "OTA stream 500B");
    }
    uint8_t nbuf[32];
    (void)s40_gatt_get_last_notification(nbuf, sizeof(nbuf), &n1);
    CHECK((n1 - n0) == 2u && nbuf[7] == S40_EVT_OTA_WINDOW_ACK && nbuf[13] == 100u,
          "Emitted 4KB window ACK + final 100% ACK");
    CHECK(exec_cmd(22u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rlen) == 0, "OTA_FINALIZE");
}

int main(void)
{
    test_crc_and_error_framing();
    test_state_anc_audio_auracast_peq_and_cues();
    test_sliding_window_ota_and_crash_read();
    printf("PASS: test_gatt_proto\n");
    return 0;
}
