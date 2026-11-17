/*
 * Unified 4-Subsystem Host Integration Verification Suite
 *
 * Links ALL 15 C sources across:
 *   1. boot_and_bsp  (app_main.c, s40_bsp.c, s40_usb_console.c, s40_dualbank_ota.c)
 *   2. audio_and_eq  (s40_hw_eq_direct.c, s40_audio_pipeline.c, s40_anc_controller.c)
 *   3. p11_and_imu   (s40_icm42607p.c, s40_head_gestures.c, s40_smart_sleep.c, p11_wom_overlay.c)
 *   4. bt_and_gatt   (s40_bt_manager.c, s40_gatt_server.c, s40_le_audio_auracast.c, s40_battery.c)
 *
 * Verifies real cross-module call chains under -fsanitize=address,undefined:
 *   - Cold boot app_main() -> BSP -> Audio/EQ/ANC -> IMU/P11 -> BT/GATT
 *   - GATT GET_DEVICE_STATE across live battery, ANC, IMU INT1, & audio mode
 *   - GATT PEQ_SET_BANDS_BATCH + PEQ_COMMIT -> real JL_EQ factored SOS slots
 *   - ICM-42607-P 3D Head Nod waveform -> app_main gesture callback -> GATT notify
 *   - Full GATT Dual-Bank OTA stream -> passive bank 0x0FB000 h1000 commit ->
 *     simulated uboot.boot bank switch -> post-OTA tentative boot confirmation!
 */

#include "s40/s40_board.h"
#include "s40/s40_config.h"
#include "s40/s40_ota_rescue.h"
#include "s40/s40_audio_eq.h"
#include "s40/s40_imu_p11.h"
#include "s40/s40_gatt_proto.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern void app_main(void);

#define INT_ASSERT(cond, msg)                                                   \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[INTEGRATION FAIL] %s:%d: %s\n",                   \
                    __FILE__, __LINE__, (msg));                                 \
            return 1;                                                           \
        }                                                                       \
    } while (0)

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void wr_f32_le(uint8_t *p, float f)
{
    uint32_t bits = 0u;
    memcpy(&bits, &f, sizeof(bits));
    wr_le32(p, bits);
}

static int send_gatt_cmd(uint8_t seq, uint8_t opcode,
                         const uint8_t *payload, uint16_t plen,
                         uint8_t *rsp_out, uint16_t *rsp_len_out)
{
    uint8_t req[S40_GATT_MAX_FRAME_SIZE];
    int flen = s40_gatt_build_frame(seq, opcode, payload, plen, req, sizeof(req));
    if (flen <= 0) {
        return -1;
    }
    return s40_gatt_handle_packet(req, (uint16_t)flen, rsp_out, rsp_len_out);
}

int main(void)
{
    /* 1. Reset simulated 2 MB NOR (Bank 1 active, seq=10) & ICM-42607-P (INT1 on PC05=37) */
    s40_host_flash_reset(10u);
    s40_host_set_mock_inputs(1023u, 0u, false);
    s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, 37, -1);

    /* 2. Execute full firmware cold boot via app_main() */
    app_main();

    INT_ASSERT(s40_imu_is_online(), "ICM-42607-P online after app_main()");
    INT_ASSERT(s40_imu_get_detected_int_pin() == 37, "Boot INT1 auto-discovery found GPIO 37");

    /* 3. Query GET_DEVICE_STATE over GATT v1 binary protocol */
    uint8_t rsp[S40_GATT_MAX_FRAME_SIZE];
    uint16_t rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(1u, S40_OP_GET_DEVICE_STATE, NULL, 0u, rsp, &rsp_len) == 0,
               "GET_DEVICE_STATE succeeded");
    INT_ASSERT(rsp[7] == S40_GATT_STATUS_OK, "GET_DEVICE_STATE status OK");
    INT_ASSERT(rsp[11] == 1u, "Active bank reported as Bank 1");
    INT_ASSERT((rsp[26] & 0x03u) == 0x03u, "IMU status reports online + INT1 wired");

    /* 4. Batch-program a +6.0 dB @ 1 kHz Peaking band over GATT & commit @ 96 kHz LDAC */
    uint8_t peq_toggle = 0u; /* Disable Stage-1 comp so Slot 0 reflects pure user band */
    rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(2u, S40_OP_PEQ_DRIVER_COMP_TOGGLE, &peq_toggle, 1u, rsp, &rsp_len) == 0,
               "PEQ_DRIVER_COMP_TOGGLE succeeded");

    uint8_t batch[1u + S40_GATT_PEQ_WIRE_BAND_BYTES];
    batch[0] = 1u;
    batch[1] = 0u;                  /* band_idx = 0 */
    batch[2] = S40_PEQ_CH_BOTH;     /* L + R */
    batch[3] = 1u;                  /* enabled = 1 */
    batch[4] = S40_BIQUAD_PEAKING;
    wr_f32_le(&batch[5],  1000.0f);
    wr_f32_le(&batch[9],  1.414f);
    wr_f32_le(&batch[13], 6.0f);

    rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(3u, S40_OP_PEQ_SET_BANDS_BATCH, batch, sizeof(batch), rsp, &rsp_len) == 0,
               "PEQ_SET_BANDS_BATCH succeeded");

    uint8_t commit_sr[4];
    wr_le32(commit_sr, 96000u);
    rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(4u, S40_OP_PEQ_COMMIT, commit_sr, sizeof(commit_sr), rsp, &rsp_len) == 0,
               "PEQ_COMMIT @ 96 kHz succeeded");

    s40_hw_eq_slot_t slot0;
    INT_ASSERT(s40_hw_eq_read_slot(0u, &slot0) == 0, "Read JL_EQ Tier-1 slot 0");
    INT_ASSERT(fabsf(slot0.coeff[0] - 1.0f) > 0.01f, "JL_EQ slot 0 b0/a0 updated from unity bypass");

    /* 5. Configure 100 Hz Nod+Shake over GATT & feed synthetic 3D Head Nod waveform */
    uint8_t sleep_cfg[6] = {
        60u, 0u,       /* idle_to_standby_sec = 60 */
        0x08u, 0x07u,  /* layflat_to_deep_sec = 1800 */
        62u,           /* wom_threshold_mg = 62 */
        (uint8_t)(S40_GESTURE_MASK_NOD | S40_GESTURE_MASK_SHAKE)
    };
    rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(5u, S40_OP_SLEEP_AND_GESTURE_CFG, sleep_cfg, sizeof(sleep_cfg), rsp, &rsp_len) == 0,
               "SLEEP_AND_GESTURE_CFG succeeded");

    uint32_t prev_notifies = 0u;
    (void)s40_gatt_get_last_notification(NULL, 0u, &prev_notifies);

    for (uint32_t step = 0u; step < 50u; step++) {
        float t_sec = (float)step * 0.010f;
        float pitch = (t_sec <= 0.40f) ? (145.0f * sinf(2.0f * 3.14159265f * t_sec / 0.40f)) : 0.0f;
        float yaw   = (t_sec <= 0.40f) ? (12.0f  * sinf(2.0f * 3.14159265f * t_sec / 0.40f)) : 0.0f;
        s40_imu_sim_push_head_sample(1.0f, 0.0f, 0.0f, pitch, 0.0f, yaw, true);
        s40_host_advance_uptime_ms(10u);
    }
    s40_app_step_once(s40_board_uptime_ms());

    uint8_t notify_frame[64];
    uint32_t after_notifies = 0u;
    uint16_t nlen = s40_gatt_get_last_notification(notify_frame, sizeof(notify_frame), &after_notifies);
    INT_ASSERT(after_notifies > prev_notifies && nlen >= 11u, "Head Nod emitted GATT telemetry frame");
    INT_ASSERT(notify_frame[4] == S40_GATT_OP_EVT_NOTIFY, "Telemetry opcode == 0x7F");
    INT_ASSERT(notify_frame[7] == S40_EVT_GESTURE_DETECTED, "Event ID == S40_EVT_GESTURE_DETECTED");
    INT_ASSERT(notify_frame[8] == (uint8_t)S40_GESTURE_NOD, "Gesture payload == S40_GESTURE_NOD");

    /* 6. Stream a Dual-Bank OTA image over GATT -> commit to Bank 2 -> reboot & confirm */
    uint8_t ota_img[5000];
    for (size_t i = 0; i < sizeof(ota_img); i++) {
        ota_img[i] = (uint8_t)((i * 73u + 0x29u) & 0xFFu);
    }
    uint16_t ota_crc = s40_crc16_xmodem(ota_img, sizeof(ota_img));
    uint8_t ota_sha[32];
    s40_sha256_compute(ota_img, sizeof(ota_img), ota_sha);

    uint8_t begin_pl[39];
    wr_le32(&begin_pl[0], (uint32_t)sizeof(ota_img));
    wr_le16(&begin_pl[4], ota_crc);
    begin_pl[6] = 0x00u; /* unsigned dev OTA */
    memcpy(&begin_pl[7], ota_sha, 32u);

    rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(5u, S40_OP_OTA_BEGIN, begin_pl, sizeof(begin_pl), rsp, &rsp_len) == 0,
               "GATT OTA_BEGIN succeeded");

    for (size_t off = 0; off < sizeof(ota_img); off += 480u) {
        size_t take = (sizeof(ota_img) - off > 480u) ? 480u : (sizeof(ota_img) - off);
        INT_ASSERT(s40_gatt_handle_ota_stream(&ota_img[off], (uint16_t)take) == 0,
                   "Fast WriteNoRsp OTA chunk wrote cleanly to passive NOR");
    }

    rsp_len = sizeof(rsp);
    INT_ASSERT(send_gatt_cmd(6u, S40_OP_OTA_FINALIZE, NULL, 0u, rsp, &rsp_len) == 0,
               "GATT OTA_FINALIZE verified NOR readback & armed tentative boot");

    /* Simulate warm reset into uboot.boot -> selects Bank 2 (seq=11 > seq=10) */
    s40_host_simulate_uboot_reset_and_select_bank();
    INT_ASSERT(s40_ota_get_active_bank_base() == S40_FLASH_BANK2_BASE,
               "uboot.boot switched active bank to Bank 2 (0x0FB000)");
    INT_ASSERT(s40_ota_is_tentative_pending(),
               "Tentative boot guard pending on newly booted Bank 2");

    /* Boot new Bank 2: app_main() -> s40_bt_gatt_init() confirms running bank */
    app_main();
    INT_ASSERT(!s40_ota_is_tentative_pending(),
               "New Bank 2 automatically confirmed once BT + BLE GATT initialized");

    printf("PASS: test_full_fw_integration (all 4 subsystems + GATT PEQ + IMU Nod + Dual-Bank OTA)\n");
    return 0;
}
