/*
 * Host Unit Test: LE Audio Unicast (CIS 0x99AA), Auracast (BIS + BASS 0x184F),
 * BIG_SYNCED stream gating, Broadcast_Code decryption, and Classic <-> CIS/BIS.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/auracast_mgr.h"
#include "s40/services/audio_router.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/ota_dualbank.h"
#include "s40/sim/sim_harness.h"
#include "s40/hal/types.h"

#include <stdio.h>
#include <string.h>

static int g_failures;

#define CHECK(cond, msg) do {                                            \
    if (!(cond)) {                                                       \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        ++g_failures;                                                    \
    }                                                                    \
} while (0)

static int dummy_gatt_cmd(const uint8_t *rx, uint16_t rlen, uint8_t *tx, uint16_t *tlen)
{
    (void)rx; (void)rlen; (void)tx;
    if (tlen != NULL) { *tlen = 0u; }
    return 0;
}

static int dummy_gatt_ota(const uint8_t *chunk, uint16_t len)
{
    (void)chunk; (void)len;
    return 0;
}

static void setup_env(void)
{
    s40_sim_reset_all();
    s40_sim_flash_reset_with_bank1(1u);
    CHECK(s40_tentative_early_boot_guard() == S40_OK, "Tentative early boot guard");
    CHECK(s40_audio_router_init() == S40_OK, "Router init");
    CHECK(s40_bt_audio_mgr_init(dummy_gatt_cmd, dummy_gatt_ota) == S40_OK, "BT audio mgr init");
    s40_sim_bt_fire_event(S40_BT_EVT_READY, 0u);
}

static void test_unicast_cis_and_classic_handover(void)
{
    setup_env();
    CHECK(s40_bt_audio_get_mode() == S40_BT_MODE_CLASSIC_LDAC, "Starts in Classic LDAC");
    CHECK(s40_audio_router_get_active_stream() == S40_STREAM_A2DP, "Active stream A2DP");
    CHECK(s40_audio_router_resolve_uuid("le_audio") == 0x99AAu, "LE Audio scene UUID 0x99AA");
    CHECK(s40_audio_router_resolve_uuid("auracast") == 0x99AAu, "Auracast scene UUID 0x99AA");

    CHECK(s40_bt_audio_set_mode(S40_BT_MODE_LE_UNICAST_CIS) == S40_OK, "Switch to LE CIS");
    CHECK(s40_bt_audio_get_mode() == S40_BT_MODE_LE_UNICAST_CIS, "Mode is LE_UNICAST_CIS");
    CHECK(s40_audio_router_get_active_stream() == S40_STREAM_LE_CIS, "Router stream LE_CIS");
    CHECK(s40_bt_audio_get_sample_rate_hz() == 48000u, "CIS rate 48 kHz");
    CHECK(s40_sim_bt_is_lea_cis_enabled(), "HAL CIS enabled");
    CHECK(!s40_bt_audio_is_streaming(), "Not streaming before CIS ASE start");

    s40_bt_lea_on_unicast_event(S40_LEA_UNICAST_EVT_STREAM_START, 48000u, 2u);
    CHECK(s40_bt_audio_is_streaming(), "Streaming true on CIS ASE start");

    /* Classic A2DP stream resuming preempts CIS cleanly */
    s40_sim_bt_fire_event(S40_BT_EVT_A2DP_FORMAT, (S40_BT_A2DP_CODEC_LDAC << 24u) | 96000u);
    s40_sim_bt_fire_event(S40_BT_EVT_A2DP_STREAMING, 1u);
    CHECK(s40_bt_audio_get_mode() == S40_BT_MODE_CLASSIC_LDAC, "Handover CIS -> Classic LDAC");
    CHECK(s40_audio_router_get_active_stream() == S40_STREAM_A2DP, "Router returned to A2DP");
    CHECK(s40_bt_audio_is_streaming(), "A2DP streaming active");

    /* Incoming CIS stream from Classic hands over cleanly */
    s40_bt_lea_on_unicast_event(S40_LEA_UNICAST_EVT_STREAM_START, 48000u, 2u);
    CHECK(s40_bt_audio_get_mode() == S40_BT_MODE_LE_UNICAST_CIS, "Auto handover Classic -> CIS");
    CHECK(s40_audio_router_get_active_stream() == S40_STREAM_LE_CIS, "Router switched to LE_CIS");

    s40_bt_lea_on_unicast_event(S40_LEA_UNICAST_EVT_STREAM_STOP, 0u, 0u);
    CHECK(!s40_bt_audio_is_streaming(), "Streaming false on CIS stop");
}

static void test_auracast_big_synced_gating(void)
{
    setup_env();
    uint32_t bid = 0u;
    CHECK(s40_bt_auracast_join(0x112233u, NULL, false) == S40_OK, "Join open broadcast");
    CHECK(s40_bt_auracast_get_state(&bid) == S40_AURA_STATE_PA_SYNCED,
          "BIG_SYNCED NOT published immediately on join()");
    CHECK(bid == 0x112233u, "Pending broadcast_id recorded");
    CHECK(!s40_bt_audio_is_streaming(), "Not streaming before BIG_SYNC_CREATE + 0x99AA");

    /* BIG_SYNC_CREATE with stream_open=0 must NOT publish BIG_SYNCED */
    s40_bt_auracast_on_sink_event(S40_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x112233u, 0u);
    CHECK(s40_bt_auracast_get_state(NULL) != S40_AURA_STATE_BIG_SYNCED,
          "BIG_SYNCED gated when LE_Audio_Sink0 fails to open");
    CHECK(!s40_bt_audio_is_streaming(), "Still not streaming when 0x99AA failed");

    /* Real AURACAST_SINK_BIG_SYNC_CREATE_EVENT when LE_Audio_Sink0 (0x99AA) opens */
    s40_bt_auracast_on_sink_event(S40_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x112233u, 1u);
    CHECK(s40_bt_auracast_get_state(&bid) == S40_AURA_STATE_BIG_SYNCED,
          "BIG_SYNCED published only after stream open");
    CHECK(s40_bt_audio_is_streaming(), "Streaming true when BIG_SYNCED");
    CHECK(s40_audio_router_get_active_stream() == S40_STREAM_AURACAST_BIS, "Router AURACAST_BIS");
}

static void test_bass_writes_and_broadcast_code(void)
{
    setup_env();
    /* Scan start/stop via BASS control point */
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_SCAN_STARTED, NULL, 0u) == S40_OK, "BASS scan start");
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_SCANNING &&
          s40_sim_bt_is_auracast_scanning(), "Scanning active");
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_SCAN_STOPPED, NULL, 0u) == S40_OK, "BASS scan stop");
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_IDLE &&
          !s40_sim_bt_is_auracast_scanning(), "Scanning stopped");

    /* BASS ADD_SOURCE (encrypted=1, pa_sync=1, no cached code -> CODE_REQ) */
    const uint8_t add_enc[6] = {0x66u, 0x55u, 0x44u, 0x01u, 0x01u, 0x01u};
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_SOURCE_ADDED, add_enc, sizeof(add_enc)) == S40_OK,
          "BASS ADD encrypted");
    uint32_t bid = 0u;
    CHECK(s40_bt_auracast_get_state(&bid) == S40_AURA_STATE_CODE_REQ && bid == 0x445566u,
          "State CODE_REQ awaiting 16B Broadcast_Code");
    CHECK(s40_bt_auracast_get_bass_enc_state() == S40_BASS_BIG_ENC_CODE_REQUIRED,
          "BASS enc state CODE_REQUIRED");

    /* Write 16-byte Broadcast_Code (raw 16B SDK payload form) */
    const uint8_t code16[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_BROADCAST_CODE, code16, sizeof(code16)) == S40_OK,
          "BASS BROADCAST_CODE 16B");
    bool enc = false;
    uint8_t hal_code[16] = {0};
    CHECK(s40_sim_bt_get_auracast_joined_id(&enc, hal_code) == 0x445566u && enc &&
          memcmp(hal_code, code16, 16u) == 0, "16B Broadcast_Code wired to HAL");
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_PA_SYNCED, "PA_SYNCED pre-BIG");

    s40_bt_auracast_on_sink_event(S40_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x445566u, 1u);
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_BIG_SYNCED &&
          s40_bt_auracast_get_bass_enc_state() == S40_BASS_BIG_ENC_DECRYPTING,
          "Encrypted BIG_SYNCED + DECRYPTING");

    /* Wrong code / MIC fail (0x3d) returns to CODE_REQ + BAD_CODE */
    s40_bt_auracast_on_sink_event(S40_AURA_SINK_EVT_BIG_SYNC_LOST, 0x445566u, 0x3Du);
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_CODE_REQ &&
          s40_bt_auracast_get_bass_enc_state() == S40_BASS_BIG_ENC_BAD_CODE &&
          !s40_bt_audio_is_streaming(), "Bad code moves to CODE_REQ + BAD_CODE");

    /* Retry with 17B [src_id + 16B code] form, MODIFY(pa_sync=0), and REMOVE */
    uint8_t code17[17];
    code17[0] = 0x01u;
    memset(&code17[1], 0x5Au, 16u);
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_BROADCAST_CODE, code17, sizeof(code17)) == S40_OK,
          "BASS BROADCAST_CODE 17B");
    const uint8_t mod_stop[6] = {0x66u, 0x55u, 0x44u, 0x01u, 0x00u, 0x01u};
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_SOURCE_MODIFIED, mod_stop, sizeof(mod_stop)) == S40_OK,
          "BASS MODIFY pa_sync=0");
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_IDLE, "MODIFY pa_sync=0 stops sync");

    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_SOURCE_ADDED, add_enc, sizeof(add_enc)) == S40_OK,
          "Re-add before REMOVE");
    CHECK(s40_bt_auracast_on_bass_write(S40_BASS_EVT_SOURCE_DELETED, NULL, 0u) == S40_OK,
          "BASS REMOVE");
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_IDLE, "REMOVE returns to IDLE");
}

static void test_call_preemption_and_bis_to_classic(void)
{
    setup_env();
    CHECK(s40_bt_auracast_join(0x223344u, NULL, false) == S40_OK, "Join BIS");
    s40_bt_auracast_on_sink_event(S40_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x223344u, 1u);
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_BIG_SYNCED, "BIG_SYNCED before call");

    s40_sim_bt_fire_event(S40_BT_EVT_HFP_AUDIO, 1u);
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_IDLE && s40_bt_audio_is_in_call(),
          "HFP call preempts Auracast");
    s40_sim_bt_fire_event(S40_BT_EVT_HFP_AUDIO, 0u);
    CHECK(!s40_bt_audio_is_in_call() && s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_PA_SYNCED,
          "HFP call end restores PA_SYNCED");
    s40_bt_auracast_on_sink_event(S40_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x223344u, 1u);
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_BIG_SYNCED, "BIG_SYNCED restored");

    CHECK(s40_bt_audio_set_mode(S40_BT_MODE_CLASSIC_LDAC) == S40_OK, "BIS -> Classic LDAC");
    CHECK(s40_bt_auracast_get_state(NULL) == S40_AURA_STATE_IDLE, "BIS stopped on Classic switch");
    CHECK(s40_audio_router_get_active_stream() == S40_STREAM_A2DP, "Router back on A2DP");
}

int main(void)
{
    test_unicast_cis_and_classic_handover();
    test_auracast_big_synced_gating();
    test_bass_writes_and_broadcast_code();
    test_call_preemption_and_bis_to_classic();
    printf("test_lea_and_auracast: %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures);
    return g_failures == 0 ? 0 : 1;
}
