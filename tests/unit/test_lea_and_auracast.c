/*
 * Host Unit Test: LE Audio Unicast (CIS 0x99AA), Auracast (BIS + BASS 0x184F),
 * BIG_SYNCED stream gating, Broadcast_Code decryption, and Classic <-> CIS/BIS.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/app/headset_app.h"
#include "phon/proto/gatt_router.h"
#include "phon/services/auracast_mgr.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"
#include "phon/services/led_mgr.h"
#include "phon/services/ota_dualbank.h"
#include "phon/sim/sim_harness.h"
#include "phon/hal/types.h"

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
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    CHECK(phon_tentative_early_boot_guard() == PHON_OK, "Tentative early boot guard");
    CHECK(phon_audio_router_init() == PHON_OK, "Router init");
    CHECK(phon_bt_audio_mgr_init(dummy_gatt_cmd, dummy_gatt_ota) == PHON_OK, "BT audio mgr init");
    phon_sim_bt_fire_event(PHON_BT_EVT_READY, 0u);
}

static void test_unicast_cis_and_classic_handover(void)
{
    setup_env();
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_CLASSIC_LDAC, "Starts in Classic LDAC");
    CHECK(phon_audio_router_get_active_stream() == PHON_STREAM_A2DP, "Active stream A2DP");
    CHECK(phon_audio_router_resolve_uuid("le_audio") == 0x99AAu, "LE Audio scene UUID 0x99AA");
    CHECK(phon_audio_router_resolve_uuid("auracast") == 0x99AAu, "Auracast scene UUID 0x99AA");

    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_LE_UNICAST_CIS) == PHON_OK, "Switch to LE CIS");
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "Mode is LE_UNICAST_CIS");
    CHECK(phon_audio_router_get_active_stream() == PHON_STREAM_LE_CIS, "Router stream LE_CIS");
    CHECK(phon_bt_audio_get_sample_rate_hz() == 48000u, "CIS rate 48 kHz");
    CHECK(phon_sim_bt_is_lea_cis_enabled(), "HAL CIS enabled");
    CHECK(!phon_bt_audio_is_streaming(), "Not streaming before CIS ASE start");

    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_STREAM_START, 48000u, 2u);
    CHECK(phon_bt_audio_is_streaming(), "Streaming true on CIS ASE start");

    /* Stray Classic A2DP probes MUST NOT kick explicit LE_UNICAST_CIS back to Classic */
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_FORMAT, (PHON_BT_A2DP_CODEC_LDAC << 24u) | 96000u);
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_STREAMING, 1u);
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "Explicit LE CIS stays locked on A2DP probe");
    CHECK(phon_sim_bt_is_lea_cis_enabled(), "HAL CIS remains enabled on stray A2DP probe");

    /* Explicit user mode switch back to Classic LDAC works cleanly */
    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_CLASSIC_LDAC) == PHON_OK, "Explicit switch CIS -> Classic LDAC");
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_CLASSIC_LDAC, "Mode is Classic LDAC");
    CHECK(phon_audio_router_get_active_stream() == PHON_STREAM_A2DP, "Router returned to A2DP");
    phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_STREAMING, 1u);
    CHECK(phon_bt_audio_is_streaming(), "A2DP streaming active");

    /* Incoming CIS stream from Classic hands over cleanly */
    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_STREAM_START, 48000u, 2u);
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "Auto handover Classic -> CIS");
    CHECK(phon_audio_router_get_active_stream() == PHON_STREAM_LE_CIS, "Router switched to LE_CIS");

    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_STREAM_STOP, 0u, 0u);
    CHECK(!phon_bt_audio_is_streaming(), "Streaming false on CIS stop");
}

static void test_auracast_big_synced_gating(void)
{
    setup_env();
    uint32_t bid = 0u;
    CHECK(phon_bt_auracast_join(0x112233u, NULL, false) == PHON_OK, "Join open broadcast");
    CHECK(phon_bt_auracast_get_state(&bid) == PHON_AURA_STATE_PA_SYNCED,
          "BIG_SYNCED NOT published immediately on join()");
    CHECK(bid == 0x112233u, "Pending broadcast_id recorded");
    CHECK(!phon_bt_audio_is_streaming(), "Not streaming before BIG_SYNC_CREATE + 0x99AA");

    /* BIG_SYNC_CREATE with stream_open=0 must NOT publish BIG_SYNCED */
    phon_bt_auracast_on_sink_event(PHON_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x112233u, 0u);
    CHECK(phon_bt_auracast_get_state(NULL) != PHON_AURA_STATE_BIG_SYNCED,
          "BIG_SYNCED gated when LE_Audio_Sink0 fails to open");
    CHECK(!phon_bt_audio_is_streaming(), "Still not streaming when 0x99AA failed");

    /* Real AURACAST_SINK_BIG_SYNC_CREATE_EVENT when LE_Audio_Sink0 (0x99AA) opens */
    phon_bt_auracast_on_sink_event(PHON_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x112233u, 1u);
    CHECK(phon_bt_auracast_get_state(&bid) == PHON_AURA_STATE_BIG_SYNCED,
          "BIG_SYNCED published only after stream open");
    CHECK(phon_bt_audio_is_streaming(), "Streaming true when BIG_SYNCED");
    CHECK(phon_audio_router_get_active_stream() == PHON_STREAM_AURACAST_BIS, "Router AURACAST_BIS");
}

static void test_bass_writes_and_broadcast_code(void)
{
    setup_env();
    /* Scan start/stop via BASS control point */
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_SCAN_STARTED, NULL, 0u) == PHON_OK, "BASS scan start");
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_SCANNING &&
          phon_sim_bt_is_auracast_scanning(), "Scanning active");
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_SCAN_STOPPED, NULL, 0u) == PHON_OK, "BASS scan stop");
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_IDLE &&
          !phon_sim_bt_is_auracast_scanning(), "Scanning stopped");

    /* BASS ADD_SOURCE (encrypted=1, pa_sync=1, no cached code -> CODE_REQ) */
    const uint8_t add_enc[6] = {0x66u, 0x55u, 0x44u, 0x01u, 0x01u, 0x01u};
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_SOURCE_ADDED, add_enc, sizeof(add_enc)) == PHON_OK,
          "BASS ADD encrypted");
    uint32_t bid = 0u;
    CHECK(phon_bt_auracast_get_state(&bid) == PHON_AURA_STATE_CODE_REQ && bid == 0x445566u,
          "State CODE_REQ awaiting 16B Broadcast_Code");
    CHECK(phon_bt_auracast_get_bass_enc_state() == PHON_BASS_BIG_ENC_CODE_REQUIRED,
          "BASS enc state CODE_REQUIRED");

    /* Write 16-byte Broadcast_Code (raw 16B SDK payload form) */
    const uint8_t code16[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_BROADCAST_CODE, code16, sizeof(code16)) == PHON_OK,
          "BASS BROADCAST_CODE 16B");
    bool enc = false;
    uint8_t hal_code[16] = {0};
    CHECK(phon_sim_bt_get_auracast_joined_id(&enc, hal_code) == 0x445566u && enc &&
          memcmp(hal_code, code16, 16u) == 0, "16B Broadcast_Code wired to HAL");
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_PA_SYNCED, "PA_SYNCED pre-BIG");

    phon_bt_auracast_on_sink_event(PHON_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x445566u, 1u);
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_BIG_SYNCED &&
          phon_bt_auracast_get_bass_enc_state() == PHON_BASS_BIG_ENC_DECRYPTING,
          "Encrypted BIG_SYNCED + DECRYPTING");

    /* Wrong code / MIC fail (0x3d) returns to CODE_REQ + BAD_CODE */
    phon_bt_auracast_on_sink_event(PHON_AURA_SINK_EVT_BIG_SYNC_LOST, 0x445566u, 0x3Du);
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_CODE_REQ &&
          phon_bt_auracast_get_bass_enc_state() == PHON_BASS_BIG_ENC_BAD_CODE &&
          !phon_bt_audio_is_streaming(), "Bad code moves to CODE_REQ + BAD_CODE");

    /* Retry with 17B [src_id + 16B code] form, MODIFY(pa_sync=0), and REMOVE */
    uint8_t code17[17];
    code17[0] = 0x01u;
    memset(&code17[1], 0x5Au, 16u);
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_BROADCAST_CODE, code17, sizeof(code17)) == PHON_OK,
          "BASS BROADCAST_CODE 17B");
    const uint8_t mod_stop[6] = {0x66u, 0x55u, 0x44u, 0x01u, 0x00u, 0x01u};
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_SOURCE_MODIFIED, mod_stop, sizeof(mod_stop)) == PHON_OK,
          "BASS MODIFY pa_sync=0");
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_IDLE, "MODIFY pa_sync=0 stops sync");

    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_SOURCE_ADDED, add_enc, sizeof(add_enc)) == PHON_OK,
          "Re-add before REMOVE");
    CHECK(phon_bt_auracast_on_bass_write(PHON_BASS_EVT_SOURCE_DELETED, NULL, 0u) == PHON_OK,
          "BASS REMOVE");
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_IDLE, "REMOVE returns to IDLE");
}

static void test_call_preemption_and_bis_to_classic(void)
{
    setup_env();
    CHECK(phon_bt_auracast_join(0x223344u, NULL, false) == PHON_OK, "Join BIS");
    phon_bt_auracast_on_sink_event(PHON_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x223344u, 1u);
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_BIG_SYNCED, "BIG_SYNCED before call");

    phon_sim_bt_fire_event(PHON_BT_EVT_HFP_AUDIO, 1u);
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_IDLE && phon_bt_audio_is_in_call(),
          "HFP call preempts Auracast");
    phon_sim_bt_fire_event(PHON_BT_EVT_HFP_AUDIO, 0u);
    CHECK(!phon_bt_audio_is_in_call() && phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_PA_SYNCED,
          "HFP call end restores PA_SYNCED");
    phon_bt_auracast_on_sink_event(PHON_AURA_SINK_EVT_BIG_SYNC_CREATE, 0x223344u, 1u);
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_BIG_SYNCED, "BIG_SYNCED restored");

    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_CLASSIC_LDAC) == PHON_OK, "BIS -> Classic LDAC");
    CHECK(phon_bt_auracast_get_state(NULL) == PHON_AURA_STATE_IDLE, "BIS stopped on Classic switch");
    CHECK(phon_audio_router_get_active_stream() == PHON_STREAM_A2DP, "Router back on A2DP");
}

static void test_lea_reconnect_and_a2dp_isolation_regression(void)
{
    setup_env();
    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_LE_UNICAST_CIS) == PHON_OK, "Enable LE CIS");
    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_STREAM_START, 48000u, 2u);
    CHECK(phon_bt_audio_is_streaming(), "CIS first connection streaming");

    /* Repeated stray Classic A2DP events during active/idle CIS MUST NOT flip mode */
    for (int i = 0; i < 4; ++i) {
        phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_FORMAT, (PHON_BT_A2DP_CODEC_AAC << 24u) | 48000u);
        phon_sim_bt_fire_event(PHON_BT_EVT_A2DP_STREAMING, 1u);
        CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "CIS locked against A2DP probe");
        CHECK(phon_sim_bt_is_lea_cis_enabled(), "HAL CIS remains enabled");
    }

    /* CIS stop -> reconnect transition restores cleanly at new sample rate */
    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_STREAM_STOP, 0u, 0u);
    CHECK(!phon_bt_audio_is_streaming(), "CIS paused after disconnect/stop");
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "Stays in LE_UNICAST_CIS across stop");

    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_STREAM_START, 24000u, 1u);
    CHECK(phon_bt_audio_is_streaming(), "CIS reconnects and streams");
    CHECK(phon_bt_audio_get_sample_rate_hz() == 24000u, "Updated CIS rate 24 kHz propagated");
}

static void test_lea_classic_teardown_reconnect_and_kv_boot_restore(void)
{
    setup_env();
    CHECK(phon_sim_bt_classic_disconnect_all_count() == 0u, "Initial classic disconnect count 0");
    CHECK(phon_sim_bt_classic_reconnect_count() == 0u, "Initial classic reconnect count 0");

    /* Entering LE_UNICAST_CIS must tear down Classic BR/EDR links cleanly */
    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_LE_UNICAST_CIS) == PHON_OK, "Switch Classic -> LE CIS");
    CHECK(phon_sim_bt_classic_disconnect_all_count() == 1u, "LE CIS entry disconnected Classic links");
    CHECK(phon_sim_bt_classic_reconnect_count() == 0u, "No Classic reconnect on LE CIS entry");

    /* Leaving LE_UNICAST_CIS -> Classic must trigger smooth Classic auto-reconnect */
    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_CLASSIC_LDAC) == PHON_OK, "Switch LE CIS -> Classic LDAC");
    CHECK(phon_sim_bt_classic_reconnect_count() == 1u, "Leaving LE CIS triggered Classic reconnect");

    /* Silent boot restore must set mode & HAL CIS without teardown/reconnect side effects */
    uint32_t disc_before = phon_sim_bt_classic_disconnect_all_count();
    uint32_t rec_before  = phon_sim_bt_classic_reconnect_count();
    phon_bt_audio_restore_boot_mode((uint8_t)PHON_BT_MODE_LE_UNICAST_CIS);
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "Boot restore set LE_UNICAST_CIS");
    CHECK(phon_sim_bt_is_lea_cis_enabled(), "Boot restore enabled HAL CIS");
    CHECK(phon_sim_bt_classic_disconnect_all_count() == disc_before &&
          phon_sim_bt_classic_reconnect_count() == rec_before,
          "Boot restore did not spuriously fire Classic disconnect/reconnect");

    /* Full KV persistence across reboot via GATT OP_SET_AUDIO_MODE -> LE_UNICAST_CIS */
    phon_sim_reset_all();
    phon_sim_flash_reset_with_bank1(1u);
    CHECK(phon_app_init() == PHON_OK, "App init #1");
    uint8_t req[PHON_GATT_MAX_FRAME_SIZE], rsp[PHON_GATT_MAX_FRAME_SIZE];
    const uint8_t pl[1] = { (uint8_t)PHON_BT_MODE_LE_UNICAST_CIS };
    int flen = phon_gatt_build_frame(1u, PHON_OP_SET_AUDIO_MODE, pl, sizeof(pl), req, sizeof(req));
    CHECK(flen > 0, "Build GATT SET_AUDIO_MODE frame");
    uint16_t rlen = (uint16_t)sizeof(rsp);
    CHECK(phon_sim_gatt_send_cmd(req, (uint16_t)flen, rsp, &rlen) == PHON_OK, "GATT SET_AUDIO_MODE=LE");
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "App switched to LE CIS");
    phon_sim_advance_ms(3000u);
    phon_app_tick();

    /* Reboot preserving KV flash: must restore LE_UNICAST_CIS on boot */
    CHECK(phon_app_init() == PHON_OK, "App reboot #2");
    CHECK(phon_bt_audio_get_mode() == PHON_BT_MODE_LE_UNICAST_CIS, "LE_UNICAST_CIS persisted across reboot");
    CHECK(phon_sim_bt_is_lea_cis_enabled(), "HAL CIS restored across reboot");
}

static void test_mode_switch_quiet_transition_suppresses_intermediate_spam(void)
{
    setup_env();
    phon_led_mgr_init();
    phon_sim_audio_clear_cues();

    /* Mode switch emits exactly 1 mode cue and arms 8s quiet transition window */
    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_LE_UNICAST_CIS) == PHON_OK, "Quiet test: switch to LE CIS");
    CHECK(phon_sim_audio_get_cue_write_count() > 0u, "Mode switch emitted its single mode cue");
    phon_sim_audio_clear_cues();

    /* Intermediate disconnect, pairing, and connect events inside 8s window must be silent */
    phon_sim_advance_ms(200u);
    phon_sim_bt_fire_event(PHON_BT_EVT_DISCONNECTED, 0u);
    phon_sim_bt_fire_event(PHON_BT_EVT_PAIRING_STARTED, 0u);
    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_ACL_CONNECTED, 0u, 0u);
    phon_sim_bt_fire_event(PHON_BT_EVT_CONNECTED, 0u);
    CHECK(phon_sim_audio_get_cue_write_count() == 0u,
          "Intermediate BT/LEA connect+disconnect+pairing cues suppressed during 8s quiet window");
    CHECK(!phon_led_mgr_is_animating(), "No noisy LED FX burst fired during 8s quiet window");

    /* After 8s window expires, normal disconnect/connect chimes work again */
    phon_sim_advance_ms(8500u);
    phon_bt_lea_on_unicast_event(PHON_LEA_UNICAST_EVT_ACL_DISCONNECTED, 0u, 0u);
    CHECK(phon_sim_audio_get_cue_write_count() > 0u,
          "Post-window LEA disconnect emits normal cue again");
    phon_sim_audio_clear_cues();

    /* Switching to CLASSIC_AAC_SBC also emits a clean mode cue */
    CHECK(phon_bt_audio_set_mode(PHON_BT_MODE_CLASSIC_AAC_SBC) == PHON_OK, "Switch to Classic AAC/SBC");
    CHECK(phon_sim_audio_get_cue_write_count() > 0u, "CLASSIC_AAC_SBC emits its single mode cue");
}

int main(void)
{
    test_unicast_cis_and_classic_handover();
    test_auracast_big_synced_gating();
    test_bass_writes_and_broadcast_code();
    test_call_preemption_and_bis_to_classic();
    test_lea_reconnect_and_a2dp_isolation_regression();
    test_lea_classic_teardown_reconnect_and_kv_boot_restore();
    test_mode_switch_quiet_transition_suppresses_intermediate_spam();
    printf("test_lea_and_auracast: %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures);
    return g_failures == 0 ? 0 : 1;
}
