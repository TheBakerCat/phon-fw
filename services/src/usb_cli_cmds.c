/*
 * Haylou S40 Clean-Slate Open Firmware — Interactive USB-C CDC CLI Commands
 *
 * Implements CDC CLI parser supporting:
 *   help, status, dfu, rollback, crash, crash clear, dump_maskrom,
 *   key, led_probe [pin], tone <1..16|all>, and cue_volume [0..100].
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/services/usb_console.h"
#include "usb_profile_cmds.h"
#include "s40/services/audio_router.h"
#include "s40/services/anc_mgr.h"
#include "s40/services/battery.h"
#include "s40/services/smart_anc.h"
#include "s40/services/bt_audio_mgr.h"
#include "s40/services/crash_store.h"
#include "s40/services/led_mgr.h"
#include "s40/services/ota_dualbank.h"
#include "s40/services/smart_sleep.h"
#include "s40/bsp/adkey.h"
#include "s40/bsp/board_pins.h"
#include "s40/bsp/led_probe.h"
#include "s40/hal/gpio.h"
#include "s40/hal/adc.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/flash.h"
#include "s40/hal/pm.h"
#include "s40/hal/sram.h"
#include "s40/hal/types.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define S40_STATUS_CHUNK_BYTES 512u
#define S40_STATUS_POLL_MS     10u

static struct {
    bool pending;
    uint32_t base;
    uint32_t offset;
    uint32_t next_ms;
    uint16_t crc;
    s40_h1000_hdr_t header;
} g_status;

void s40_usb_console_status_cancel(void)
{
    g_status.pending = false;
}

void s40_usb_console_status_poll(void)
{
    if (!g_status.pending || (int32_t)(s40_hal_uptime_ms() - g_status.next_ms) < 0) { return; }
    g_status.next_ms = s40_hal_uptime_ms() + S40_STATUS_POLL_MS;
    uint8_t chunk[S40_STATUS_CHUNK_BYTES];
    const uint32_t remaining = g_status.header.el - g_status.offset;
    const uint32_t take = remaining < sizeof(chunk) ? remaining : sizeof(chunk);
    if (s40_hal_flash_read(g_status.base + S40_FLASH_BANK_HDR_SIZE + g_status.offset,
                           chunk, take) != S40_OK) {
        g_status.pending = false;
        s40_log("STATUS flash read failed\n");
        return;
    }
    g_status.crc = s40_crc16_xmodem_update(g_status.crc, chunk, take);
    g_status.offset += take;
    if (g_status.offset < g_status.header.el) { return; }

    s40_h1000_hdr_t current;
    const bool valid = s40_ota_get_active_bank_base() == g_status.base &&
        s40_ota_read_h1000_header(g_status.base, &current) == S40_OK &&
        memcmp(&current, &g_status.header, sizeof(current)) == 0 &&
        g_status.crc == g_status.header.ecrc;
    g_status.pending = false;
    s40_log("SOC=%s BANK=%u (0x%06x) VALID=%u SEQ=%u TENTATIVE=%u UPTIME_MS=%u\n",
            S40_SOC_PART_NUMBER, (g_status.base == S40_FLASH_BANK2_BASE) ? 2u : 1u,
            (unsigned)g_status.base, (unsigned)valid, (unsigned)g_status.header.seq,
            (unsigned)s40_tentative_is_pending(), (unsigned)s40_hal_uptime_ms());
}

static bool cmd_eq(const char *cmd, size_t len, const char *lit)
{
    size_t n = strlen(lit);
    return (len == n) && (strncmp(cmd, lit, n) == 0);
}

int s40_usb_console_handle_command(const char *cmd_line, char *resp_buf, size_t resp_max)
{
    static s40_crash_record_t s_cli_crash;
    if (cmd_line == NULL || resp_buf == NULL || resp_max == 0u) {
        return S40_ERR_ARG;
    }
    resp_buf[0] = '\0';

    while (*cmd_line != '\0' && isspace((unsigned char)*cmd_line)) { cmd_line++; }
    size_t len = strlen(cmd_line);
    while (len > 0u && isspace((unsigned char)cmd_line[len - 1u])) { len--; }
    if (len == 0u) { return S40_OK; }

    char buf[128];
    size_t clen = (len < sizeof(buf) - 1u) ? len : (sizeof(buf) - 1u);
    memcpy(buf, cmd_line, clen);
    buf[clen] = '\0';

    const bool worker_on = cmd_eq(buf, clen, "peq worker on");
    const bool worker_off = cmd_eq(buf, clen, "peq worker off");
    if (worker_on || worker_off || cmd_eq(buf, clen, "peq worker")) {
        const int rc = (worker_on || worker_off) ? s40_hal_eq_worker_set(worker_on) : S40_OK;
        s40_eq_worker_diag_t worker;
        s40_hal_eq_worker_diag(&worker);
        (void)snprintf(resp_buf, resp_max,
                       "PEQ worker enabled=%u attached=%u occupied=%u submitted=%u published=%u discarded=%u cores=0x%x rc=%d\n",
                       (unsigned)worker.enabled, (unsigned)worker.attached, (unsigned)worker.occupied,
                       (unsigned)worker.submitted, (unsigned)worker.published,
                       (unsigned)worker.discarded, (unsigned)worker.cores, rc);
        return rc;
    }
#ifdef S40_AUDIO_TRACE
    int profile_rc;
    if (s40_usb_profile_command(buf, resp_buf, resp_max, &profile_rc)) { return profile_rc; }
#endif

    if (cmd_eq(buf, clen, "help")) {
#ifdef S40_AUDIO_TRACE
        (void)snprintf(resp_buf, resp_max,
            "S40 USB-C CLI: help | status | a2dp | a2dp diag | a2dp dac | ldac diag | lea diag | anc diag | anc smart | anc hum | anc fit | ble diag | sram | sram stacks\n"
            "PEQ: peq diag | peq selftest [64] | peq worker [on|off]\n"
            "Device: dfu | rollback | crash [all|clear] | pwr | hw1_probe [ms|status] | led <red|white|both|off|auto> | dump_maskrom | key | led_probe [pin] | "
            "tone <1..16|all> | cue_volume [0..100]\n"
            "Profiling: audio profile <start|stop> | peq bench <bands> | peq profile <bands> | "
            "peq clock | peq dac <first|event> | ldac profile | a2dp trace [index] | a2dp waits <index>\n"
            "DAC: a2dp dac profile | a2dp dac trace <start|history> <index> | a2dp balance [index]\n");
#else
        (void)snprintf(resp_buf, resp_max,
            "S40 USB-C CLI: help | status | a2dp | a2dp diag | a2dp dac | ldac diag | lea diag | anc diag | anc smart | anc hum | anc fit | ble diag | sram | sram stacks\n"
            "PEQ: peq diag | peq selftest [64] | peq worker [on|off]\n"
            "Device: dfu | rollback | crash [all|clear] | pwr | hw1_probe [ms|status] | led <red|white|both|off|auto> | dump_maskrom | key | led_probe [pin] | "
            "tone <1..16|all> | cue_volume [0..100]\n");
#endif
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "peq diag")) {
        s40_eq_diag_t diag;
        if (!s40_hal_eq_diagnostics(&diag)) {
            (void)snprintf(resp_buf, resp_max, "PEQ diagnostics unavailable\n");
            return S40_ERR_STATE;
        }
#ifdef S40_AUDIO_TRACE
        (void)snprintf(resp_buf, resp_max,
                       "PEQ active=%u pending=%u fault=%u rate=%u gen=%u/%u frames=%u fades=%u jobs=%u failures=%u "
                       "sections=%u+%u max_input_frames=%u native64=%u\n"
                       "PEQ timing peak_us=%u frame_peak_us=%u late=%u clock_errors=%u\n"
                       "PEQ pcm sampled_blocks=%u peak_in=%u/%u peak_out=%u/%u rail_in=%u/%u rail_out=%u/%u\n"
                       "PEQ edge step_in=%u/%u step_out=%u/%u\n"
                       "PEQ dac min_frames=%d/%d max_frames=%d/%d samples=%u/%u le64=%u/%u le0=%u/%u\n",
                       (unsigned)diag.active, (unsigned)diag.pending, (unsigned)diag.fault,
                       (unsigned)diag.sample_rate_hz, (unsigned)diag.active_generation,
                       (unsigned)diag.requested_generation, (unsigned)diag.frames_processed,
                       (unsigned)diag.crossfades_completed, (unsigned)diag.hardware_jobs,
                       (unsigned)diag.hardware_failures, (unsigned)diag.sections[0],
                       (unsigned)diag.sections[1], (unsigned)diag.max_input_frames, (unsigned)diag.native64,
                       (unsigned)diag.peak_us,
                       (unsigned)diag.frame_peak_us, (unsigned)diag.late_blocks,
                       (unsigned)diag.clock_errors, (unsigned)diag.measured_blocks,
                       (unsigned)diag.pcm_in.peak[0], (unsigned)diag.pcm_in.peak[1],
                       (unsigned)diag.pcm_out.peak[0], (unsigned)diag.pcm_out.peak[1],
                       (unsigned)diag.pcm_in.rail_samples[0], (unsigned)diag.pcm_in.rail_samples[1],
                       (unsigned)diag.pcm_out.rail_samples[0], (unsigned)diag.pcm_out.rail_samples[1],
                       (unsigned)diag.pcm_in.boundary_step[0], (unsigned)diag.pcm_in.boundary_step[1],
                       (unsigned)diag.pcm_out.boundary_step[0], (unsigned)diag.pcm_out.boundary_step[1],
                       diag.dac_before.min_frames, diag.dac_after.min_frames,
                       diag.dac_before.max_frames, diag.dac_after.max_frames,
                       diag.dac_before.samples, diag.dac_after.samples,
                       diag.dac_before.at_most_64, diag.dac_after.at_most_64,
                       diag.dac_before.nonpositive, diag.dac_after.nonpositive);
#else
        (void)snprintf(resp_buf, resp_max,
                       "PEQ active=%u pending=%u fault=%u rate=%u gen=%u/%u frames=%u fades=%u jobs=%u failures=%u "
                       "sections=%u+%u max_input_frames=%u native64=%u\n"
                       "PEQ dac min_frames=%d/%d max_frames=%d/%d samples=%u/%u le64=%u/%u le0=%u/%u\n",
                       (unsigned)diag.active, (unsigned)diag.pending, (unsigned)diag.fault,
                       (unsigned)diag.sample_rate_hz, (unsigned)diag.active_generation,
                       (unsigned)diag.requested_generation, (unsigned)diag.frames_processed,
                       (unsigned)diag.crossfades_completed, (unsigned)diag.hardware_jobs,
                       (unsigned)diag.hardware_failures, (unsigned)diag.sections[0],
                       (unsigned)diag.sections[1], (unsigned)diag.max_input_frames, (unsigned)diag.native64,
                       diag.dac_before.min_frames, diag.dac_after.min_frames,
                       diag.dac_before.max_frames, diag.dac_after.max_frames,
                       diag.dac_before.samples, diag.dac_after.samples,
                       diag.dac_before.at_most_64, diag.dac_after.at_most_64,
                       diag.dac_before.nonpositive, diag.dac_after.nonpositive);
#endif
        return S40_OK;
    }
    const bool native_test = cmd_eq(buf, clen, "peq selftest 64");
    if (native_test || cmd_eq(buf, clen, "peq selftest")) {
        if (s40_bt_audio_is_streaming() || s40_bt_audio_is_in_call()) {
            (void)snprintf(resp_buf, resp_max, "PEQ selftest busy: stop audio and calls\n");
            return S40_ERR_BUSY;
        }
        s40_eq_selftest_t result;
        const int rc = native_test ? s40_hal_eq_selftest64(&result) : s40_hal_eq_selftest(&result);
        if (rc == S40_ERR_NOSUP) {
            (void)snprintf(resp_buf, resp_max, "PEQ selftest unavailable\n");
            return rc;
        }
        if (native_test) {
            (void)snprintf(resp_buf, resp_max,
                           "PEQ64 selftest rc=%d run=%d/%d frames=%u time_us=%u/%u max_error=%u/%u enabled=%u\n",
                           rc, result.run_rc[0], result.run_rc[1], result.frames,
                           (unsigned)result.pass_us[0], (unsigned)result.pass_us[1],
                           (unsigned)result.max_error[0], (unsigned)result.max_error[1],
                           (unsigned)(rc == S40_OK));
            return rc;
        }
        (void)snprintf(resp_buf, resp_max,
                       "PEQ selftest rc=%d run=%d/%d sections=32+32 frames=64 bytes=512 time_us=%u/%u max_error=%u/%u\n"
                       "PEQ pass1 L=%d,%d,%d R=%d,%d,%d expected L=262144,131072,65536 R=65536,-32768,16384\n"
                       "PEQ pass2 L=%d,%d,%d R=%d,%d,%d expected L=131072,65536,32768 R=16384,-8192,4096\n",
                       rc, result.run_rc[0], result.run_rc[1],
                       (unsigned)result.pass_us[0], (unsigned)result.pass_us[1],
                       (unsigned)result.max_error[0], (unsigned)result.max_error[1],
                       (int)result.left[0][0], (int)result.left[0][1], (int)result.left[0][2],
                       (int)result.right[0][0], (int)result.right[0][1], (int)result.right[0][2],
                       (int)result.left[1][0], (int)result.left[1][1], (int)result.left[1][2],
                       (int)result.right[1][0], (int)result.right[1][1], (int)result.right[1][2]);
        return rc;
    }
    int smart_rc = 0;
    if (s40_usb_smart_anc_cmd(buf, resp_buf, resp_max, &smart_rc)) { return smart_rc; }
    if (cmd_eq(buf, clen, "anc diag")) {
        s40_anc_diag_t diag;
        s40_anc_hw_diag_t hw;
        s40_anc_get_diagnostics(&diag);
        s40_hal_anc_hw_diag(&hw);
        (void)snprintf(resp_buf, resp_max,
                       "ANC selected=%u backend=%s factory_gain_rc=%d factory_coeff_rc=%d\n"
                       "ANC hw sdk_mode=%u setup_rc=%d switch_rc=%d hfp=%u transition=%u core=%u dac_con1=%08x\n"
                       "ANC vfs gain rc=%d size=%u addr=%08x expected=%08x compared=%u\n"
                       "ANC vfs coeff rc=%d size=%u addr=%08x expected=%08x compared=%u\n"
                       "ANC db gain rc=%d addr=%08x bytes=%u coeff rc=%d addr=%08x bytes=%u\n"
                       "ANC scene rc=%d id=%u FF/FB/CMP/TRANS L=%u/%u/%u/%u R=%u/%u/%u/%u\n",
                       (unsigned)s40_anc_get_mode(), diag.backend_ready ? "ready" : "unavailable",
                       diag.gains_result, diag.coefficients_result,
                       (unsigned)hw.sdk_mode, hw.setup_result, hw.switch_result,
                       (unsigned)hw.hfp_reserved, (unsigned)hw.settling,
                       (unsigned)hw.core_active, (unsigned)hw.dac_con1,
                       diag.gains_vfs.result, (unsigned)diag.gains_vfs.file_size,
                       (unsigned)diag.gains_vfs.mapped_address, (unsigned)diag.gains_vfs.expected_address,
                       (unsigned)diag.gains_vfs.bytes_compared,
                       diag.coefficients_vfs.result, (unsigned)diag.coefficients_vfs.file_size,
                       (unsigned)diag.coefficients_vfs.mapped_address,
                       (unsigned)diag.coefficients_vfs.expected_address,
                       (unsigned)diag.coefficients_vfs.bytes_compared,
                       diag.gains_db.result, (unsigned)diag.gains_db.payload_address,
                       (unsigned)diag.gains_db.payload_size,
                       diag.coefficients_db.result, (unsigned)diag.coefficients_db.payload_address,
                       (unsigned)diag.coefficients_db.payload_size,
                       diag.coeff_layout_result, (unsigned)diag.coeff_layout.scene,
                       (unsigned)diag.coeff_layout.sections[0][0], (unsigned)diag.coeff_layout.sections[0][1],
                       (unsigned)diag.coeff_layout.sections[0][2], (unsigned)diag.coeff_layout.sections[0][3],
                       (unsigned)diag.coeff_layout.sections[1][0], (unsigned)diag.coeff_layout.sections[1][1],
                       (unsigned)diag.coeff_layout.sections[1][2], (unsigned)diag.coeff_layout.sections[1][3]);
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "a2dp")) {
        if (s40_bt_audio_get_mode() > S40_BT_MODE_CLASSIC_AAC_SBC || !s40_bt_audio_is_streaming()) {
            (void)snprintf(resp_buf, resp_max, "A2DP idle\n");
            return S40_OK;
        }
        const char *codec = "unknown";
        switch (s40_bt_audio_get_active_codec()) {
        case S40_BT_A2DP_CODEC_SBC:  codec = "SBC"; break;
        case S40_BT_A2DP_CODEC_AAC:  codec = "AAC"; break;
        case S40_BT_A2DP_CODEC_LDAC: codec = "LDAC"; break;
        }
        (void)snprintf(resp_buf, resp_max, "A2DP playing codec=%s rate=%u Hz\n",
                       codec, (unsigned)s40_bt_audio_get_sample_rate_hz());
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "a2dp diag")) {
        s40_a2dp_snapshot_t snapshot;
        if (s40_hal_bt_a2dp_snapshot(&snapshot)) {
#ifdef S40_AUDIO_TRACE
            (void)snprintf(resp_buf, resp_max,
                "A2DP uptime_ms=%u stack=%d graph=%u dec_queue=%d mute=%u dac=%u rate=%d frames=%d hrp=%u swp=%u\n"
                "A2DP fmt source=%u decoder=%u/%u sync=%u/%u->%u/%u convert=%u/%u mixer=%u/%u dac_in=%u/%u dac_sel=%u\n"
                "A2DP state streaming=%u sleep=%u nodes=0x%x thread=0x%04x source=0x%04x decoder=0x%04x/0x%04x dac=0x%04x/0x%04x\n"
                "A2DP flow media=%u repair=%u empty=%u seq=%u rtp=%u max_pkt=%u dac=%u nonzero=%u dac_mute=%u\n"
                "A2DP pcm dec=%u/%u plc=%u/%u sync=%u/%u vol=%u/%u dec_fill=%u\n",
                (unsigned)s40_hal_uptime_ms(), snapshot.stack_state, snapshot.graph_state,
                snapshot.decoder_queue_frames, (unsigned)snapshot.source_muted, (unsigned)snapshot.dac_running,
                snapshot.dac_rate_hz, snapshot.dac_frames, snapshot.dac_read_ptr, snapshot.dac_write_ptr,
                snapshot.source_rate_hz, snapshot.decoder_out.rate_hz, snapshot.decoder_out.bits,
                snapshot.sync_in.rate_hz, snapshot.sync_in.bits, snapshot.sync_out.rate_hz, snapshot.sync_out.bits,
                snapshot.convert_in.bits, snapshot.convert_out.bits,
                snapshot.mixer_out.rate_hz, snapshot.mixer_out.bits,
                snapshot.dac_in.rate_hz, snapshot.dac_in.bits, snapshot.dac_rate_sel,
                (unsigned)s40_bt_audio_is_streaming(), (unsigned)s40_smart_sleep_get_tier(),
                snapshot.node_presence, snapshot.thread_state, snapshot.source_node_state,
                snapshot.decoder_node_state, snapshot.decoder_input_state,
                snapshot.dac_node_state, snapshot.dac_input_state,
                snapshot.flow.media_packets, snapshot.flow.repair_packets, snapshot.flow.empty_pulls,
                snapshot.flow.rtp_sequence, snapshot.flow.rtp_timestamp, snapshot.flow.max_packet_bytes,
                snapshot.flow.dac_blocks,
                snapshot.flow.dac_signal_blocks,
                snapshot.flow.dac_digital_mute,
                snapshot.flow.decoder_out.blocks, snapshot.flow.decoder_out.nonzero,
                snapshot.flow.plc_out.blocks, snapshot.flow.plc_out.nonzero,
                snapshot.flow.sync_out.blocks, snapshot.flow.sync_out.nonzero,
                snapshot.flow.volume_out.blocks, snapshot.flow.volume_out.nonzero,
                snapshot.flow.decoder_fill);
#else
            (void)snprintf(resp_buf, resp_max,
                "A2DP uptime_ms=%u stack=%d graph=%u dec_queue=%d mute=%u dac=%u rate=%d frames=%d hrp=%u swp=%u\n"
                "A2DP fmt source=%u decoder=%u/%u sync=%u/%u->%u/%u convert=%u/%u mixer=%u/%u dac_in=%u/%u dac_sel=%u\n"
                "A2DP state streaming=%u sleep=%u nodes=0x%x thread=0x%04x source=0x%04x decoder=0x%04x/0x%04x dac=0x%04x/0x%04x\n"
                "A2DP flow media=%u repair=%u empty=%u seq=%u rtp=%u max_pkt=%u dac=%u dac_mute=%u\n",
                (unsigned)s40_hal_uptime_ms(), snapshot.stack_state, snapshot.graph_state,
                snapshot.decoder_queue_frames, (unsigned)snapshot.source_muted, (unsigned)snapshot.dac_running,
                snapshot.dac_rate_hz, snapshot.dac_frames, snapshot.dac_read_ptr, snapshot.dac_write_ptr,
                snapshot.source_rate_hz, snapshot.decoder_out.rate_hz, snapshot.decoder_out.bits,
                snapshot.sync_in.rate_hz, snapshot.sync_in.bits, snapshot.sync_out.rate_hz, snapshot.sync_out.bits,
                snapshot.convert_in.bits, snapshot.convert_out.bits,
                snapshot.mixer_out.rate_hz, snapshot.mixer_out.bits,
                snapshot.dac_in.rate_hz, snapshot.dac_in.bits, snapshot.dac_rate_sel,
                (unsigned)s40_bt_audio_is_streaming(), (unsigned)s40_smart_sleep_get_tier(),
                snapshot.node_presence, snapshot.thread_state, snapshot.source_node_state,
                snapshot.decoder_node_state, snapshot.decoder_input_state,
                snapshot.dac_node_state, snapshot.dac_input_state,
                snapshot.flow.media_packets, snapshot.flow.repair_packets, snapshot.flow.empty_pulls,
                snapshot.flow.rtp_sequence, snapshot.flow.rtp_timestamp, snapshot.flow.max_packet_bytes,
                snapshot.flow.dac_blocks,
                snapshot.flow.dac_digital_mute);
#endif
        } else {
            (void)snprintf(resp_buf, resp_max, "A2DP graph unavailable\n");
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "a2dp dac")) {
        s40_a2dp_snapshot_t snapshot;
        if (!s40_hal_bt_a2dp_snapshot(&snapshot)) {
            (void)snprintf(resp_buf, resp_max, "A2DP graph unavailable\n");
            return S40_OK;
        }
        const s40_dac_queue_diag_t *queue = &snapshot.flow.dac_after_write;
#ifdef S40_AUDIO_TRACE
        (void)snprintf(resp_buf, resp_max,
                       "A2DP DAC queued=%d after_write_min=%d after_write_max=%d samples=%u le64=%u le0=%u "
                       "peak_gap_us=%u gaps_ge20ms=%u sys_hz=%u\n",
                       snapshot.dac_frames, queue->min_frames, queue->max_frames, queue->samples,
                       queue->at_most_64, queue->nonpositive,
                       (unsigned)snapshot.flow.dac_peak_gap_us,
                       (unsigned)snapshot.flow.dac_gaps_at_least_20ms,
                       (unsigned)snapshot.sys_clock_hz);
#else
        (void)snprintf(resp_buf, resp_max,
                       "A2DP DAC queued=%d after_write_min=%d after_write_max=%d samples=%u le64=%u le0=%u "
                       "sys_hz=%u\n",
                       snapshot.dac_frames, queue->min_frames, queue->max_frames, queue->samples,
                       queue->at_most_64, queue->nonpositive,
                       (unsigned)snapshot.sys_clock_hz);
#endif
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "lea diag")) {
        if (!s40_hal_bt_lea_diag(resp_buf, resp_max)) {
            (void)snprintf(resp_buf, resp_max, "LEA diagnostics unavailable\n");
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "ldac diag")) {
        if (!s40_hal_bt_ldac_diag(resp_buf, resp_max)) {
            (void)snprintf(resp_buf, resp_max, "LDAC diagnostics unavailable\n");
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "ble diag")) {
        s40_ble_diag_t diag;
        if (s40_hal_ble_diag(&diag)) {
            int used = snprintf(resp_buf, resp_max,
                "BLE stage=%s adv_requested=%u connected=%u HCI_2036_39=%02x/%02x/%02x/%02x\n"
                "BLE restart requested=%u tried=%u rc=%d commands=%u\n",
                diag.stage, (unsigned)diag.adv_requested, (unsigned)diag.connected,
                (unsigned)diag.adv_status[0], (unsigned)diag.adv_status[1],
                (unsigned)diag.adv_status[2], (unsigned)diag.adv_status[3],
                (unsigned)diag.restart_requests, (unsigned)diag.restart_attempts,
                diag.restart_rc, (unsigned)diag.commands);
            const struct {
                const char *event;
                const s40_ble_hci_sample_t *sample;
                const char *value;
            } trace[] = {
                {"connect", &diag.connect, "interval"},
                {"adv_end", &diag.advertising_end, "set"},
                {"disconnect", &diag.disconnect, "reason"},
                {"phy", &diag.phy, "phys"},
            };
            for (size_t i = 0u; i < sizeof(trace) / sizeof(trace[0]); ++i) {
                if (used < 0 || (size_t)used >= resp_max) { break; }
                const s40_ble_hci_sample_t *s = trace[i].sample;
                if (s->count == 0u) { continue; }
                const int n = snprintf(resp_buf + used, resp_max - (size_t)used,
                    "BLE raw %s n=%u ms=%u sub=%02x status=%02x handle=%04x %s=%04x\n",
                    trace[i].event, (unsigned)s->count, (unsigned)s->uptime_ms,
                    (unsigned)s->subevent, (unsigned)s->status, (unsigned)s->handle,
                    trace[i].value, (unsigned)s->value);
                if (n < 0) { break; }
                used += n;
            }
        } else {
            (void)snprintf(resp_buf, resp_max, "BLE diagnostics unavailable\n");
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "sram")) {
        s40_sram_stats_t sram;
        s40_hal_sram_get(&sram);
        if (!sram.physical_valid) {
            (void)snprintf(resp_buf, resp_max, "SRAM metrics unavailable\n");
            return S40_OK;
        }
        (void)snprintf(resp_buf, resp_max,
            "SRAM RAM0=[0x%08lx,0x%08lx) static=%u B\n"
            "SRAM BSS=[0x%08lx,0x%08lx) size=%u B\n"
            "SRAM static includes data=%u ram_code=%u overlay_reserved=%u B\n"
            "SRAM heap=[0x%08lx,0x%08lx) capacity=%u B\n"
            "SRAM physical pool total=%u used=%u free=%u sampled_min_free=%u sampled_peak_used=%u B samples=%u\n",
            (unsigned long)sram.ram_begin, (unsigned long)sram.ram_end, (unsigned)sram.static_bytes,
            (unsigned long)sram.bss_begin, (unsigned long)sram.bss_end,
            (unsigned)(sram.bss_end - sram.bss_begin),
            (unsigned)sram.data_bytes, (unsigned)sram.ram_code_bytes, (unsigned)sram.overlay_reserved_bytes,
            (unsigned long)sram.heap_begin, (unsigned long)sram.heap_end,
            (unsigned)(sram.heap_end - sram.heap_begin), (unsigned)sram.physical_total,
            (unsigned)sram.physical_used, (unsigned)sram.physical_free, (unsigned)sram.physical_free_low,
            (unsigned)(sram.physical_total - sram.physical_free_low), (unsigned)sram.samples);
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "sram stacks")) {
        static s40_sram_stack_t stacks[8];
        const unsigned count = s40_hal_sram_get_stacks(stacks, sizeof(stacks) / sizeof(stacks[0]));
        if (count == 0u) {
            (void)snprintf(resp_buf, resp_max, "SRAM stack metrics unavailable\n");
            return S40_OK;
        }
        size_t used = 0;
        for (unsigned i = 0u; i < count; ++i) {
            const int n = snprintf(resp_buf + used, resp_max - used,
                "STACK %s used=%u capacity=%u sampled_peak=%u B\n",
                stacks[i].name, (unsigned)stacks[i].used_bytes,
                (unsigned)stacks[i].max_bytes, (unsigned)stacks[i].sampled_peak_bytes);
            if (n < 0 || (size_t)n >= resp_max - used) { break; }
            used += (size_t)n;
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "status")) {
        if (g_status.pending) {
            (void)snprintf(resp_buf, resp_max, "STATUS checking\n");
            return S40_OK;
        }
        const uint32_t base = s40_ota_get_active_bank_base();
        s40_h1000_hdr_t hdr;
        memset(&hdr, 0, sizeof(hdr));
        if (s40_ota_read_h1000_header(base, &hdr) != S40_OK) {
            (void)snprintf(resp_buf, resp_max,
                "SOC=%s BANK=%u (0x%06x) VALID=0 SEQ=%u TENTATIVE=%u UPTIME_MS=%u\n",
                S40_SOC_PART_NUMBER, (base == S40_FLASH_BANK2_BASE) ? 2u : 1u,
                (unsigned)base, (unsigned)hdr.seq,
                (unsigned)s40_tentative_is_pending(), (unsigned)s40_hal_uptime_ms());
            return S40_OK;
        }
        g_status.base = base;
        g_status.header = hdr;
        g_status.offset = 0u;
        g_status.crc = 0u;
        g_status.next_ms = s40_hal_uptime_ms();
        g_status.pending = true;
        (void)snprintf(resp_buf, resp_max, "STATUS checking\n");
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "key")) {
        const uint16_t raw = s40_hal_adc_read_adkey_raw(true);
        (void)snprintf(resp_buf, resp_max, "KEY raw=%u mask=0x%02x\n",
                       (unsigned)raw, (unsigned)s40_adkey_decode_raw(raw));
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "cue_volume") ||
        (strncmp(buf, "cue_volume", 10u) == 0 && isspace((unsigned char)buf[10]))) {
        bool enabled;
        uint8_t volume;
        uint32_t mask;
        s40_cues_get_config(&enabled, &volume, &mask);

        if (buf[10] != '\0') {
            char *end;
            const long requested = strtol(&buf[10], &end, 10);
            if (end == &buf[10] || *end != '\0' || requested < 0 || requested > 100) {
                (void)snprintf(resp_buf, resp_max, "ERR: usage cue_volume [0..100]\n");
                return S40_ERR_ARG;
            }
            volume = (uint8_t)requested;
            (void)s40_cues_set_config(enabled, volume, mask);
        }
        (void)snprintf(resp_buf, resp_max, "CUE volume=%u%%\n", (unsigned)volume);
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "dfu")) {
        (void)snprintf(resp_buf, resp_max, "Entering MaskROM USB DFU...\n");
        s40_log("%s", resp_buf);
        (void)s40_cues_play(S40_CUE_DFU_OR_OTA, true);
        s40_hal_pm_reboot_maskrom_dfu();
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "rollback")) {
        int rc = s40_ota_force_rollback();
        (void)snprintf(resp_buf, resp_max, "Rollback result=%d\n", rc);
        return rc;
    }
    if (cmd_eq(buf, clen, "crash clear")) {
        s40_crash_clear();
        (void)snprintf(resp_buf, resp_max, "Crash sector 0x1f4000 cleared.\n");
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "crash all")) {
        const uint8_t cnt = s40_crash_slot_count();
        if (cnt == 0u) {
            (void)snprintf(resp_buf, resp_max, "CRASH: 0 slots recorded in 0x1f4000\n");
            return S40_OK;
        }
        size_t used = (size_t)snprintf(resp_buf, resp_max,
            "CRASH slots=%u unread=%u silent_boot=%u\n",
            (unsigned)cnt, s40_crash_has_unread() ? 1u : 0u,
            s40_crash_is_silent_boot() ? 1u : 0u);
        for (uint8_t i = 0u; i < cnt && used < resp_max; i++) {
            if (s40_crash_read_slot(i, (uint8_t *)&s_cli_crash, (uint32_t)sizeof(s_cli_crash)) <= 0) {
                break;
            }
            const int n = snprintf(resp_buf + used, resp_max - used,
                "  #%u bank=0x%06x up=%ums RETI=0x%08x RETS=0x%08x PSR=0x%08x LOG=\"%s\"\n",
                (unsigned)i, (unsigned)s_cli_crash.active_bank_base,
                (unsigned)s_cli_crash.uptime_ms, (unsigned)s_cli_crash.reti,
                (unsigned)s_cli_crash.rets, (unsigned)s_cli_crash.psr, s_cli_crash.last_log);
            if (n < 0 || (size_t)n >= resp_max - used) { break; }
            used += (size_t)n;
        }
        s40_crash_mark_read();
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "crash")) {
        const uint8_t cnt = s40_crash_slot_count();
        if (cnt == 0u ||
            s40_crash_read_last((uint8_t *)&s_cli_crash, (uint32_t)sizeof(s_cli_crash)) <= 0) {
            (void)snprintf(resp_buf, resp_max, "CRASH: none recorded in 0x1f4000\n");
        } else {
            (void)snprintf(resp_buf, resp_max,
                "CRASH @0x1f4000 (slots=%u unread=%u silent=%u): bank=0x%06x up=%ums RETI=0x%08x RETS=0x%08x PSR=0x%08x LOG=\"%s\"\n",
                (unsigned)cnt, s40_crash_has_unread() ? 1u : 0u,
                s40_crash_is_silent_boot() ? 1u : 0u,
                (unsigned)s_cli_crash.active_bank_base, (unsigned)s_cli_crash.uptime_ms,
                (unsigned)s_cli_crash.reti, (unsigned)s_cli_crash.rets,
                (unsigned)s_cli_crash.psr, s_cli_crash.last_log);
            s40_crash_mark_read();
        }
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "pwr")) {
        s40_hw1_power_snap_t pwr;
        (void)s40_hw1_probe_capture_power(&pwr);
        (void)s40_hw1_probe_format_power(&pwr, resp_buf, resp_max);
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "bat") || cmd_eq(buf, clen, "bat diag")) {
        s40_battery_telemetry_t bt;
        s40_battery_get_telemetry(&bt);
        const uint16_t vbat_raw = s40_hal_adc_read_vbat_raw();
        const uint16_t vbg_raw  = s40_hal_adc_read_vbg_raw();
        (void)snprintf(resp_buf, resp_max,
            "BAT pct=%u%% term=%umV vocv=%umV raw=%u/%u load=%umA rem=%umin flags=0x%02x vbus=%u\n",
            (unsigned)bt.percent_1pct, (unsigned)bt.terminal_mv, (unsigned)bt.vocv_mv,
            (unsigned)vbat_raw, (unsigned)vbg_raw, (unsigned)bt.est_load_ma,
            (unsigned)bt.remaining_min, (unsigned)bt.charging_flags,
            s40_hal_pm_is_vbus_present() ? 1u : 0u);
        return S40_OK;
    }
    if (strncmp(buf, "led", 3u) == 0 && (buf[3] == '\0' || isspace((unsigned char)buf[3]))) {
        const char *arg = &buf[3];
        while (*arg != '\0' && isspace((unsigned char)*arg)) { arg++; }
        if (strcmp(arg, "off") == 0) {
            s40_led_mgr_set_manual(true, false, false);
            (void)snprintf(resp_buf, resp_max, "LED: MANUAL OFF (PC03=HIGHZ PB04=HIGHZ)\n");
            return S40_OK;
        }
        if (strcmp(arg, "red") == 0) {
            s40_led_mgr_set_manual(true, true, false);
            (void)snprintf(resp_buf, resp_max, "LED: MANUAL RED (PC03=HIGH_2MA4 PB04=HIGHZ)\n");
            return S40_OK;
        }
        if (strcmp(arg, "white") == 0) {
            s40_led_mgr_set_manual(true, false, true);
            (void)snprintf(resp_buf, resp_max, "LED: MANUAL WHITE (PC03=HIGHZ PB04=HIGH_2MA4)\n");
            return S40_OK;
        }
        if (strcmp(arg, "both") == 0) {
            s40_led_mgr_set_manual(true, true, true);
            (void)snprintf(resp_buf, resp_max, "LED: MANUAL BOTH (PC03=HIGH_2MA4 PB04=HIGH_2MA4)\n");
            return S40_OK;
        }
        if (strcmp(arg, "auto") == 0) {
            s40_led_mgr_set_manual(false, false, false);
            (void)snprintf(resp_buf, resp_max, "LED: AUTO (managed by led_mgr)\n");
            return S40_OK;
        }
        (void)snprintf(resp_buf, resp_max, "ERR: usage led <red|white|both|off|auto>\n");
        return S40_ERR_ARG;
    }
    if (strncmp(buf, "hw1_probe", 9u) == 0 && (buf[9] == '\0' || isspace((unsigned char)buf[9]))) {
        static s40_hw1_probe_result_t s_cli_hw1;
        const char *arg = &buf[9];
        while (*arg != '\0' && isspace((unsigned char)*arg)) { arg++; }
        if (strcmp(arg, "status") == 0) {
            if (s40_hw1_probe_is_running()) {
                (void)snprintf(resp_buf, resp_max, "HW1: running\n");
                return S40_OK;
            }
            if (!s40_hw1_probe_get_last(&s_cli_hw1)) {
                (void)snprintf(resp_buf, resp_max, "HW1: no result yet (run 'hw1_probe')\n");
                return S40_OK;
            }
            (void)s40_hw1_probe_format_report(&s_cli_hw1, resp_buf, resp_max);
            return S40_OK;
        }
        uint32_t dur_ms = S40_HW1_DEFAULT_DURATION_MS;
        if (*arg != '\0') {
            char *endp = NULL;
            long val = strtol(arg, &endp, 10);
            if (endp == arg || *endp != '\0' || val < 100 || val > 15000) {
                (void)snprintf(resp_buf, resp_max, "ERR: usage hw1_probe [100..15000|status]\n");
                return S40_ERR_ARG;
            }
            dur_ms = (uint32_t)val;
        }
        int hrc = s40_hw1_probe_run(dur_ms, &s_cli_hw1);
        if (hrc != S40_OK) {
            (void)snprintf(resp_buf, resp_max, "HW1: busy (rc=%d)\n", hrc);
            return hrc;
        }
        (void)s40_hw1_probe_format_report(&s_cli_hw1, resp_buf, resp_max);
        return S40_OK;
    }
    if (cmd_eq(buf, clen, "dump_maskrom")) {
        size_t rom_sz = 0u;
        const uint8_t *rom = s40_hal_maskrom_ptr(&rom_sz);
        uint16_t crc = (rom != NULL && rom_sz > 0u) ? s40_crc16_xmodem(rom, rom_sz) : 0u;
        (void)snprintf(resp_buf, resp_max, "MASKROM size=%u CRC16=0x%04x\n",
                       (unsigned)rom_sz, (unsigned)crc);
        return S40_OK;
    }
    if (strncmp(buf, "led_probe", 9u) == 0 && (buf[9] == '\0' || isspace((unsigned char)buf[9]))) {
        const char *arg = &buf[9];
        while (*arg != '\0' && isspace((unsigned char)*arg)) { arg++; }
        int pin_req = -1;
        if (*arg != '\0') {
            char *endp = NULL;
            long val = strtol(arg, &endp, 0);
            if (endp == arg || *endp != '\0' || val < 0 || val > 255) {
                (void)snprintf(resp_buf, resp_max, "ERR: invalid led_probe pin\n");
                return S40_ERR_ARG;
            }
            pin_req = (int)val;
        }
        int prc = s40_led_probe_step(pin_req, resp_buf, resp_max);
        return (prc >= 0) ? S40_OK : prc;
    }
    if (strncmp(buf, "tone", 4u) == 0 && isspace((unsigned char)buf[4])) {
        const char *arg = &buf[4];
        while (*arg != '\0' && isspace((unsigned char)*arg)) { arg++; }
        if (strcmp(arg, "all") == 0) {
            for (unsigned id = 1u; id <= S40_CUE_COUNT; id++) {
                (void)s40_cues_play((s40_cue_id_t)id, true);
            }
            (void)snprintf(resp_buf, resp_max, "TONE: played all %u cues\n", (unsigned)S40_CUE_COUNT);
            return S40_OK;
        }
        char *endp = NULL;
        long id = strtol(arg, &endp, 10);
        if (endp == arg || *endp != '\0' || id < 1 || id > (long)S40_CUE_COUNT) {
            (void)snprintf(resp_buf, resp_max, "ERR: usage tone <1..16|all>\n");
            return S40_ERR_ARG;
        }
        int trc = s40_cues_play((s40_cue_id_t)id, true);
        (void)snprintf(resp_buf, resp_max, "TONE %ld (%s, %u ms) rc=%d\n",
                       id, s40_cue_synth_name((s40_cue_id_t)id),
                       (unsigned)s40_cue_synth_duration_ms((s40_cue_id_t)id), trc);
        return trc;
    }

    (void)snprintf(resp_buf, resp_max, "ERR: unknown command '%s' (try 'help')\n", buf);
    return S40_ERR_ARG;
}
