/*
 * JL7083F6 (br50) USB-C UAC 1.0 Speaker Player (EP3 OUT -> 0xDC8D -> 0xD96F)
 *
 * Bridges JieLi uac1.c / uac_stream.c / pc_spk_file.c into the existing
 * stream.bin 0xDC8D (NODE_UUID_PC_SPK -> PLAY_SYNC -> Vol_PcspkMusic) -> 0xD96F
 * (PHON_PEQ -> LIMITER -> DAC) graph with full 64-band PEQ, Psychoacoustics,
 * Convolver, and HFP/Fit/A2DP arbitration.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "uac_player.h"
#include "a2dp_player.h"
#include "audio_fx_chain.h"
#include "peq_internal.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "phon/hal/pm.h"
#include "phon/hal/types.h"
#include "phon/services/audio_router.h"
#include "phon/services/bt_audio_mgr.h"

#include "app_config.h"
#include "app_msg.h"
#include "system/includes.h"
#include "jlstream.h"
#include "clock_manager.h"
#include "media/audio_base.h"
#include "uac_stream.h"
#include "pc_spk_file.h"
#include "pc_spk_player.h"

#define PHON_UAC_PIPELINE_UUID 0xDC8Du

extern void phon_log(const char *fmt, ...);

static struct {
    struct jlstream *stream;
    bool active;
    bool held;
    bool shutdown;
    uint32_t sample_rate_hz;
    uint8_t bit_depth;
    volatile bool req_open;
    volatile bool req_close;
    volatile bool req_vol;
    volatile uint32_t req_sr;
    volatile uint8_t req_bits;
} g_uac;

static void uac_apply_host_volume(void)
{
    if (!g_uac.active) { return; }
    u16 l_vol = 100u, r_vol = 100u;
    uac_speaker_stream_get_volume(&l_vol, &r_vol);
    u32 avg = ((u32)l_vol + (u32)r_vol) / 2u;
    if (avg > 100u) { avg = 100u; }
    phon_br50_media_sync_node_volume("Vol_PcspkMusic", (int)avg);
}

static void uac_stream_callback(void *arg, int event)
{
    (void)arg;
    if (event == STREAM_EVENT_STOP || event == STREAM_EVENT_PREEMPTED) {
        g_uac.req_close = true;
    }
}

static void uac_close_internal(const char *reason)
{
    if (g_uac.stream != NULL) {
        jlstream_stop(g_uac.stream, 50u);
        jlstream_release(g_uac.stream);
        g_uac.stream = NULL;
    }
    if (g_uac.active) {
        g_uac.active = false;
        g_uac.sample_rate_hz = 0u;
        g_uac.bit_depth = 0u;
        phon_br50_fx_stream_stop();
        clock_free("pc_spk");
        phon_bt_audio_set_uac_active(false, 0u);
        phon_br50_a2dp_hold_for_uac(false);
        phon_log("[PHON:UAC close reason=%s]\n", reason ? reason : "stop");
    }
}

static int uac_open_internal(uint32_t sr, uint8_t bits)
{
    if (g_uac.shutdown || g_uac.held) { return -1; }
    if (sr < 8000u || sr > 96000u) { sr = 48000u; }
    if (bits != 16u && bits != 24u) { bits = 16u; }

    if (g_uac.active && g_uac.sample_rate_hz == sr && g_uac.bit_depth == bits) {
        uac_apply_host_volume();
        return 0;
    }

    uac_close_internal("reopen");
    phon_br50_a2dp_hold_for_uac(true);
    (void)jlstream_init();
    clock_alloc("pc_spk", 96000000u);
    phon_br50_fx_stream_start(sr);

    struct jlstream *st = jlstream_pipeline_parse(PHON_UAC_PIPELINE_UUID, NODE_UUID_PC_SPK);
    if (st == NULL) {
        phon_br50_fx_stream_stop();
        clock_free("pc_spk");
        phon_br50_a2dp_hold_for_uac(false);
        phon_log("[PHON:UAC parse_fail uuid=0x%04x]\n", (unsigned)PHON_UAC_PIPELINE_UUID);
        return -1;
    }

    jlstream_set_scene(st, STREAM_SCENE_PC_SPK);
    jlstream_set_callback(st, NULL, uac_stream_callback);
    phon_peq_worker_bind(st);

    if (jlstream_start(st) != 0) {
        jlstream_release(st);
        phon_br50_fx_stream_stop();
        clock_free("pc_spk");
        phon_br50_a2dp_hold_for_uac(false);
        phon_log("[PHON:UAC start_fail sr=%lu bits=%u]\n", (unsigned long)sr, (unsigned)bits);
        return -1;
    }

    g_uac.stream = st;
    g_uac.active = true;
    g_uac.sample_rate_hz = sr;
    g_uac.bit_depth = bits;
    (void)phon_audio_router_open_stream(PHON_STREAM_USB_UAC, sr, bits);
    phon_bt_audio_set_uac_active(true, sr);
    uac_apply_host_volume();
    phon_log("[PHON:UAC open sr=%lu bits=%u]\n", (unsigned long)sr, (unsigned)bits);
    return 0;
}

/* SDK uac_stream.c message hook (called from USB ISR / sys_hi_timer — non-blocking!) */
void app_send_message(int msg, int arg)
{
    if (msg == APP_MSG_PC_AUDIO_PLAY_OPEN) {
        const uint32_t sr = (uint32_t)(arg & 0x00FFFFFF);
        const uint8_t bits = ((arg >> 28) & 1) ? 24u : 16u;
        g_uac.req_sr = (sr >= 8000u && sr <= 96000u) ? sr : 48000u;
        g_uac.req_bits = bits;
        g_uac.req_close = false;
        g_uac.req_open = true;
    } else if (msg == APP_MSG_PC_AUDIO_PLAY_CLOSE) {
        g_uac.req_open = false;
        g_uac.req_close = true;
    }
}

/* SDK pc_spk_player.h interface used by uac_stream.c */
int pc_spk_player_open(void)
{
    return uac_open_internal(pc_spk_get_fmt_sample_rate(), 16u);
}

void pc_spk_player_close(void)
{
    g_uac.req_open = false;
    g_uac.req_close = true;
}

int pcspk_open_player_by_taskq(void)
{
    g_uac.req_sr = pc_spk_get_fmt_sample_rate();
    g_uac.req_bits = 16u;
    g_uac.req_close = false;
    g_uac.req_open = true;
    return 0;
}

int pcspk_close_player_by_taskq(void)
{
    g_uac.req_open = false;
    g_uac.req_close = true;
    return 0;
}

int pcspk_restart_player_by_taskq(void)
{
    g_uac.req_sr = pc_spk_get_fmt_sample_rate();
    g_uac.req_close = true;
    g_uac.req_open = true;
    return 0;
}

int pcspk_set_volume_by_taskq(void)
{
    g_uac.req_vol = true;
    return 0;
}

bool pc_spk_player_runing(void) { return g_uac.active; }
u8 get_pc_le_audio_flag(void)   { return 0u; }
bool pc_get_status(void)        { return g_uac.active; }

void phon_br50_uac_poll(uint32_t now_ms)
{
    (void)now_ms;
    if (g_uac.shutdown) { return; }
    if (g_uac.req_close) {
        g_uac.req_close = false;
        uac_close_internal("host_stop");
    }
    if (g_uac.req_open && !g_uac.held) {
        const uint32_t sr = g_uac.req_sr;
        const uint8_t bits = g_uac.req_bits;
        g_uac.req_open = false;
        (void)uac_open_internal(sr, bits);
    }
    if (g_uac.req_vol) {
        g_uac.req_vol = false;
        uac_apply_host_volume();
    }
}

void phon_br50_uac_hold(bool hold)
{
    if (g_uac.held == hold) { return; }
    g_uac.held = hold;
    if (hold && g_uac.active) {
        g_uac.req_sr = g_uac.sample_rate_hz;
        g_uac.req_bits = g_uac.bit_depth;
        uac_close_internal("hold");
        g_uac.req_open = (uac_speaker_stream_status() != 0u);
    }
}

void phon_br50_uac_on_usb_detach(void)
{
    g_uac.req_open = false;
    g_uac.req_close = false;
    uac_close_internal("usb_detach");
}

void phon_br50_uac_shutdown(void)
{
    g_uac.shutdown = true;
    g_uac.req_open = false;
    g_uac.req_close = false;
    uac_close_internal("shutdown");
}

bool phon_br50_uac_is_active(void)
{
    return g_uac.active;
}
