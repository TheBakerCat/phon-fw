#include "hfp_audio.h"
#include "anc_backend.h"

#include <errno.h>
#include <string.h>

#include "system/includes.h"
#include "a2dp_player.h"
#include "audio_config.h"
#include "btctrler/classic/hci_lmp.h"
#include "btstack/avctp_user.h"
#include "clock_manager.h"
#include "jlstream.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"

#define PHON_HFP_PIPELINE      0xBA11u
#define PHON_HFP_SCO_CLOSED    0xFFu
#define PHON_HFP_LINK_MS       250u
#define PHON_HFP_ADC_MS        750u
#define PHON_HFP_START_MS      1500u

enum { HFP_RX, HFP_TX, HFP_DIRECTIONS };

extern void phon_log(const char *fmt, ...);

static struct {
    struct jlstream *stream[HFP_DIRECTIONS];
    uint8_t peer[6];
    uint8_t accepted;
    uint8_t running;
    bool linked;
    bool waiting_link;
    bool waiting_adc;
    bool clock_held;
    uint32_t generation;
    uint32_t deadline_ms;
    uint32_t last_report_ms;
} g_hfp;

bool phon_br50_hfp_is_active(void)
{
    return g_hfp.linked || g_hfp.clock_held || g_hfp.running != 0u ||
           g_hfp.waiting_link || g_hfp.waiting_adc;
}

static void hfp_release_audio(void)
{
    ++g_hfp.generation;
    for (int dir = HFP_TX; dir >= HFP_RX; --dir) {
        if (g_hfp.stream[dir] == NULL) { continue; }
        if ((g_hfp.accepted & (1u << dir)) != 0u) {
            jlstream_stop(g_hfp.stream[dir], 30u);
        }
        jlstream_release(g_hfp.stream[dir]);
        g_hfp.stream[dir] = NULL;
    }
    if (g_hfp.clock_held) {
        bt_api_esco_status(g_hfp.peer, BT_ESCO_STATUS_CLOSE);
        clock_free("hfp");
        g_hfp.clock_held = false;
    }
    g_hfp.accepted = 0u;
    g_hfp.running = 0u;
    phon_br50_anc_hfp_release();
}

static void hfp_close(void)
{
    if (!g_hfp.linked) { return; }
    g_hfp.linked = false;
    g_hfp.waiting_link = false;
    hfp_release_audio();
    phon_br50_bt_emit_event(PHON_BT_EVT_HFP_AUDIO, 0u);
    phon_br50_a2dp_hold_for_call(false);
    phon_log("[PHON:HFP sco=close]\n");
}

static void hfp_graph_callback(void *ctx, int event)
{
    if (event == STREAM_EVENT_START || event == STREAM_EVENT_STOP ||
        event == STREAM_EVENT_NEGOTIATE_FAILD) {
        const uint32_t value = ((uint32_t)(uintptr_t)ctx << 8u) | (unsigned)event;
        phon_br50_a2dp_post(PHON_HFP_GRAPH, NULL, value);
    }
}

static int hfp_open_graph(unsigned dir)
{
    const uint16_t source = dir == HFP_RX ? NODE_UUID_ESCO_RX : NODE_UUID_ADC;
    struct jlstream *stream = jlstream_pipeline_parse(PHON_HFP_PIPELINE, source);
    if (stream == NULL) { return -ENOMEM; }
    g_hfp.stream[dir] = stream;
    jlstream_set_scene(stream, STREAM_SCENE_ESCO);
    jlstream_set_callback(stream, (void *)(uintptr_t)((g_hfp.generation << 1u) | dir),
                          hfp_graph_callback);

    const uint16_t node = dir == HFP_RX ? NODE_UUID_SOURCE : NODE_UUID_ESCO_TX;
    int rc = jlstream_node_ioctl(stream, node, NODE_IOC_SET_BTADDR, (int)(uintptr_t)g_hfp.peer);
    if (rc == 0) { rc = jlstream_start(stream); }
    if (rc == 0) { g_hfp.accepted |= 1u << dir; }
    return rc;
}

static void hfp_open_audio(int type)
{
    g_hfp.waiting_link = false;
    phon_br50_hfp_set_level(bt_get_call_vol_for_addr(g_hfp.peer), false);
    clock_alloc("hfp", 48000000u);
    g_hfp.clock_held = true;
    bt_api_esco_status(g_hfp.peer, BT_ESCO_STATUS_OPEN);

    const int rx = hfp_open_graph(HFP_RX);
    const int tx = rx == 0 ? hfp_open_graph(HFP_TX) : -ECANCELED;
    phon_log("[PHON:HFP sco=open codec=%u rx=%d tx=%d]\n", (unsigned)type & 0xffu, rx, tx);
    if (rx != 0 || tx != 0) {
        hfp_release_audio();
        return;
    }
    g_hfp.last_report_ms = phon_hal_uptime_ms();
    g_hfp.deadline_ms = g_hfp.last_report_ms + PHON_HFP_START_MS;
}

void phon_br50_hfp_sco(const uint8_t peer[6], uint32_t value)
{
    if (value == PHON_HFP_SCO_CLOSED) {
        phon_br50_hfp_disconnect(peer);
        return;
    }
    if (peer == NULL) { return; }
    if (g_hfp.linked) {
        if (memcmp(peer, g_hfp.peer, sizeof(g_hfp.peer)) == 0) { return; }
        hfp_release_audio();
    }

    memcpy(g_hfp.peer, peer, sizeof(g_hfp.peer));
    g_hfp.linked = true;
    g_hfp.waiting_link = true;
    g_hfp.waiting_adc = false;
    g_hfp.generation = (g_hfp.generation + 1u) & 0x007fffffu;
    g_hfp.deadline_ms = phon_hal_uptime_ms() + PHON_HFP_LINK_MS;
    phon_br50_a2dp_hold_for_call(true);
    phon_br50_bt_emit_event(PHON_BT_EVT_HFP_AUDIO, 1u);
}

void phon_br50_hfp_disconnect(const uint8_t peer[6])
{
    if (g_hfp.linked && (peer == NULL || memcmp(peer, g_hfp.peer, sizeof(g_hfp.peer)) == 0)) {
        hfp_close();
    }
}

void phon_br50_hfp_graph_event(uint32_t value)
{
    if (!g_hfp.linked || (value >> 9u) != g_hfp.generation || g_hfp.accepted == 0u) { return; }
    const unsigned dir = (value >> 8u) & 1u;
    const unsigned event = value & 0xffu;
    if (event == STREAM_EVENT_START) {
        g_hfp.running |= 1u << dir;
        if (dir == HFP_RX) { phon_br50_hfp_sync_volume(); }
        phon_log("[PHON:HFP %s=started]\n", dir == HFP_RX ? "rx" : "tx");
    } else {
        phon_log("[PHON:HFP %s graph_event=%u]\n", dir == HFP_RX ? "rx" : "tx", event);
        hfp_release_audio();
    }
}

void phon_br50_hfp_poll(uint32_t now_ms)
{
    if (g_hfp.waiting_link) {
        const int type = lmp_private_get_esco_packet_type();
        if (type >= 0) {
            if (!g_hfp.waiting_adc) {
                g_hfp.waiting_adc = true;
                g_hfp.deadline_ms = now_ms + PHON_HFP_ADC_MS;
            }
            if (phon_br50_anc_hfp_reserve(now_ms)) {
                hfp_open_audio(type);
            } else if ((int32_t)(now_ms - g_hfp.deadline_ms) >= 0) {
                phon_log("[PHON:HFP adc_timeout]\n");
                hfp_close();
            }
        } else if ((int32_t)(now_ms - g_hfp.deadline_ms) >= 0) {
            phon_log("[PHON:HFP link_timeout]\n");
            hfp_close();
        }
        return;
    }
    if (g_hfp.accepted == 0u) { return; }
    if (g_hfp.running != g_hfp.accepted && (int32_t)(now_ms - g_hfp.deadline_ms) >= 0) {
        for (unsigned dir = 0u; dir < HFP_DIRECTIONS; ++dir) {
            if (g_hfp.stream[dir]->state == STREAM_STA_START) { g_hfp.running |= 1u << dir; }
        }
        if (g_hfp.running != g_hfp.accepted) {
            phon_log("[PHON:HFP start_timeout running=0x%x]\n", (unsigned)g_hfp.running);
            hfp_release_audio();
            return;
        }
        phon_br50_hfp_sync_volume();
    }
    if (phon_hal_usb_cdc_is_open() && now_ms - g_hfp.last_report_ms >= 1000u) {
        g_hfp.last_report_ms = now_ms;
        unsigned blocks, peak_max;
        phon_br50_hfp_mic_stats(&blocks, &peak_max);
        phon_log("[PHON:HFP mic_blocks=%u adc_peak_max=%u tx_queue=%d]\n", blocks, peak_max,
                lmp_private_get_esco_tx_packet_num());
    }
}

void phon_br50_hfp_volume(const uint8_t peer[6], uint32_t level)
{
    if (g_hfp.linked && (peer == NULL || memcmp(peer, g_hfp.peer, sizeof(g_hfp.peer)) == 0)) {
        phon_br50_hfp_set_level(level, (g_hfp.running & (1u << HFP_RX)) != 0u);
    }
}

bool phon_br50_hfp_step_volume(bool increase)
{
    if (!g_hfp.linked) { return false; }
    phon_br50_hfp_nudge_level(increase, (g_hfp.running & (1u << HFP_RX)) != 0u);
    (void)bt_cmd_prepare_for_addr(g_hfp.peer,
        increase ? USER_CTRL_HFP_CALL_VOLUME_UP : USER_CTRL_HFP_CALL_VOLUME_DOWN, 0u, NULL);
    return true;
}

bool phon_br50_hfp_key(void)
{
    uint8_t *peer = g_hfp.linked ? g_hfp.peer : bt_get_current_remote_addr();
    if (peer == NULL) { return false; }
    const unsigned status = bt_get_call_status_for_addr(peer);
    if (status == BT_CALL_INCOMING) {
        (void)bt_cmd_prepare_for_addr(peer, USER_CTRL_HFP_CALL_ANSWER, 0u, NULL);
        return true;
    }
    if (status == BT_CALL_ACTIVE || status == BT_CALL_OUTGOING || status == BT_CALL_ALERT) {
        (void)bt_cmd_prepare_for_addr(peer, USER_CTRL_HFP_CALL_HANGUP, 0u, NULL);
        return true;
    }
    return g_hfp.linked;
}

void phon_br50_hfp_shutdown(void) { hfp_close(); }
