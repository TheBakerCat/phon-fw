#include "a2dp_player.h"
#include "a2dp_balance.h"
#include "graph_trace.h"
#include "peq_internal.h"

#include <stdatomic.h>
#include <string.h>

#include "system/includes.h"
#include "btstack/a2dp_media_codec.h"
#include "btstack/avctp_user.h"
#include "jlstream.h"
#include "clock_manager.h"
#include "hfp_audio.h"
#include "anc_backend.h"
#include "media/audio_base.h"
#include "s40/hal/pm.h"

#define S40_A2DP_PIPELINE_UUID 0xD96Fu
#define S40_A2DP_MESSAGE       0x53344132
#define S40_A2DP_ATTEMPTS      3u
#define S40_A2DP_RETRY_MS      200u
#define S40_A2DP_START_MS      1500u

extern void s40_log(const char *fmt, ...);

static struct {
    struct jlstream *stream;
    uint8_t peer[6];
    bool requested;
    bool waiting_start;
    bool started;
    bool shutdown;
    bool held_for_call;
    bool pending_resume;
    uint8_t resume_peer[6];
    uint8_t attempts;
    uint32_t generation;
    uint32_t deadline_ms;
} g_a2dp;

static _Atomic unsigned g_queue_drops;

void s40_br50_a2dp_init(void)
{
    (void)jlstream_init();
    s40_br50_a2dp_flow_init();
    s40_br50_a2dp_volume_init();
}

static void a2dp_release_graph(void)
{
    ++g_a2dp.generation;
    if (g_a2dp.stream != NULL) {
        if (g_a2dp.started || g_a2dp.waiting_start) {
            jlstream_stop(g_a2dp.stream, g_a2dp.started ? 100u : 0u);
        }
        s40_peq_worker_unbind(g_a2dp.stream);
#ifdef S40_AUDIO_TRACE
        s40_graph_trace_end();
#endif
        jlstream_release(g_a2dp.stream);
#ifdef S40_AUDIO_TRACE
        s40_br50_balance_end();
#endif
        g_a2dp.stream = NULL;
    }
    g_a2dp.waiting_start = false;
}

static void a2dp_close(const char *reason)
{
    if (!g_a2dp.requested) { return; }
    g_a2dp.requested = false;
    a2dp_release_graph();
    a2dp_media_close(g_a2dp.peer);
    clock_free("a2dp");
    if (g_a2dp.started) {
        g_a2dp.started = false;
        s40_br50_bt_emit_event(S40_BT_EVT_A2DP_STREAMING, 0u);
        s40_log("[S40:A2DP stop reason=%s]\n", reason);
    }
}

static void a2dp_retry(void)
{
    if (g_a2dp.attempts >= S40_A2DP_ATTEMPTS) {
        s40_log("[S40:A2DP startup_failed attempts=%u]\n", (unsigned)g_a2dp.attempts);
        a2dp_close("startup_failed");
        return;
    }
    g_a2dp.deadline_ms = s40_hal_uptime_ms() + S40_A2DP_RETRY_MS;
}

static void a2dp_stream_callback(void *context, int event)
{
    if (event == STREAM_EVENT_START || event == STREAM_EVENT_STOP ||
        event == STREAM_EVENT_NEGOTIATE_FAILD) {
        s40_br50_a2dp_post(S40_A2DP_GRAPH, NULL, (uint32_t)(uintptr_t)context << 8u | (unsigned)event);
    }
}

static void a2dp_try_start(void)
{
    ++g_a2dp.attempts;
    if (g_a2dp.stream == NULL) {
        g_a2dp.stream = jlstream_pipeline_parse(S40_A2DP_PIPELINE_UUID, NODE_UUID_A2DP_RX);
        if (g_a2dp.stream == NULL) {
            s40_log("[S40:A2DP parse_failed]\n");
            a2dp_retry();
            return;
        }
        jlstream_set_scene(g_a2dp.stream, STREAM_SCENE_A2DP);
        (void)jlstream_ioctl(g_a2dp.stream, NODE_IOC_SET_CHANNEL, AUDIO_CH_LR);
        const int bind = jlstream_node_ioctl(g_a2dp.stream, NODE_UUID_SOURCE, NODE_IOC_SET_BTADDR,
                                             (int)(uintptr_t)g_a2dp.peer);
        if (bind != 0) {
            s40_log("[S40:A2DP bind=%d]\n", bind);
            a2dp_release_graph();
            a2dp_retry();
            return;
        }
    }

    g_a2dp.generation = (g_a2dp.generation + 1u) & 0x00ffffffu;
    jlstream_set_callback(g_a2dp.stream, (void *)(uintptr_t)g_a2dp.generation, a2dp_stream_callback);
#ifdef S40_AUDIO_TRACE
    s40_br50_a2dp_flow_begin();
    s40_br50_balance_begin(g_a2dp.stream);
    s40_graph_trace_begin(g_a2dp.stream);
#endif
    s40_peq_worker_bind(g_a2dp.stream);
    const int start = jlstream_start(g_a2dp.stream);
    s40_log("[S40:A2DP bind=0 start=%d attempt=%u]\n", start, (unsigned)g_a2dp.attempts);
    if (start == 0) {
        g_a2dp.waiting_start = true;
        g_a2dp.deadline_ms = s40_hal_uptime_ms() + S40_A2DP_START_MS;
    } else {
        a2dp_retry();
    }
}

static void a2dp_start(const uint8_t peer[6])
{
    if (g_a2dp.held_for_call) {
        memcpy(g_a2dp.resume_peer, peer, sizeof(g_a2dp.resume_peer));
        g_a2dp.pending_resume = true;
        return;
    }
    if (g_a2dp.requested && memcmp(g_a2dp.peer, peer, sizeof(g_a2dp.peer)) == 0) { return; }
    a2dp_close("new_peer");
    memcpy(g_a2dp.peer, peer, sizeof(g_a2dp.peer));
    g_a2dp.requested = true;
    g_a2dp.attempts = 0u;
    s40_br50_a2dp_phone_volume((uint32_t)bt_get_music_volume(g_a2dp.peer), false);
    clock_alloc("a2dp", 48000000u);
    a2dp_try_start();
}

void s40_br50_a2dp_hold_for_call(bool hold)
{
    if (g_a2dp.shutdown || g_a2dp.held_for_call == hold) { return; }
    g_a2dp.held_for_call = hold;
    if (hold) {
        if (g_a2dp.requested) {
            memcpy(g_a2dp.resume_peer, g_a2dp.peer, sizeof(g_a2dp.resume_peer));
            g_a2dp.pending_resume = true;
        }
        a2dp_close("call");
    } else if (g_a2dp.pending_resume) {
        g_a2dp.pending_resume = false;
        void *device = btstack_get_conn_device(g_a2dp.resume_peer);
        if (device != NULL && btstack_get_device_a2dp_state(device) == BT_MUSIC_STATUS_STARTING) {
            a2dp_start(g_a2dp.resume_peer);
        }
    }
}

bool s40_hal_bt_a2dp_snapshot(s40_a2dp_snapshot_t *out)
{
    if (out == NULL || g_a2dp.stream == NULL) { return false; }
    s40_br50_a2dp_read_snapshot(g_a2dp.stream, g_a2dp.peer, out);
    return true;
}

static void a2dp_started(void)
{
    if (g_a2dp.started) { return; }
    g_a2dp.started = true;
    g_a2dp.waiting_start = false;
    s40_br50_a2dp_report_format(g_a2dp.stream);
    s40_br50_a2dp_sync_volume();
    s40_br50_bt_emit_event(S40_BT_EVT_A2DP_STREAMING, 1u);
}

void s40_br50_a2dp_post(enum s40_a2dp_event event, const uint8_t peer[6], uint32_t value)
{
    int message[6] = {S40_A2DP_MESSAGE, event, (int)value, peer != NULL, 0, 0};
    if (peer != NULL) { memcpy(&message[4], peer, sizeof(g_a2dp.peer)); }
    if (os_taskq_post_type("app_core", Q_USER, ARRAY_SIZE(message), message) != 0) {
        atomic_fetch_add(&g_queue_drops, 1u);
    }
}

void s40_br50_a2dp_handle_message(const int *message)
{
    if (message[0] != Q_USER || message[1] != S40_A2DP_MESSAGE || g_a2dp.shutdown) { return; }
    uint8_t peer[6];
    memcpy(peer, &message[5], sizeof(peer));
    const bool addressed = message[4] != 0;
    const unsigned peers = bt_get_total_connect_dev();
    const bool same_peer = g_a2dp.requested && addressed &&
        memcmp(g_a2dp.peer, peer, sizeof(peer)) == 0;
    const bool same_resume = g_a2dp.pending_resume && addressed &&
        memcmp(g_a2dp.resume_peer, peer, sizeof(peer)) == 0;
    const uint32_t value = (uint32_t)message[3];
    switch (message[2]) {
    case S40_A2DP_START:
        if (addressed) { a2dp_start(peer); }
        break;
    case S40_A2DP_STOP:
        if (same_resume || (!addressed && peers <= 1u)) { g_a2dp.pending_resume = false; }
        if (same_peer || (!addressed && peers <= 1u)) { a2dp_close("media_stop"); }
        break;
    case S40_A2DP_DISCONNECT:
        if (same_resume || peers == 0u) { g_a2dp.pending_resume = false; }
        if (same_peer || peers == 0u) { a2dp_close("disconnect"); }
        if (addressed || peers == 0u) { s40_br50_hfp_disconnect(addressed ? peer : NULL); }
        s40_br50_bt_emit_event(S40_BT_EVT_DISCONNECTED, value);
        break;
    case S40_A2DP_LINK:
        s40_br50_bt_emit_event((s40_bt_event_id_t)value, 0u);
        break;
    case S40_A2DP_VOLUME:
        if (same_peer || (peers == 1u && (!addressed || !g_a2dp.requested))) {
            s40_br50_a2dp_phone_volume(value, g_a2dp.started);
        }
        break;
    case S40_A2DP_GRAPH:
        if (g_a2dp.stream == NULL || (value >> 8u) != g_a2dp.generation) { break; }
        if ((value & 0xffu) == STREAM_EVENT_START) {
            a2dp_started();
        } else if (g_a2dp.started) {
            a2dp_close("graph");
        } else {
            a2dp_release_graph();
            a2dp_retry();
        }
        break;
    case S40_HFP_SCO:
        s40_br50_hfp_sco(addressed ? peer : NULL, value);
        break;
    case S40_HFP_GRAPH:
        s40_br50_hfp_graph_event(value);
        break;
    case S40_HFP_VOLUME:
        if (addressed || peers == 1u) { s40_br50_hfp_volume(addressed ? peer : NULL, value); }
        break;
    }
}

void s40_br50_a2dp_poll(uint32_t now_ms)
{
    const unsigned drops = atomic_exchange(&g_queue_drops, 0u);
    if (drops != 0u) { s40_log("[S40:A2DP dropped_events=%u]\n", drops); }
    if (!g_a2dp.requested || g_a2dp.started || (int32_t)(now_ms - g_a2dp.deadline_ms) < 0) { return; }
    if (g_a2dp.waiting_start) {
        if (g_a2dp.stream->state == STREAM_STA_START) {
            a2dp_started();
            return;
        }
        s40_log("[S40:A2DP start_timeout]\n");
        a2dp_release_graph();
        a2dp_retry();
    } else if (g_a2dp.attempts < S40_A2DP_ATTEMPTS) {
        a2dp_try_start();
    } else {
        a2dp_retry();
    }
}

void s40_br50_a2dp_shutdown(void)
{
    g_a2dp.shutdown = true;
    a2dp_close("poweroff");
}

void s40_hal_bt_prepare_poweroff(void)
{
    s40_br50_anc_shutdown();
    s40_br50_a2dp_shutdown();
    s40_br50_hfp_shutdown();
}

void s40_hal_bt_step_media_volume(bool increase)
{
    if (g_a2dp.shutdown || s40_br50_hfp_step_volume(increase) ||
        (!g_a2dp.requested && bt_get_total_connect_dev() != 1u)) { return; }
    s40_br50_a2dp_step_volume(increase, g_a2dp.started);
    (void)bt_cmd_prepare_for_addr(g_a2dp.requested ? g_a2dp.peer : NULL,
        increase ? USER_CTRL_CMD_SYNC_VOL_INC : USER_CTRL_CMD_SYNC_VOL_DEC, 0u, NULL);
}

void s40_hal_bt_media_control(s40_media_control_t control)
{
    if (g_a2dp.shutdown || (control == S40_MEDIA_PLAY_PAUSE && s40_br50_hfp_key()) ||
        g_a2dp.held_for_call || (!g_a2dp.requested && bt_get_total_connect_dev() != 1u)) { return; }
    unsigned cmd;
    switch (control) {
    case S40_MEDIA_PLAY_PAUSE: cmd = USER_CTRL_AVCTP_OPID_PLAY; break;
    case S40_MEDIA_NEXT:       cmd = USER_CTRL_AVCTP_OPID_NEXT; break;
    case S40_MEDIA_PREVIOUS:   cmd = USER_CTRL_AVCTP_OPID_PREV; break;
    default: return;
    }
    (void)bt_cmd_prepare_for_addr(g_a2dp.requested ? g_a2dp.peer : NULL, cmd, 0u, NULL);
}
