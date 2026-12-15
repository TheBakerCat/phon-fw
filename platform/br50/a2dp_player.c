#include "a2dp_player.h"
#include "a2dp_balance.h"
#include "audio_fx_chain.h"
#include "graph_trace.h"
#include "peq_internal.h"

#include <string.h>

#include "system/includes.h"
#include "btstack/a2dp_media_codec.h"
#include "btstack/avctp_user.h"
#include "jlstream.h"
#include "clock_manager.h"
#include "hfp_audio.h"
#include "anc_backend.h"
#include "media/audio_base.h"
#include "phon/hal/pm.h"

#define PHON_A2DP_PIPELINE_UUID 0xD96Fu
#define PHON_A2DP_MESSAGE       0x53344132
#define PHON_A2DP_ATTEMPTS      3u
#define PHON_A2DP_RETRY_MS      200u
#define PHON_A2DP_START_MS      1500u

extern void phon_log(const char *fmt, ...);
extern bool phon_br50_lea_is_cis_streaming(void);
extern bool phon_br50_lea_is_bis_streaming(void);

static struct {
    struct jlstream *stream;
    uint8_t peer[6];
    bool requested;
    bool waiting_start;
    bool started;
    bool shutdown;
    bool held_for_call;
    bool held_for_fit;
    bool held_for_uac;
    bool held_for_lea;
    bool pending_resume;
    uint8_t resume_peer[6];
    uint8_t attempts;
    uint32_t generation;
    uint32_t deadline_ms;
} g_a2dp;

static DEFINE_SPINLOCK(g_a2dp_drop_lock);
static volatile uint32_t g_queue_drops;
static uint8_t g_last_media_peer[6];
static bool    g_has_last_media_peer;

void phon_br50_a2dp_init(void)
{
    (void)jlstream_init();
    phon_br50_a2dp_flow_init();
    phon_br50_a2dp_volume_init();
}

static void a2dp_release_graph(bool fast_stop)
{
    ++g_a2dp.generation;
    if (g_a2dp.stream != NULL) {
        if (g_a2dp.started || g_a2dp.waiting_start) {
            jlstream_stop(g_a2dp.stream, (!fast_stop && g_a2dp.started) ? 100u : 0u);
        }
        phon_peq_worker_unbind(g_a2dp.stream);
#ifdef PHON_AUDIO_TRACE
        phon_graph_trace_end();
#endif
        jlstream_release(g_a2dp.stream);
#ifdef PHON_AUDIO_TRACE
        phon_br50_balance_end();
#endif
        g_a2dp.stream = NULL;
    }
    g_a2dp.waiting_start = false;
}

extern void phon_br50_peq_sync_clock(void);

static void a2dp_close(const char *reason)
{
    if (!g_a2dp.requested) { return; }
    const bool switching_away = (reason != NULL &&
                                 (strcmp(reason, "new_peer") == 0 ||
                                  strcmp(reason, "call") == 0 ||
                                  strcmp(reason, "fit") == 0 ||
                                  strcmp(reason, "uac") == 0 ||
                                  strcmp(reason, "lea") == 0));
    g_a2dp.requested = false;
    if (switching_away) {
        a2dp_media_mute(g_a2dp.peer);
    }
    a2dp_release_graph(switching_away);
    a2dp_media_close(g_a2dp.peer);
    if (switching_away) {
        a2dp_media_mute(g_a2dp.peer);
    }
    phon_br50_fx_stream_stop();
    phon_br50_peq_sync_clock();
    clock_free("a2dp_ldac");
    clock_free("a2dp");
    if (g_a2dp.started) {
        g_a2dp.started = false;
        phon_br50_bt_emit_event(PHON_BT_EVT_A2DP_STREAMING, 0u);
        phon_log("[PHON:A2DP stop reason=%s]\n", reason);
    }
}

static void a2dp_retry(void)
{
    if (g_a2dp.attempts >= PHON_A2DP_ATTEMPTS) {
        phon_log("[PHON:A2DP startup_failed attempts=%u]\n", (unsigned)g_a2dp.attempts);
        a2dp_close("startup_failed");
        return;
    }
    g_a2dp.deadline_ms = phon_hal_uptime_ms() + PHON_A2DP_RETRY_MS;
}

static void a2dp_stream_callback(void *context, int event)
{
    if (event == STREAM_EVENT_START || event == STREAM_EVENT_STOP ||
        event == STREAM_EVENT_NEGOTIATE_FAILD) {
        phon_br50_a2dp_post(PHON_A2DP_GRAPH, NULL, (uint32_t)(uintptr_t)context << 8u | (unsigned)event);
    }
}

static void a2dp_try_start(void)
{
    ++g_a2dp.attempts;
    if (g_a2dp.stream == NULL) {
        g_a2dp.stream = jlstream_pipeline_parse(PHON_A2DP_PIPELINE_UUID, NODE_UUID_A2DP_RX);
        if (g_a2dp.stream == NULL) {
            phon_log("[PHON:A2DP parse_failed]\n");
            a2dp_retry();
            return;
        }
        jlstream_set_scene(g_a2dp.stream, STREAM_SCENE_A2DP);
        (void)jlstream_ioctl(g_a2dp.stream, NODE_IOC_SET_CHANNEL, AUDIO_CH_LR);
        const int bind = jlstream_node_ioctl(g_a2dp.stream, NODE_UUID_SOURCE, NODE_IOC_SET_BTADDR,
                                             (int)(uintptr_t)g_a2dp.peer);
        if (bind != 0) {
            phon_log("[PHON:A2DP bind=%d]\n", bind);
            a2dp_release_graph(true);
            a2dp_retry();
            return;
        }
    }

    g_a2dp.generation = (g_a2dp.generation + 1u) & 0x00ffffffu;
    jlstream_set_callback(g_a2dp.stream, (void *)(uintptr_t)g_a2dp.generation, a2dp_stream_callback);
#ifdef PHON_AUDIO_TRACE
    phon_br50_a2dp_flow_begin();
    phon_br50_balance_begin(g_a2dp.stream);
    phon_graph_trace_begin(g_a2dp.stream);
#endif
    phon_peq_worker_bind(g_a2dp.stream);
    const int start = jlstream_start(g_a2dp.stream);
    phon_log("[PHON:A2DP bind=0 start=%d attempt=%u]\n", start, (unsigned)g_a2dp.attempts);
    if (start == 0) {
        g_a2dp.waiting_start = true;
        g_a2dp.deadline_ms = phon_hal_uptime_ms() + PHON_A2DP_START_MS;
    } else {
        a2dp_retry();
    }
}

static void a2dp_start(const uint8_t peer[6])
{
    memcpy(g_last_media_peer, peer, sizeof(g_last_media_peer));
    g_has_last_media_peer = true;
    if (g_a2dp.held_for_call || g_a2dp.held_for_fit || g_a2dp.held_for_uac ||
        g_a2dp.held_for_lea || phon_br50_lea_is_cis_streaming() || phon_br50_lea_is_bis_streaming()) {
        memcpy(g_a2dp.resume_peer, peer, sizeof(g_a2dp.resume_peer));
        g_a2dp.pending_resume = true;
        return;
    }
    if (g_a2dp.requested && memcmp(g_a2dp.peer, peer, sizeof(g_a2dp.peer)) == 0) { return; }
    a2dp_close("new_peer");
    memcpy(g_a2dp.peer, peer, sizeof(g_a2dp.peer));
    (void)a2dp_media_unmute(g_a2dp.peer);
    phon_br50_fx_stream_start(48000u);
    g_a2dp.requested = true;
    g_a2dp.attempts = 0u;
    phon_br50_a2dp_phone_volume((uint32_t)bt_get_music_volume(g_a2dp.peer), false);
    clock_alloc("a2dp", 48000000u);
    phon_br50_bt_drain_muted_a2dp_peers(g_a2dp.peer);
    a2dp_try_start();
}

/* Strong override of sdk_bt_cfg.c weak stub so btstack knows the active A2DP peer. */
int a2dp_player_get_btaddr(u8 *btaddr)
{
    if (!g_a2dp.requested) { return 0; }
    if (btaddr != NULL) { memcpy(btaddr, g_a2dp.peer, sizeof(g_a2dp.peer)); }
    return 1;
}

static void a2dp_try_resume_held(void)
{
    if (g_a2dp.held_for_call || g_a2dp.held_for_fit || g_a2dp.held_for_uac ||
        g_a2dp.held_for_lea || phon_br50_lea_is_cis_streaming() || phon_br50_lea_is_bis_streaming() || !g_a2dp.pending_resume) { return; }
    g_a2dp.pending_resume = false;
    void *device = btstack_get_conn_device(g_a2dp.resume_peer);
    if (device != NULL && btstack_get_device_a2dp_state(device) == BT_MUSIC_STATUS_STARTING) {
        a2dp_start(g_a2dp.resume_peer);
    }
}

void phon_br50_a2dp_hold_for_call(bool hold)
{
    if (g_a2dp.shutdown || g_a2dp.held_for_call == hold) { return; }
    g_a2dp.held_for_call = hold;
    if (hold) {
        if (g_a2dp.requested) {
            memcpy(g_a2dp.resume_peer, g_a2dp.peer, sizeof(g_a2dp.resume_peer));
            g_a2dp.pending_resume = true;
        }
        a2dp_close("call");
    } else {
        a2dp_try_resume_held();
    }
}

void phon_br50_a2dp_hold_for_fit(bool hold)
{
    if (g_a2dp.shutdown || g_a2dp.held_for_fit == hold) { return; }
    g_a2dp.held_for_fit = hold;
    if (hold) {
        if (g_a2dp.requested) {
            memcpy(g_a2dp.resume_peer, g_a2dp.peer, sizeof(g_a2dp.resume_peer));
            g_a2dp.pending_resume = true;
        }
        a2dp_close("fit");
    } else {
        a2dp_try_resume_held();
    }
}

void phon_br50_a2dp_hold_for_uac(bool hold)
{
    if (g_a2dp.shutdown || g_a2dp.held_for_uac == hold) { return; }
    g_a2dp.held_for_uac = hold;
    if (hold) {
        if (g_a2dp.requested) {
            memcpy(g_a2dp.resume_peer, g_a2dp.peer, sizeof(g_a2dp.resume_peer));
            g_a2dp.pending_resume = true;
        }
        a2dp_close("uac");
    } else {
        a2dp_try_resume_held();
    }
}

void phon_br50_a2dp_hold_for_lea(bool hold)
{
    if (g_a2dp.shutdown || g_a2dp.held_for_lea == hold) { return; }
    g_a2dp.held_for_lea = hold;
    if (hold) {
        if (g_a2dp.requested) {
            memcpy(g_a2dp.resume_peer, g_a2dp.peer, sizeof(g_a2dp.resume_peer));
            g_a2dp.pending_resume = true;
        }
        a2dp_close("lea");
    } else {
        a2dp_try_resume_held();
    }
}

bool phon_br50_a2dp_is_active(void)
{
    return g_a2dp.requested || g_a2dp.started || g_a2dp.waiting_start;
}

bool phon_hal_bt_a2dp_snapshot(phon_a2dp_snapshot_t *out)
{
    if (out == NULL || g_a2dp.stream == NULL) { return false; }
    phon_br50_a2dp_read_snapshot(g_a2dp.stream, g_a2dp.peer, out);
    return true;
}

static void a2dp_started(void)
{
    if (g_a2dp.started) { return; }
    g_a2dp.started = true;
    g_a2dp.waiting_start = false;
    if (g_a2dp.stream != NULL && g_a2dp.stream->snode != NULL &&
        g_a2dp.stream->snode->node.oport != NULL &&
        g_a2dp.stream->snode->node.oport->fmt.coding_type == AUDIO_CODING_LDAC) {
        clock_alloc("a2dp_ldac", 160000000u);
    }
    phon_br50_a2dp_report_format(g_a2dp.stream);
    phon_br50_a2dp_sync_volume();
    phon_br50_bt_emit_event(PHON_BT_EVT_A2DP_STREAMING, 1u);
}

void phon_br50_a2dp_post(enum phon_a2dp_event event, const uint8_t peer[6], uint32_t value)
{
    int message[6] = {PHON_A2DP_MESSAGE, event, (int)value, peer != NULL, 0, 0};
    if (peer != NULL) { memcpy(&message[4], peer, sizeof(g_a2dp.peer)); }
    if (os_taskq_post_type("app_core", Q_USER, ARRAY_SIZE(message), message) != 0) {
        spin_lock(&g_a2dp_drop_lock);
        g_queue_drops++;
        spin_unlock(&g_a2dp_drop_lock);
    }
}

void phon_br50_a2dp_handle_message(const int *message)
{
    if (message[0] != Q_USER || message[1] != PHON_A2DP_MESSAGE || g_a2dp.shutdown) { return; }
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
    case PHON_A2DP_START:
        if (addressed) { a2dp_start(peer); }
        break;
    case PHON_A2DP_STOP:
        if (same_resume || (!addressed && peers <= 1u)) { g_a2dp.pending_resume = false; }
        if (same_peer || (!addressed && peers <= 1u)) { a2dp_close("media_stop"); }
        if ((value != 0u || same_peer) && !g_a2dp.requested &&
            !g_a2dp.held_for_call && !g_a2dp.held_for_fit &&
            !g_a2dp.held_for_uac && !g_a2dp.held_for_lea) {
            phon_br50_bt_try_multipoint_auto_return(addressed ? peer : NULL);
        }
        break;
    case PHON_A2DP_DISCONNECT:
        if (same_resume || peers == 0u) { g_a2dp.pending_resume = false; }
        if (same_peer || peers == 0u) { a2dp_close("disconnect"); }
        if (g_has_last_media_peer &&
            (peers == 0u || (addressed && memcmp(g_last_media_peer, peer, sizeof(peer)) == 0))) {
            g_has_last_media_peer = false;
        }
        if (addressed || peers == 0u) { phon_br50_hfp_disconnect(addressed ? peer : NULL); }
        if (!g_a2dp.requested && !g_a2dp.held_for_call && !g_a2dp.held_for_fit &&
            !g_a2dp.held_for_uac && !g_a2dp.held_for_lea) {
            phon_br50_bt_try_multipoint_auto_return(addressed ? peer : NULL);
        }
        phon_br50_bt_emit_event(PHON_BT_EVT_DISCONNECTED, value);
        break;
    case PHON_A2DP_LINK:
        phon_br50_bt_emit_event((phon_bt_event_id_t)value, 0u);
        break;
    case PHON_A2DP_VOLUME:
        if (same_peer || (peers == 1u && (!addressed || !g_a2dp.requested))) {
            phon_br50_a2dp_phone_volume(value, g_a2dp.started);
        }
        break;
    case PHON_A2DP_GRAPH:
        if (g_a2dp.stream == NULL || (value >> 8u) != g_a2dp.generation) { break; }
        if ((value & 0xffu) == STREAM_EVENT_START) {
            a2dp_started();
        } else if (g_a2dp.started) {
            a2dp_close("graph");
        } else {
            a2dp_release_graph(true);
            a2dp_retry();
        }
        break;
    case PHON_HFP_SCO:
        phon_br50_hfp_sco(addressed ? peer : NULL, value);
        break;
    case PHON_HFP_GRAPH:
        phon_br50_hfp_graph_event(value);
        break;
    case PHON_HFP_VOLUME:
        if (addressed || peers == 1u) { phon_br50_hfp_volume(addressed ? peer : NULL, value); }
        break;
    }
}

void phon_br50_a2dp_poll(uint32_t now_ms)
{
    static uint32_t s_last_bg_drain_ms;
    spin_lock(&g_a2dp_drop_lock);
    const unsigned drops = g_queue_drops;
    g_queue_drops = 0u;
    spin_unlock(&g_a2dp_drop_lock);
    if (drops != 0u) { phon_log("[PHON:A2DP dropped_events=%u]\n", drops); }
    if ((g_a2dp.requested || g_a2dp.held_for_call || g_a2dp.held_for_fit ||
         g_a2dp.held_for_uac || g_a2dp.held_for_lea) &&
        (now_ms - s_last_bg_drain_ms) >= 10u) {
        s_last_bg_drain_ms = now_ms;
        phon_br50_bt_drain_muted_a2dp_peers(g_a2dp.requested ? g_a2dp.peer : NULL);
    }
    if (!g_a2dp.requested || g_a2dp.started || (int32_t)(now_ms - g_a2dp.deadline_ms) < 0) { return; }
    if (g_a2dp.waiting_start) {
        if (g_a2dp.stream->state == STREAM_STA_START) {
            a2dp_started();
            return;
        }
        phon_log("[PHON:A2DP start_timeout]\n");
        a2dp_release_graph(true);
        a2dp_retry();
    } else if (g_a2dp.attempts < PHON_A2DP_ATTEMPTS) {
        a2dp_try_start();
    } else {
        a2dp_retry();
    }
}

void phon_br50_a2dp_shutdown(void)
{
    g_a2dp.shutdown = true;
    a2dp_close("poweroff");
}

extern void phon_br50_bt_cancel_reconnect(void);

void phon_hal_bt_prepare_poweroff(void)
{
    phon_br50_bt_cancel_reconnect();
    (void)phon_hal_bt_set_lea_cis_enabled(false);
    phon_br50_anc_shutdown();
    phon_br50_a2dp_shutdown();
    phon_br50_hfp_shutdown();
}

void phon_hal_bt_step_media_volume(bool increase)
{
    if (g_a2dp.shutdown || phon_br50_hfp_step_volume(increase) ||
        (!g_a2dp.requested && bt_get_total_connect_dev() != 1u)) { return; }
    phon_br50_a2dp_step_volume(increase, g_a2dp.started);
    (void)bt_cmd_prepare_for_addr(g_a2dp.requested ? g_a2dp.peer : NULL,
        increase ? USER_CTRL_CMD_SYNC_VOL_INC : USER_CTRL_CMD_SYNC_VOL_DEC, 0u, NULL);
}

void phon_hal_bt_media_control(phon_media_control_t control)
{
    if (g_a2dp.shutdown || (control == PHON_MEDIA_PLAY_PAUSE && phon_br50_hfp_key()) ||
        g_a2dp.held_for_call || g_a2dp.held_for_fit ||
        (!g_a2dp.requested && bt_get_total_connect_dev() == 0u)) { return; }
    unsigned cmd;
    switch (control) {
    case PHON_MEDIA_PLAY_PAUSE:
        cmd = g_a2dp.requested ? USER_CTRL_AVCTP_OPID_PAUSE : USER_CTRL_AVCTP_OPID_PLAY;
        break;
    case PHON_MEDIA_PLAY:
        cmd = USER_CTRL_AVCTP_OPID_PLAY;
        break;
    case PHON_MEDIA_PAUSE:
        cmd = USER_CTRL_AVCTP_OPID_PAUSE;
        break;
    case PHON_MEDIA_NEXT:
        cmd = USER_CTRL_AVCTP_OPID_NEXT;
        break;
    case PHON_MEDIA_PREVIOUS:
        cmd = USER_CTRL_AVCTP_OPID_PREV;
        break;
    default:
        return;
    }
    uint8_t *addr = NULL;
    if (g_a2dp.requested) {
        addr = g_a2dp.peer;
    } else if (g_has_last_media_peer && btstack_get_conn_device(g_last_media_peer) != NULL) {
        addr = g_last_media_peer;
    }
    (void)bt_cmd_prepare_for_addr(addr, cmd, 0u, NULL);
}
