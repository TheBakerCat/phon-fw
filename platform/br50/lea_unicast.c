/*
 * JL7083F6 (br50) Phase A LE Audio Unicast Sink (ASCS 0x184E / PACS 0x1850 / CIS)
 *
 * Anchors le_audio_unicast_sink, ascs_server, pacs_server, and le_audio_services
 * in LTO, registers the 0x2DFB source plug feeding 0x99AA LE_Audio_Media (LC3
 * -> DAC) and LE_Audio_Sink0 (Auracast BIS), and handles ASE/CIS sink events.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "lea_audio.h"
#include "s40/hal/bt_radio.h"
#include "s40/hal/types.h"
#include <string.h>
#include "app_config.h"
#include "jlstream.h"
#include "media/audio_base.h"
#include "source_node.h"
#include "sync/audio_syncts.h"
#include "system/includes.h"

#define S40_LEA_RING_SLOTS 16u
#define S40_LEA_MAX_SDU    256u
#define S40_LEA_LATENCY_US 30000u

extern void le_audio_init(u8 mode);
extern void le_audio_user_server_profile_init(const uint8_t *profile_tb);
extern void bt_le_audio_adv_enable(u8 enable);
extern int le_audio_unicast_sink_init(u8 mode);
extern void pacs_server_conn_init(u16 con_handle);
extern u8 ascs_server_check_profile_connect_ok(u16 con_handle);
extern u8 check_sink_ase_id_cis_is_streaming(u8 ase_id);
extern void s40_bt_lea_on_unicast_event(uint8_t evt, uint32_t rate_hz, uint8_t ch);
extern void s40_log(const char *fmt, ...);

typedef struct { uint16_t len; uint32_t ts_us; uint8_t data[S40_LEA_MAX_SDU]; } s40_lea_slot_t;

typedef struct {
    spinlock_t lock;
    bool lock_init, active, started;
    struct jlstream *stream;
    struct stream_node *node;
    uint32_t sample_rate_hz, bit_rate;
    uint8_t frame_dms, nch, rd, wr, count;
    s40_lea_slot_t slots[S40_LEA_RING_SLOTS];
} s40_lea_sink_ctx_t;

typedef struct { struct stream_node *node; s40_lea_sink_ctx_t *sink; bool started; } s40_lea_plug_hdl_t;

static s40_lea_sink_ctx_t g_sinks[2];
static bool g_lea_gatt_ready, g_unicast_ready, g_cis_streaming;
static bool g_cis_en = true;

u8 le_audio_get_tws_ear_side(void) { return 3u; } /* LE_AUDIO_BOTH_EAR */
u8 le_audio_get_tws_role(void) { return 1u; }

static s40_lea_sink_ctx_t *sink_ctx(bool is_bis) { return &g_sinks[is_bis ? 1u : 0u]; }

static void *lea_plug_init(void *priv, struct stream_node *node)
{
    (void)priv;
    s40_lea_plug_hdl_t *h = zalloc(sizeof(*h));
    if (h == NULL) { return NULL; }
    h->node = node;
    node->type |= NODE_TYPE_FLOW_CTRL;
    return h;
}

static enum stream_node_state lea_plug_get_frame(void *file, struct stream_frame **pframe)
{
    s40_lea_plug_hdl_t *h = (s40_lea_plug_hdl_t *)file;
    s40_lea_sink_ctx_t *s = (h != NULL) ? h->sink : NULL;
    if (s == NULL) { *pframe = NULL; return NODE_STA_RUN | NODE_STA_SOURCE_NO_DATA; }
    s40_lea_slot_t slot;
    spin_lock(&s->lock);
    if (s->count == 0u) { spin_unlock(&s->lock); *pframe = NULL; return NODE_STA_RUN | NODE_STA_SOURCE_NO_DATA; }
    slot = s->slots[s->rd];
    s->rd = (uint8_t)((s->rd + 1u) % S40_LEA_RING_SLOTS);
    bool empty = (--s->count == 0u);
    spin_unlock(&s->lock);
    struct stream_frame *f = jlstream_get_frame(h->node->oport, slot.len);
    if (f == NULL) { *pframe = NULL; return NODE_STA_RUN; }
    memcpy(f->data, slot.data, slot.len);
    f->len = slot.len;
    f->timestamp = ((slot.ts_us + S40_LEA_LATENCY_US) & 0x0fffffffu) * TIMESTAMP_US_DENOMINATOR;
    f->flags |= FRAME_FLAG_TIMESTAMP_ENABLE | FRAME_FLAG_UPDATE_TIMESTAMP;
    *pframe = f;
    return empty ? (NODE_STA_RUN | NODE_STA_SOURCE_NO_DATA) : NODE_STA_RUN;
}

static int lea_plug_ioctl(void *file, int cmd, int arg)
{
    s40_lea_plug_hdl_t *h = (s40_lea_plug_hdl_t *)file;
    if (h == NULL) { return -EINVAL; }
    if (cmd == NODE_IOC_SET_BTADDR) {
        h->sink = (s40_lea_sink_ctx_t *)(uintptr_t)arg;
        if (h->sink != NULL) { h->sink->node = h->node; }
        return 0;
    }
    if (cmd == NODE_IOC_GET_FMT) {
        struct stream_fmt *fmt = (struct stream_fmt *)(uintptr_t)arg;
        if (h->sink == NULL || fmt == NULL || h->sink->sample_rate_hz == 0u) { return -EAGAIN; }
        fmt->coding_type = AUDIO_CODING_LC3;
        fmt->sample_rate = (int)h->sink->sample_rate_hz;
        fmt->bit_rate    = (int)h->sink->bit_rate;
        fmt->frame_dms   = h->sink->frame_dms;
        fmt->channel_mode = (h->sink->nch >= 2u) ? AUDIO_CH_LR : AUDIO_CH_MIX;
        stream_node_ioctl(h->node, NODE_UUID_BT_AUDIO_SYNC, NODE_IOC_SET_SYNC_NETWORK, AUDIO_NETWORK_BLE);
        return 0;
    }
    if (cmd == NODE_IOC_GET_FMT_EX) {
        struct stream_fmt_ex *ex = (struct stream_fmt_ex *)(uintptr_t)arg;
        if (ex != NULL) { ex->nplc_mode = 0; }
        return 1;
    }
    if (cmd == NODE_IOC_START) {
        h->started = true;
        if (h->sink != NULL) { h->sink->started = true; }
        (void)stream_node_ioctl(h->node, NODE_UUID_BT_AUDIO_SYNC, NODE_IOC_SYNCTS, 0);
    } else if (cmd == NODE_IOC_STOP || cmd == NODE_IOC_SUSPEND) {
        h->started = false;
        if (h->sink != NULL) { h->sink->started = false; }
    }
    return 0;
}

static void lea_plug_release(void *file)
{
    s40_lea_plug_hdl_t *h = (s40_lea_plug_hdl_t *)file;
    if (h != NULL && h->sink != NULL) { h->sink->node = NULL; h->sink->started = false; }
    free(file);
}

REGISTER_SOURCE_NODE_PLUG(s40_lea_source_plug) = {
    .uuid = NODE_UUID_LE_AUDIO_SINK, .init = lea_plug_init,
    .get_frame = lea_plug_get_frame, .ioctl = lea_plug_ioctl, .release = lea_plug_release,
};

int s40_br50_lea_open_sink_stream(bool is_bis, uint32_t sample_rate_hz,
                                  uint8_t frame_dms, uint8_t nch, uint32_t bit_rate)
{
    s40_lea_sink_ctx_t *s = sink_ctx(is_bis);
    if (!s->lock_init) { spin_lock_init(&s->lock); s->lock_init = true; }
    s40_br50_lea_close_sink_stream(is_bis);
    (void)jlstream_init();
    spin_lock(&s->lock);
    s->sample_rate_hz = (sample_rate_hz != 0u) ? sample_rate_hz : 48000u;
    s->frame_dms = (frame_dms == 75u || frame_dms == 100u) ? frame_dms : 100u;
    s->nch = (nch >= 2u) ? 2u : 1u;
    s->bit_rate = (bit_rate != 0u) ? bit_rate : 96000u;
    s->rd = 0u; s->wr = 0u; s->count = 0u;
    spin_unlock(&s->lock);

    const char *node_name = is_bis ? S40_LEA_BIS_NODE_NAME : S40_LEA_MEDIA_NODE_NAME;
    struct jlstream *st = jlstream_pipeline_parse_by_node_name(S40_LEA_PIPELINE_UUID, node_name);
    if (st == NULL) { st = jlstream_pipeline_parse(S40_LEA_PIPELINE_UUID, NODE_UUID_LE_AUDIO_SINK); }
    if (st == NULL) { return S40_ERR_IO; }
    jlstream_set_scene(st, STREAM_SCENE_LE_AUDIO);
    jlstream_node_ioctl(st, NODE_UUID_SOURCE, NODE_IOC_SET_BTADDR, (int)(uintptr_t)s);
    jlstream_ioctl(st, NODE_IOC_SET_CHANNEL, (s->nch >= 2u) ? AUDIO_CH_LR : AUDIO_CH_MIX);
    if (jlstream_start(st) != 0) { jlstream_release(st); return S40_ERR_IO; }
    s->stream = st; s->active = true; return S40_OK;
}
void s40_br50_lea_close_sink_stream(bool is_bis)
{
    s40_lea_sink_ctx_t *s = sink_ctx(is_bis);
    if (s->stream != NULL) { jlstream_stop(s->stream, 50u); jlstream_release(s->stream); s->stream = NULL; }
    if (!s->lock_init) { spin_lock_init(&s->lock); s->lock_init = true; }
    spin_lock(&s->lock);
    s->active = false; s->started = false; s->rd = 0u; s->wr = 0u; s->count = 0u; s->node = NULL;
    spin_unlock(&s->lock);
}
int s40_br50_lea_push_lc3_frame(bool is_bis, const uint8_t *data, uint16_t len, uint32_t ts_us)
{
    s40_lea_sink_ctx_t *s = sink_ctx(is_bis);
    if (!s->active || data == NULL || len == 0u || len > S40_LEA_MAX_SDU) { return S40_ERR_STATE; }
    spin_lock(&s->lock);
    if (s->count == S40_LEA_RING_SLOTS) { s->rd = (uint8_t)((s->rd + 1u) % S40_LEA_RING_SLOTS); --s->count; }
    s->slots[s->wr].len = len; s->slots[s->wr].ts_us = ts_us;
    memcpy(s->slots[s->wr].data, data, len);
    s->wr = (uint8_t)((s->wr + 1u) % S40_LEA_RING_SLOTS);
    ++s->count;
    struct stream_node *node = s->node;
    spin_unlock(&s->lock);
    if (node != NULL) { jlstream_wakeup_thread(NULL, node, NULL); }
    return S40_OK;
}
void lea_profile_set_unicast_lc3_decoder_param(void *lc3_info)
{
    const s40_lea_lc3_cfg_t *cfg = (const s40_lea_lc3_cfg_t *)lc3_info;
    if (!g_cis_en || cfg == NULL) { return; }
    uint8_t ch = (cfg->num_channels != 0u) ? cfg->num_channels : 2u;
    uint8_t dms = (cfg->frame_duration != 0u) ? cfg->frame_duration : 100u;
    uint32_t rate = (cfg->sampling_frequency_hz != 0u) ? cfg->sampling_frequency_hz : 48000u;
    uint32_t br = (uint32_t)ch * cfg->octets_per_frame * 80000u / dms;
    if (s40_br50_lea_open_sink_stream(false, rate, dms, ch, br) == S40_OK) {
        g_cis_streaming = true; s40_bt_lea_on_unicast_event(1u, rate, ch);
    }
}
int lea_profile_unicast_lc3_decoder_data(void *buf, u16 len, u16 ts, u8 status)
{
    if (!g_cis_en || status != 0u) { return 0; }
    return (s40_br50_lea_push_lc3_frame(false, (const uint8_t *)buf, len, ts) == S40_OK) ? 0 : -1;
}
void lea_profile_stop_unicast_lc3_decoder(void)
{
    s40_br50_lea_close_sink_stream(false);
    if (g_cis_streaming) { g_cis_streaming = false; s40_bt_lea_on_unicast_event(2u, 0u, 0u); }
}
void lea_profile_ase_codec_configure_status(u16 con_hdl, u8 flag, u8 *param)
{
    (void)param; pacs_server_conn_init(con_hdl);
    s40_log("[S40:LEA ASE_CODEC con=0x%04x st=%u]\n", (unsigned)con_hdl, (unsigned)flag);
}
void lea_profile_ase_enable_status(u16 con_hdl, u8 flag, u8 *param)
{
    (void)param; (void)ascs_server_check_profile_connect_ok(con_hdl);
    (void)check_sink_ase_id_cis_is_streaming(0u);
    s40_log("[S40:LEA ASE_ENABLE con=0x%04x st=%u]\n", (unsigned)con_hdl, (unsigned)flag);
}
void lea_profile_ase_disable_status(u16 con_hdl, u8 flag, u8 *param)
{
    (void)con_hdl; (void)flag; (void)param; lea_profile_stop_unicast_lc3_decoder();
}
void s40_br50_lea_gatt_register(const uint8_t *user_profile_db)
{
    if (g_lea_gatt_ready) { return; }
    g_lea_gatt_ready = true;
    if (user_profile_db != NULL) { le_audio_user_server_profile_init(user_profile_db); }
    le_audio_init(1u);
}
void s40_br50_lea_unicast_init(void)
{
    if (g_unicast_ready) { return; }
    g_unicast_ready = true;
    (void)le_audio_unicast_sink_init(1u);
    if (g_cis_en) { bt_le_audio_adv_enable(0u); }
}
int s40_hal_bt_set_lea_cis_enabled(bool en)
{
    g_cis_en = en; if (!en) { lea_profile_stop_unicast_lc3_decoder(); } return S40_OK;
}
bool s40_br50_lea_is_cis_streaming(void) { return g_cis_streaming; }
bool s40_br50_lea_is_bis_streaming(void) { return g_sinks[1].active; }
