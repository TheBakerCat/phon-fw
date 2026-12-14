#include "a2dp_player.h"
#include "audio_fx_chain.h"

#include <string.h>

#include "s40/hal/audio_hw.h"
#include "s40/hal/pm.h"

#include "system/includes.h"
#include "btstack/avctp_user.h"
#include "jlstream.h"
#include "audio_config.h"
#include "audio_dvol.h"
#include "syscfg_id.h"
#include "volume_node.h"

#define S40_MEDIA_VOLUME_MAX  16
#define S40_AVRCP_VOLUME_MAX 127
#define S40_HFP_VOLUME_MAX 15

extern void s40_log(const char *fmt, ...);

static volatile int g_media_volume = S40_MEDIA_VOLUME_MAX;
static volatile int g_media_max_volume = S40_MEDIA_VOLUME_MAX;
static volatile int g_lea_volume = S40_MEDIA_VOLUME_MAX;
static volatile int g_call_volume = 8;
static volatile uint32_t g_media_duck_pct = 0u;
static volatile uint32_t g_pcm_peak_q15 = 0u;
static volatile uint32_t g_pcm_peak_ms = 0u;

s16 app_audio_get_volume(u8 state)
{
    if (state == APP_AUDIO_STATE_CALL) { return (s16)g_call_volume; }
    return (s16)g_media_volume;
}

u8 app_audio_get_mute_state(u8 state)
{
    (void)state;
    return app_audio_get_volume(state) == 0;
}

void app_audio_state_switch(u8 state, s16 max_volume, dvol_handle *handle)
{
    (void)handle;
    if (state == APP_AUDIO_STATE_MUSIC && max_volume > 0) {
        g_media_max_volume = max_volume;
        s40_br50_fx_notify_volume_pct(s40_br50_a2dp_get_volume_pct());
    }
}

void app_audio_state_exit(u8 state)
{
    if (state == APP_AUDIO_STATE_MUSIC) {
        g_media_max_volume = S40_MEDIA_VOLUME_MAX;
    }
}

void app_audio_change_volume(u8 state, s16 volume)
{
    if (state != APP_AUDIO_STATE_MUSIC) { return; }
    if (volume < 0) { volume = 0; }
    const int cap = g_media_max_volume;
    if (volume > cap) { volume = (s16)cap; }
    g_media_volume = volume;
    s40_br50_fx_notify_volume_pct(s40_br50_a2dp_get_volume_pct());
}

static void sync_node_volume(const char *node, u8 state)
{
    s16 level = app_audio_get_volume(state);
    if (state == APP_AUDIO_STATE_MUSIC) {
        uint32_t duck = g_media_duck_pct;
        if (duck > 90u) { duck = 90u; }
        level = (s16)(((int32_t)level * (int32_t)(100u - duck) + 50) / 100);
    }
    struct volume_cfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bypass = VOLUME_NODE_CMD_SET_VOL;
    cfg.cur_vol = level;
    (void)jlstream_set_node_param(NODE_UUID_VOLUME_CTRLER, node, &cfg, sizeof(cfg));
}

void s40_hal_audio_set_media_duck_pct(uint8_t duck_pct)
{
    if (duck_pct > 90u) { duck_pct = 90u; }
    g_media_duck_pct = duck_pct;
    static const char *const k_media_nodes[] = {
        "Vol_BtmMusic", "Vol_LEAudio", "Vol_Auracast", "Vol_PcspkMusic",
    };
    for (size_t i = 0u; i < sizeof(k_media_nodes) / sizeof(k_media_nodes[0]); ++i) {
        sync_node_volume(k_media_nodes[i], APP_AUDIO_STATE_MUSIC);
    }
}

void s40_br50_a2dp_note_pcm_peak(uint16_t peak_q15)
{
    uint32_t prev = g_pcm_peak_q15;
    uint32_t next = (peak_q15 >= prev) ? ((prev + peak_q15) >> 1u)
                                       : (((prev * 31u) + peak_q15) >> 5u);
    g_pcm_peak_q15 = next;
    g_pcm_peak_ms = s40_hal_uptime_ms();
}

uint16_t s40_hal_audio_get_playback_level_q15(void)
{
    if ((s40_hal_uptime_ms() - g_pcm_peak_ms) > 350u) { return 0u; }
    if (g_media_volume <= 0) { return 0u; }
    uint32_t lvl = g_pcm_peak_q15;
    return (lvl > 32767u) ? 32767u : (uint16_t)lvl;
}

uint8_t s40_br50_a2dp_get_volume_pct(void)
{
    const int vol = g_media_volume;
    const int cap = g_media_max_volume;
    if (vol <= 0 || cap <= 0) { return 0u; }
    const int pct = (vol * 100 + cap / 2) / cap;
    return (pct > 100) ? 100u : (uint8_t)pct;
}

void s40_br50_a2dp_sync_volume(void)
{
    sync_node_volume("Vol_BtmMusic", APP_AUDIO_STATE_MUSIC);
    s40_br50_fx_notify_volume_pct(s40_br50_a2dp_get_volume_pct());
    s40_log("[S40:A2DP volume=%d/%d]\n", g_media_volume, g_media_max_volume);
}

void s40_br50_media_sync_node_volume(const char *node, int vol_pct)
{
    if (node == NULL) { return; }
    if (vol_pct >= 0) {
        if (vol_pct > 100) { vol_pct = 100; }
        const int cap = g_media_max_volume;
        const s16 lvl = (s16)((vol_pct * cap + 50) / 100);
        app_audio_change_volume(APP_AUDIO_STATE_MUSIC, lvl);
    }
    sync_node_volume(node, APP_AUDIO_STATE_MUSIC);
    s40_br50_fx_notify_volume_pct(s40_br50_a2dp_get_volume_pct());
}

/* Isolated LE Audio VCS volume sync: updates Vol_LEAudio without mutating Classic A2DP g_media_volume. */
void s40_br50_lea_sync_volume_pct(int vol_pct)
{
    if (vol_pct < 0) { vol_pct = 0; }
    if (vol_pct > 100) { vol_pct = 100; }
    const int cap = g_media_max_volume;
    s16 lvl = (s16)((vol_pct * cap + 50) / 100);
    g_lea_volume = lvl;
    uint32_t duck = g_media_duck_pct;
    if (duck > 90u) { duck = 90u; }
    lvl = (s16)(((int32_t)lvl * (int32_t)(100u - duck) + 50) / 100);
    struct volume_cfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bypass = VOLUME_NODE_CMD_SET_VOL;
    cfg.cur_vol = lvl;
    (void)jlstream_set_node_param(NODE_UUID_VOLUME_CTRLER, "Vol_LEAudio", &cfg, sizeof(cfg));
    s40_br50_fx_notify_volume_pct((uint8_t)vol_pct);
}

void s40_br50_hfp_sync_volume(void)
{
    sync_node_volume("Vol_BtcCall", APP_AUDIO_STATE_CALL);
    s40_log("[S40:HFP volume=%d/%d]\n", g_call_volume, S40_HFP_VOLUME_MAX);
}

void s40_br50_hfp_set_level(uint32_t level, bool stream_open)
{
    if (level <= S40_HFP_VOLUME_MAX && g_call_volume != (int)level) {
        g_call_volume = (int)level;
        if (stream_open) { s40_br50_hfp_sync_volume(); }
    }
}

void s40_br50_hfp_nudge_level(bool increase, bool stream_open)
{
    const int level = g_call_volume + (increase ? 1 : -1);
    s40_br50_hfp_set_level((uint32_t)level, stream_open);
}

static void a2dp_set_volume(s16 level, bool stream_open)
{
    const s16 before = app_audio_get_volume(APP_AUDIO_STATE_MUSIC);
    app_audio_change_volume(APP_AUDIO_STATE_MUSIC, level);
    if (stream_open && before != app_audio_get_volume(APP_AUDIO_STATE_MUSIC)) {
        s40_br50_a2dp_sync_volume();
    }
}

void s40_br50_a2dp_phone_volume(uint32_t volume, bool stream_open)
{
    if (volume <= S40_AVRCP_VOLUME_MAX) {
        const uint32_t cap = (uint32_t)g_media_max_volume;
        a2dp_set_volume((s16)(((volume + 1u) * cap) / S40_AVRCP_VOLUME_MAX), stream_open);
    }
}

static int a2dp_report_volume(void)
{
    const int level = app_audio_get_volume(APP_AUDIO_STATE_MUSIC);
    const int cap = g_media_max_volume;
    return (cap > 0) ? (level * S40_AVRCP_VOLUME_MAX / cap) : 0;
}

static void a2dp_receive_volume(int volume)
{
    /* The SDK's unaddressed callback is safe only with one Classic peer. */
    if (bt_get_total_connect_dev() == 1u) {
        s40_br50_a2dp_post(S40_A2DP_VOLUME, NULL, (uint32_t)volume);
    }
}

void s40_br50_a2dp_step_volume(bool increase, bool stream_open)
{
    const int level = app_audio_get_volume(APP_AUDIO_STATE_MUSIC) + (increase ? 1 : -1);
    a2dp_set_volume((s16)level, stream_open);
}

void s40_br50_a2dp_volume_init(void)
{
    s16 level;
    if (syscfg_read(CFG_SYS_VOL, &level, sizeof(level)) == (int)sizeof(level) &&
        level >= 0 && level <= S40_MEDIA_VOLUME_MAX) {
        g_media_volume = level;
    }
    if (syscfg_read(CFG_MUSIC_VOL, &level, sizeof(level)) == (int)sizeof(level) &&
        level >= 0 && level <= S40_MEDIA_VOLUME_MAX) {
        g_media_volume = level;
    }
    (void)audio_digital_vol_init(NULL, 0u);
    bt_music_vol_change_handle_register(a2dp_receive_volume, a2dp_report_volume);
}
