#include "a2dp_player.h"
#include "audio_fx_chain.h"

#include <string.h>

#include "phon/hal/audio_hw.h"
#include "phon/hal/pm.h"

#include "system/includes.h"
#include "btstack/avctp_user.h"
#include "jlstream.h"
#include "audio_config.h"
#include "audio_dvol.h"
#include "syscfg_id.h"
#include "volume_node.h"

#define PHON_MEDIA_VOLUME_MAX  16
#define PHON_AVRCP_VOLUME_MAX 127
#define PHON_HFP_VOLUME_MAX 15

extern void phon_log(const char *fmt, ...);
extern bool phon_br50_lea_uses_vcs_volume(void) __attribute__((weak));

static volatile int g_media_volume = PHON_MEDIA_VOLUME_MAX;
static volatile int g_media_max_volume = PHON_MEDIA_VOLUME_MAX;
static volatile int g_lea_volume = 8; /* Matches initial VCS 0x80 (50%) */
static volatile int g_lea_vol_last_rc = 0;
static volatile int g_call_volume = 8;
static volatile uint32_t g_media_duck_pct = 0u;
static volatile uint32_t g_pcm_peak_q15 = 0u;
static volatile uint32_t g_pcm_peak_ms = 0u;

s16 app_audio_get_volume(u8 state)
{
    if (state == APP_AUDIO_STATE_CALL) { return (s16)g_call_volume; }
    if (phon_br50_lea_uses_vcs_volume != NULL && phon_br50_lea_uses_vcs_volume()) {
        return (s16)g_lea_volume;
    }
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
        phon_br50_fx_notify_volume_pct(phon_br50_a2dp_get_volume_pct());
    }
}

void app_audio_state_exit(u8 state)
{
    if (state == APP_AUDIO_STATE_MUSIC) {
        g_media_max_volume = PHON_MEDIA_VOLUME_MAX;
    }
}

void app_audio_change_volume(u8 state, s16 volume)
{
    if (state != APP_AUDIO_STATE_MUSIC) { return; }
    if (volume < 0) { volume = 0; }
    const int cap = g_media_max_volume;
    if (volume > cap) { volume = (s16)cap; }
    g_media_volume = volume;
    phon_br50_fx_notify_volume_pct(phon_br50_a2dp_get_volume_pct());
}

static int set_node_volume_level(const char *node, s16 level, bool apply_duck)
{
    if (apply_duck && level > 0) {
        uint32_t duck = g_media_duck_pct;
        if (duck > 90u) { duck = 90u; }
        level = (s16)(((int32_t)level * (int32_t)(100u - duck) + 50) / 100);
    }
    struct volume_cfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.bypass = VOLUME_NODE_CMD_SET_VOL;
    cfg.cur_vol = level;
    return jlstream_set_node_param(NODE_UUID_VOLUME_CTRLER, node, &cfg, sizeof(cfg));
}

static void sync_node_volume(const char *node, u8 state)
{
    set_node_volume_level(node, app_audio_get_volume(state), state == APP_AUDIO_STATE_MUSIC);
}

void phon_hal_audio_set_media_duck_pct(uint8_t duck_pct)
{
    if (duck_pct > 90u) { duck_pct = 90u; }
    g_media_duck_pct = duck_pct;
    sync_node_volume("Vol_BtmMusic", APP_AUDIO_STATE_MUSIC);
    set_node_volume_level("Vol_LEAudio", (s16)g_lea_volume, true);
    sync_node_volume("Vol_Auracast", APP_AUDIO_STATE_MUSIC);
    sync_node_volume("Vol_PcspkMusic", APP_AUDIO_STATE_MUSIC);
}

void phon_br50_a2dp_note_pcm_peak(uint16_t peak_q15)
{
    uint32_t prev = g_pcm_peak_q15;
    uint32_t next = (peak_q15 >= prev) ? ((prev + peak_q15) >> 1u)
                                       : (((prev * 31u) + peak_q15) >> 5u);
    g_pcm_peak_q15 = next;
    g_pcm_peak_ms = phon_hal_uptime_ms();
}

uint16_t phon_hal_audio_get_playback_level_q15(void)
{
    if ((phon_hal_uptime_ms() - g_pcm_peak_ms) > 350u) { return 0u; }
    if (g_media_volume <= 0) { return 0u; }
    uint32_t lvl = g_pcm_peak_q15;
    return (lvl > 32767u) ? 32767u : (uint16_t)lvl;
}

uint8_t phon_br50_a2dp_get_volume_pct(void)
{
    const int vol = g_media_volume;
    const int cap = g_media_max_volume;
    if (vol <= 0 || cap <= 0) { return 0u; }
    const int pct = (vol * 100 + cap / 2) / cap;
    return (pct > 100) ? 100u : (uint8_t)pct;
}

void phon_br50_a2dp_sync_volume(void)
{
    sync_node_volume("Vol_BtmMusic", APP_AUDIO_STATE_MUSIC);
    phon_br50_fx_notify_volume_pct(phon_br50_a2dp_get_volume_pct());
    phon_log("[PHON:A2DP volume=%d/%d]\n", g_media_volume, g_media_max_volume);
}

void phon_br50_media_sync_node_volume(const char *node, int vol_pct)
{
    if (node == NULL) { return; }
    if (vol_pct >= 0) {
        if (vol_pct > 100) { vol_pct = 100; }
        const int cap = g_media_max_volume;
        const s16 lvl = (s16)((vol_pct * cap + 50) / 100);
        app_audio_change_volume(APP_AUDIO_STATE_MUSIC, lvl);
    }
    sync_node_volume(node, APP_AUDIO_STATE_MUSIC);
    phon_br50_fx_notify_volume_pct(phon_br50_a2dp_get_volume_pct());
}

static s16 lea_vcs_to_level(uint8_t vcs_vol, bool muted)
{
    const int cap = g_media_max_volume;
    s16 lvl = 0;
    if (!muted && vcs_vol > 0u) {
        lvl = (s16)(((int)vcs_vol * cap + 127) / 255);
        if (lvl < 1) { lvl = 1; }
        if (lvl > cap) { lvl = (s16)cap; }
    }
    return lvl;
}

void phon_br50_lea_set_vcs_volume_state(uint8_t vcs_vol, bool muted)
{
    g_lea_volume = lea_vcs_to_level(vcs_vol, muted);
}

/* Isolated LE Audio VCS volume sync: maps raw VCS 0..255 (and mute) identically
 * to Classic AVRCP 0..127 -> 0..cap without mutating Classic A2DP g_media_volume. */
void phon_br50_lea_sync_vcs_volume(uint8_t vcs_vol, bool muted)
{
    const s16 lvl = lea_vcs_to_level(vcs_vol, muted);
    g_lea_volume = lvl;
    const int rc = set_node_volume_level("Vol_LEAudio", lvl, true);
    g_lea_vol_last_rc = rc;
    const uint8_t vol_pct = muted ? 0u : (uint8_t)(((int)vcs_vol * 100 + 127) / 255);
    phon_br50_fx_notify_volume_pct(vol_pct);
    phon_log("[PHON:LEA volume=%u/255 lvl=%d/%d mute=%u rc=%d]\n",
             (unsigned)vcs_vol, (int)lvl, g_media_max_volume, (unsigned)muted, rc);
}

void phon_br50_lea_get_volume_diag(int *out_lea_lvl, int *out_media_lvl, int *out_last_rc)
{
    if (out_lea_lvl != NULL)   { *out_lea_lvl   = g_lea_volume; }
    if (out_media_lvl != NULL) { *out_media_lvl = g_media_volume; }
    if (out_last_rc != NULL)   { *out_last_rc   = g_lea_vol_last_rc; }
}

void phon_br50_lea_sync_volume_pct(int vol_pct)
{
    if (vol_pct < 0) { vol_pct = 0; }
    if (vol_pct > 100) { vol_pct = 100; }
    const uint8_t vcs_vol = (uint8_t)((vol_pct * 255 + 50) / 100);
    phon_br50_lea_sync_vcs_volume(vcs_vol, vol_pct == 0);
}

void phon_br50_hfp_sync_volume(void)
{
    sync_node_volume("Vol_BtcCall", APP_AUDIO_STATE_CALL);
    phon_log("[PHON:HFP volume=%d/%d]\n", g_call_volume, PHON_HFP_VOLUME_MAX);
}

void phon_br50_hfp_set_level(uint32_t level, bool stream_open)
{
    if (level <= PHON_HFP_VOLUME_MAX && g_call_volume != (int)level) {
        g_call_volume = (int)level;
        if (stream_open) { phon_br50_hfp_sync_volume(); }
    }
}

void phon_br50_hfp_nudge_level(bool increase, bool stream_open)
{
    const int level = g_call_volume + (increase ? 1 : -1);
    phon_br50_hfp_set_level((uint32_t)level, stream_open);
}

static void a2dp_set_volume(s16 level, bool stream_open)
{
    const s16 before = app_audio_get_volume(APP_AUDIO_STATE_MUSIC);
    app_audio_change_volume(APP_AUDIO_STATE_MUSIC, level);
    if (stream_open && before != app_audio_get_volume(APP_AUDIO_STATE_MUSIC)) {
        phon_br50_a2dp_sync_volume();
    }
}

void phon_br50_a2dp_phone_volume(uint32_t volume, bool stream_open)
{
    if (volume <= PHON_AVRCP_VOLUME_MAX) {
        const uint32_t cap = (uint32_t)g_media_max_volume;
        uint32_t lvl = 0u;
        if (volume > 0u) {
            lvl = (volume * cap + (PHON_AVRCP_VOLUME_MAX / 2u)) / PHON_AVRCP_VOLUME_MAX;
            if (lvl < 1u) { lvl = 1u; }
            if (lvl > cap) { lvl = cap; }
        }
        a2dp_set_volume((s16)lvl, stream_open);
    }
}

static int a2dp_report_volume(void)
{
    const int level = app_audio_get_volume(APP_AUDIO_STATE_MUSIC);
    const int cap = g_media_max_volume;
    return (cap > 0) ? (level * PHON_AVRCP_VOLUME_MAX / cap) : 0;
}

static void a2dp_receive_volume(int volume)
{
    /* The SDK's unaddressed callback is safe only with one Classic peer. */
    if (bt_get_total_connect_dev() == 1u) {
        phon_br50_a2dp_post(PHON_A2DP_VOLUME, NULL, (uint32_t)volume);
    }
}

void phon_br50_a2dp_step_volume(bool increase, bool stream_open)
{
    const int level = app_audio_get_volume(APP_AUDIO_STATE_MUSIC) + (increase ? 1 : -1);
    a2dp_set_volume((s16)level, stream_open);
}

void phon_br50_a2dp_volume_init(void)
{
    s16 level;
    if (syscfg_read(CFG_SYS_VOL, &level, sizeof(level)) == (int)sizeof(level) &&
        level >= 0 && level <= PHON_MEDIA_VOLUME_MAX) {
        g_media_volume = level;
    }
    if (syscfg_read(CFG_MUSIC_VOL, &level, sizeof(level)) == (int)sizeof(level) &&
        level >= 0 && level <= PHON_MEDIA_VOLUME_MAX) {
        g_media_volume = level;
    }
    (void)audio_digital_vol_init(NULL, 0u);
    bt_music_vol_change_handle_register(a2dp_receive_volume, a2dp_report_volume);
}
