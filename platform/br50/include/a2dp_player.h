#ifndef S40_BR50_A2DP_PLAYER_H
#define S40_BR50_A2DP_PLAYER_H

#include "s40/hal/bt_radio.h"

enum s40_a2dp_event {
    S40_A2DP_START,
    S40_A2DP_STOP,
    S40_A2DP_DISCONNECT,
    S40_A2DP_VOLUME,
    S40_A2DP_LINK,
    S40_A2DP_GRAPH,
    S40_HFP_SCO,
    S40_HFP_GRAPH,
    S40_HFP_VOLUME,
};

void s40_br50_a2dp_init(void);
void s40_br50_a2dp_post(enum s40_a2dp_event event, const uint8_t peer[6], uint32_t value);
void s40_br50_a2dp_handle_message(const int *message);
void s40_br50_a2dp_poll(uint32_t now_ms);
bool s40_br50_a2dp_is_active(void);
void s40_br50_a2dp_shutdown(void);
void s40_br50_a2dp_hold_for_call(bool hold);
void s40_br50_a2dp_hold_for_fit(bool hold);
void s40_br50_a2dp_hold_for_uac(bool hold);
void s40_br50_a2dp_hold_for_lea(bool hold);
void s40_br50_bt_emit_event(s40_bt_event_id_t event, uint32_t value);

struct jlstream;
void s40_br50_a2dp_report_format(const struct jlstream *stream);
void s40_br50_a2dp_read_snapshot(const struct jlstream *stream, uint8_t peer[6], s40_a2dp_snapshot_t *out);
void s40_br50_a2dp_flow_init(void);
void s40_br50_a2dp_flow_begin(void);
void s40_br50_a2dp_read_flow(s40_a2dp_flow_t *out);
void s40_br50_a2dp_volume_init(void);
void s40_br50_a2dp_phone_volume(uint32_t volume, bool stream_open);
void s40_br50_a2dp_step_volume(bool increase, bool stream_open);
void s40_br50_a2dp_sync_volume(void);
void s40_br50_media_sync_node_volume(const char *node, int vol_pct);
void s40_br50_lea_sync_volume_pct(int vol_pct);
uint8_t s40_br50_a2dp_get_volume_pct(void);
void s40_br50_a2dp_note_pcm_peak(uint16_t peak_q15);
void s40_br50_hfp_set_level(uint32_t level, bool stream_open);
void s40_br50_hfp_nudge_level(bool increase, bool stream_open);
void s40_br50_hfp_sync_volume(void);

#endif
