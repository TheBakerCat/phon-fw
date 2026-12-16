#ifndef PHON_BR50_A2DP_PLAYER_H
#define PHON_BR50_A2DP_PLAYER_H

#include "phon/hal/bt_radio.h"

enum phon_a2dp_event {
    PHON_A2DP_START,
    PHON_A2DP_STOP,
    PHON_A2DP_DISCONNECT,
    PHON_A2DP_VOLUME,
    PHON_A2DP_LINK,
    PHON_A2DP_GRAPH,
    PHON_HFP_SCO,
    PHON_HFP_GRAPH,
    PHON_HFP_VOLUME,
};

void phon_br50_a2dp_init(void);
void phon_br50_a2dp_post(enum phon_a2dp_event event, const uint8_t peer[6], uint32_t value);
void phon_br50_a2dp_handle_message(const int *message);
void phon_br50_a2dp_poll(uint32_t now_ms);
bool phon_br50_a2dp_is_active(void);
void phon_br50_a2dp_shutdown(void);
void phon_br50_a2dp_hold_for_call(bool hold);
void phon_br50_a2dp_hold_for_fit(bool hold);
void phon_br50_a2dp_hold_for_uac(bool hold);
void phon_br50_a2dp_hold_for_lea(bool hold);
void phon_br50_bt_emit_event(phon_bt_event_id_t event, uint32_t value);
void phon_br50_bt_drain_muted_a2dp_peers(const uint8_t *active_peer);
void phon_br50_bt_try_multipoint_auto_return(const uint8_t *stopped_peer);

struct jlstream;
void phon_br50_a2dp_report_format(const struct jlstream *stream);
void phon_br50_a2dp_read_snapshot(const struct jlstream *stream, uint8_t peer[6], phon_a2dp_snapshot_t *out);
void phon_br50_a2dp_flow_init(void);
void phon_br50_a2dp_flow_begin(void);
void phon_br50_a2dp_read_flow(phon_a2dp_flow_t *out);
void phon_br50_a2dp_volume_init(void);
void phon_br50_a2dp_phone_volume(uint32_t volume, bool stream_open);
void phon_br50_a2dp_step_volume(bool increase, bool stream_open);
void phon_br50_a2dp_sync_volume(void);
void phon_br50_media_sync_node_volume(const char *node, int vol_pct);
void phon_br50_lea_sync_volume_pct(int vol_pct);
void phon_br50_lea_set_vcs_volume_state(uint8_t vcs_vol, bool muted);
void phon_br50_lea_sync_vcs_volume(uint8_t vcs_vol, bool muted);
void phon_br50_lea_get_volume_diag(int *out_lea_lvl, int *out_media_lvl, int *out_last_rc);
uint8_t phon_br50_a2dp_get_volume_pct(void);
void phon_br50_a2dp_note_pcm_peak(uint16_t peak_q15);
void phon_br50_hfp_set_level(uint32_t level, bool stream_open);
void phon_br50_hfp_nudge_level(bool increase, bool stream_open);
void phon_br50_hfp_sync_volume(void);

#endif
