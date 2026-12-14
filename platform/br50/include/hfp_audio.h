#ifndef S40_BR50_HFP_AUDIO_H
#define S40_BR50_HFP_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

/* Call these from app_core, which also owns A2DP and the DAC handover. */
void s40_br50_hfp_sco(const uint8_t peer[6], uint32_t value);
void s40_br50_hfp_disconnect(const uint8_t peer[6]);
void s40_br50_hfp_volume(const uint8_t peer[6], uint32_t level);
void s40_br50_hfp_graph_event(uint32_t value);
void s40_br50_hfp_poll(uint32_t now_ms);
bool s40_br50_hfp_is_active(void);
bool s40_br50_hfp_key(void);
bool s40_br50_hfp_step_volume(bool increase);
void s40_br50_hfp_shutdown(void);
void s40_br50_hfp_mic_stats(unsigned *blocks, unsigned *peak_max);
void s40_br50_talk_mic_ensure_ch_added(void);

#endif
