#ifndef PHON_BR50_HFP_AUDIO_H
#define PHON_BR50_HFP_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

/* Call these from app_core, which also owns A2DP and the DAC handover. */
void phon_br50_hfp_sco(const uint8_t peer[6], uint32_t value);
void phon_br50_hfp_disconnect(const uint8_t peer[6]);
void phon_br50_hfp_volume(const uint8_t peer[6], uint32_t level);
void phon_br50_hfp_graph_event(uint32_t value);
void phon_br50_hfp_poll(uint32_t now_ms);
bool phon_br50_hfp_is_active(void);
bool phon_br50_hfp_key(void);
bool phon_br50_hfp_step_volume(bool increase);
void phon_br50_hfp_shutdown(void);
void phon_br50_hfp_mic_stats(unsigned *blocks, unsigned *peak_max);
void phon_br50_talk_mic_ensure_ch_added(void);

#endif
