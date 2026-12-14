/*
 * Haylou S40 (br50) — Live Psychoacoustics (C1-C3), 48 kHz Convolver (C4)
 * and F1 Clickless Transition Audio FX Chain
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_BR50_AUDIO_FX_CHAIN_H
#define S40_BR50_AUDIO_FX_CHAIN_H

#include <stdbool.h>
#include <stdint.h>

void s40_br50_fx_init(void);
void s40_br50_fx_poll(uint32_t now_ms);
void s40_br50_fx_stream_start(uint32_t sample_rate_hz);
void s40_br50_fx_stream_stop(void);
void s40_br50_fx_notify_volume_pct(uint8_t vol_pct);
void s40_br50_fx_process_24bit(int32_t *pcm, unsigned frames, uint32_t sample_rate_hz);

bool s40_br50_fx_has_pending_job(void);
bool s40_br50_fx_is_psycho_active(void);
bool s40_br50_fx_is_convolver_active(void);
int  s40_br50_fx_convolver_load_builtin_preset(uint8_t preset_id);

#endif /* S40_BR50_AUDIO_FX_CHAIN_H */
