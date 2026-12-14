#ifndef S40_BR50_ANC_BACKEND_H
#define S40_BR50_ANC_BACKEND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s40/hal/audio_hw.h"

/* The app_core task owns ANC transitions and the HFP graph reservation. */
void s40_br50_anc_poll(uint32_t now_ms);
bool s40_br50_anc_hfp_reserve(uint32_t now_ms);
void s40_br50_anc_hfp_release(void);
void s40_br50_anc_shutdown(void);

/* Shared BR50 Smart ANC backend hooks (anc_backend.c / anc_dma_drc.c / anc_overlay.c). */
void *s40_br50_anc_param_ptr(void);
bool s40_br50_anc_can_enable_dma(void);
bool s40_br50_anc_dma_is_active(void);

void anc_dma_force_stop_hw(void);
void s40_br50_anc_drc_apply(void *param_void);
bool s40_br50_anc_drc_needs_reopen(void);
void s40_br50_anc_fade_reset_override(void);
void s40_br50_anc_fade_zero(bool send_hw);
uint16_t s40_br50_anc_fade_max_gain(void);
void s40_br50_anc_fade_apply(uint8_t applied_mode, uint16_t default_gain);
void s40_br50_anc_fade_begin(bool fade_in, uint32_t now_ms);
bool s40_br50_anc_fade_step(uint8_t applied_mode, uint16_t default_gain, uint32_t now_ms);

int s40_br50_anc_overlay_load_factory(void *param_void, const uint8_t sample_rate[4],
                                      const s40_anc_coeff_layout_t *layout);
void s40_br50_anc_overlay_apply_all(void);
void s40_br50_anc_overlay_poll(uint8_t applied_mode);

#endif
