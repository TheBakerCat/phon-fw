#ifndef S40_HAL_AUDIO_HW_H
#define S40_HAL_AUDIO_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int s40_hal_audio_init_diff_dac(void);
int s40_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames, uint32_t sr_hz, bool blocking);
int s40_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5], size_t count, float preamp_l_db, float preamp_r_db);
int s40_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_AUDIO_HW_H */
