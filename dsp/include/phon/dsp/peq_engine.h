#ifndef PHON_DSP_PEQ_ENGINE_H
#define PHON_DSP_PEQ_ENGINE_H

/*
 * 64-Band Independent L/R IEEE-754 Float PEQ Engine + Stage-1 S40 Driver Curve
 *
 * Pure DSP package (zero hardware dependencies):
 *   - Stage 1: Verbatim 12-band S40 v1.0.3.0 acoustic driver compensation
 *   - User and factory filters share 64 sections per channel
 *   - 64-frame raised-cosine glitch-free live crossfade
 *   - Reference Direct-Form II Transposed (DF2T) IEEE-754 float processor
 */

#include "phon/dsp/biquad_sos.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_DRIVER_COMP_BANDS           12u
#define PHON_DRIVER_COMP_ACTIVE_BANDS    10u
#define PHON_DRIVER_COMP_GLOBAL_GAIN_DB  (4.00f)
#define PHON_PEQ_XFADE_FRAMES            64u

/*
 * Enable the software DF2T reference processor and its 64-frame crossfade
 * snapshot state (~5.4 KiB static BSS). Set PHON_PEQ_ENABLE_SW_REF=0 (or define
 * PHON_PEQ_OMIT_SW_REF) when biquad SOS execution runs solely in EQ hardware.
 */
#ifndef PHON_PEQ_ENABLE_SW_REF
#ifdef PHON_PEQ_OMIT_SW_REF
#define PHON_PEQ_ENABLE_SW_REF 0
#else
#define PHON_PEQ_ENABLE_SW_REF 1
#endif
#endif

/* Stage-1 S40 acoustic compensation compiler (phon_driver_curve.c) */
typedef struct {
    uint8_t type;       /* phon_biquad_type_t */
    uint8_t is_slope;   /* 1 if q_or_slope is shelf slope S (not Q) */
    float   freq_hz;
    float   q_or_slope;
    float   gain_db;
} phon_driver_band_desc_t;

size_t phon_driver_curve_get_bands(phon_driver_band_desc_t *out, size_t max_count);
float  phon_driver_curve_global_gain_db(void);
void phon_driver_curve_compile(uint32_t sample_rate_hz, bool enabled,
                              float out_sos[PHON_DRIVER_COMP_BANDS][5]);
void phon_driver_curve_set_fit_slots(uint32_t sample_rate_hz, float boost_db,
                                    bool enabled,
                                    float out_sos[PHON_DRIVER_COMP_BANDS][5]);

/* 64-band L/R PEQ engine lifecycle & controls (peq_engine.c) */
void     phon_peq_init(void);
int      phon_peq_set_preamp(float preamp_l_db, float preamp_r_db);
int      phon_peq_get_preamp(float *out_preamp_l_db, float *out_preamp_r_db);

int      phon_peq_set_band(uint8_t channel_mask, uint8_t band_idx,
                          const phon_peq_band_t *band);
int      phon_peq_get_band(uint8_t channel_mask, uint8_t band_idx,
                          phon_peq_band_t *out_band);

int      phon_peq_set_driver_comp_enabled(bool enabled);
bool     phon_peq_get_driver_comp_enabled(void);
void     phon_peq_set_fit_comp(float boost_l_db, float boost_r_db, bool enabled);

typedef int (*phon_peq_studio_sync_fn_t)(uint32_t sample_rate_hz);

void     phon_peq_set_studio_sync_cb(phon_peq_studio_sync_fn_t cb);
void     phon_peq_set_studio_mode_active(bool active);
bool     phon_peq_is_studio_mode_active(void);

int      phon_peq_commit(uint32_t sample_rate_hz);
int      phon_peq_apply_compiled(uint32_t sample_rate_hz,
                                bool driver_comp_enabled,
                                float preamp_l_db,
                                float preamp_r_db,
                                const float slots_l[PHON_PEQ_MAX_BANDS][5],
                                const float slots_r[PHON_PEQ_MAX_BANDS][5]);
int      phon_peq_set_compiled_slot(bool right_ch, uint8_t slot_idx,
                                   const float sos[5]);
uint32_t phon_peq_get_sample_rate(void);

/* 64-section L/R SOS arrays ready for phon_hal_eq_push_slots() */
const float (*phon_peq_get_slots_l(void))[5];
const float (*phon_peq_get_slots_r(void))[5];
const float (*phon_peq_get_driver_slots(void))[5];
const float (*phon_peq_get_driver_slots_r(void))[5];
/* Pack factory then user sections. A NULL output counts sections without writing. */
size_t phon_peq_pack_slots(float (*out)[5], const float (*driver)[5], size_t driver_count,
                         const float (*user)[5], size_t capacity);
int          phon_peq_read_slot_sos(bool right_ch, uint8_t band_idx, float out_sos[5]);

/* Reference DF2T float processor (Stage 1 + Stage 2 + preamp + 64-frame xfade) */
int phon_peq_process_reference_f32(float *pcm_l, float *pcm_r, uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_PEQ_ENGINE_H */
