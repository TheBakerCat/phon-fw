#ifndef PHON_DSP_LOUDNESS_H
#define PHON_DSP_LOUDNESS_H

/*
 * Auto-Loudness Compensation (Fletcher-Munson / ISO 226:2003 Approximation)
 *
 * Pure C11, zero hardware dependencies, zero libm.
 * Dynamically computes bass (~85 Hz low-shelf) and treble (~9.5 kHz high-shelf)
 * compensation from the current system volume step. Usable either as:
 *   1. Filter/SOS generator (for hardware JL_EQ injection), or
 *   2. Standalone stereo float32 processor at 48 kHz (or 8..192 kHz).
 */

#include "phon/dsp/biquad_sos.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_LOUDNESS_ERR_ARG       (-22)
#define PHON_LOUDNESS_BASS_HZ       85.0f
#define PHON_LOUDNESS_TREBLE_HZ     9500.0f
#define PHON_LOUDNESS_SHELF_Q       0.70710678f

typedef struct {
    bool  enabled;
    bool  auto_headroom;      /* Attenuate digital gain by max boost in process_f32 */
    float strength;           /* 0.0 .. 1.0 (default 1.0) */
    float ref_spl_db;         /* Flat reference listening level (default 80 dB SPL) */
    float min_spl_db;         /* Estimated SPL at volume 0% (default 45 dB SPL) */
    float max_spl_db;         /* Estimated SPL at volume 100% (default 85 dB SPL) */
    float max_bass_boost_db;  /* Cap on bass shelf boost (default 12 dB) */
    float max_treble_boost_db;/* Cap on treble shelf boost (default 5 dB) */
} phon_loudness_cfg_t;

typedef struct {
    float          est_spl_db;
    float          bass_boost_db;
    float          treble_boost_db;
    float          headroom_preamp_db;
    phon_peq_band_t bass_band;
    phon_peq_band_t treble_band;
} phon_loudness_result_t;

typedef struct {
    uint32_t              sample_rate_hz;
    phon_loudness_cfg_t    cfg;
    float                 volume_norm;
    phon_loudness_result_t current;
    float                 sos_bass[5];
    float                 sos_treble[5];
    float                 st_bass_l[2];
    float                 st_bass_r[2];
    float                 st_treble_l[2];
    float                 st_treble_r[2];
    float                 gain_cur;
    float                 gain_target;
    float                 smooth_alpha;
} phon_loudness_t;

void phon_loudness_default_cfg(phon_loudness_cfg_t *cfg);
int  phon_loudness_init(phon_loudness_t *st,
                       uint32_t sample_rate_hz,
                       const phon_loudness_cfg_t *cfg);
int  phon_loudness_set_cfg(phon_loudness_t *st, const phon_loudness_cfg_t *cfg);
int  phon_loudness_set_volume_step(phon_loudness_t *st,
                                  uint16_t step,
                                  uint16_t max_step);
int  phon_loudness_set_volume_norm(phon_loudness_t *st, float volume_norm);
int  phon_loudness_get_state(const phon_loudness_t *st,
                            phon_loudness_result_t *out);
int  phon_loudness_export_sos(const phon_loudness_t *st,
                             float out_sos[2][5],
                             float *out_preamp_db);
bool phon_loudness_is_active(const phon_loudness_t *st);
void phon_loudness_reset(phon_loudness_t *st);
int  phon_loudness_process_f32(phon_loudness_t *st,
                              float *pcm_l,
                              float *pcm_r,
                              uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_LOUDNESS_H */
