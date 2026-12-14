#ifndef PHON_DSP_PSYCHO_FX_H
#define PHON_DSP_PSYCHO_FX_H

/*
 * Psychoacoustic Coloration Modules (48 kHz Optimized, Zero Heavy Oversampling)
 *
 * Pure C11, zero hardware dependencies, zero libm:
 *   1. Warm Tube (phon_tube_warmth_t): Soft asymmetric even-harmonic saturation
 *      with 10 Hz DC blocker, gentle 14 kHz anti-harshness rolloff, and wet/dry blend.
 *   2. Psycho-Bass (phon_psycho_bass_t): Missing-fundamental sub-bass harmonic
 *      synthesizer (25..cutoff_hz extraction -> smooth rectifier -> band-limited
 *      2nd/3rd harmonics -> blend + soft ceiling).
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_PSYCHO_FX_ERR_ARG (-22)

/* --- Warm Tube --- */
typedef struct {
    bool  enabled; /* Master bypass flag */
    float drive;   /* 0.0 .. 1.0 saturation drive (default 0.45) */
    float warmth;  /* 0.0 .. 1.0 even-harmonic asymmetry (default 0.60) */
    float blend;   /* 0.0 .. 1.0 wet/dry mix (default 0.50) */
} phon_tube_cfg_t;

typedef struct {
    uint32_t       sample_rate_hz;
    phon_tube_cfg_t cfg;
    float          k_drive;
    float          c2_asym;
    float          inv_norm;
    float          dc_r;
    float          lp_alpha;
    float          dc_x1_l;
    float          dc_y1_l;
    float          dc_x1_r;
    float          dc_y1_r;
    float          lp_y1_l;
    float          lp_y1_r;
} phon_tube_warmth_t;

void phon_tube_default_cfg(phon_tube_cfg_t *cfg);
int  phon_tube_init(phon_tube_warmth_t *st,
                   uint32_t sample_rate_hz,
                   const phon_tube_cfg_t *cfg);
int  phon_tube_set_cfg(phon_tube_warmth_t *st, const phon_tube_cfg_t *cfg);
void phon_tube_reset(phon_tube_warmth_t *st);
int  phon_tube_process_f32(phon_tube_warmth_t *st,
                          float *pcm_l,
                          float *pcm_r,
                          uint32_t frames);

/* --- Psycho-Bass --- */
typedef struct {
    bool  enabled;   /* Master bypass flag */
    float cutoff_hz; /* 45.0 .. 140.0 Hz sub-bass split (default 85.0 Hz) */
    float blend;     /* 0.0 .. 1.0 harmonic mix level (default 0.35) */
    float drive;     /* 0.5 .. 2.0 harmonic strength scalar (default 1.0) */
} phon_psycho_bass_cfg_t;

typedef struct {
    uint32_t              sample_rate_hz;
    phon_psycho_bass_cfg_t cfg;
    float                 sos_sub_hp[5];
    float                 sos_sub_lp[5];
    float                 sos_harm_hp[5];
    float                 sos_harm_lp[5];
    float                 env_atk_alpha;
    float                 env_rel_alpha;
    float                 st_sub_hp_l[2];
    float                 st_sub_hp_r[2];
    float                 st_sub_lp_l[2];
    float                 st_sub_lp_r[2];
    float                 st_sub_lp2_l[2];
    float                 st_sub_lp2_r[2];
    float                 st_harm_hp_l[2];
    float                 st_harm_hp_r[2];
    float                 st_harm_lp_l[2];
    float                 st_harm_lp_r[2];
    float                 env_l;
    float                 env_r;
} phon_psycho_bass_t;

void phon_psycho_bass_default_cfg(phon_psycho_bass_cfg_t *cfg);
int  phon_psycho_bass_init(phon_psycho_bass_t *st,
                          uint32_t sample_rate_hz,
                          const phon_psycho_bass_cfg_t *cfg);
int  phon_psycho_bass_set_cfg(phon_psycho_bass_t *st,
                             const phon_psycho_bass_cfg_t *cfg);
void phon_psycho_bass_reset(phon_psycho_bass_t *st);
int  phon_psycho_bass_process_f32(phon_psycho_bass_t *st,
                                 float *pcm_l,
                                 float *pcm_r,
                                 uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_PSYCHO_FX_H */
