#ifndef PHON_DSP_SPATIAL_BS2B_H
#define PHON_DSP_SPATIAL_BS2B_H

/*
 * BS2B Crossfeed (Default / CMoy / JMeier / Custom) + M/S Stereo Widener
 *
 * Pure C11, zero hardware dependencies, zero libm.
 * Designed for 48 kHz (supports 8..192 kHz) stereo float32 processing with
 * bit-exact mono preservation in BS2B and stereo-linked clipping protection
 * on the Mid/Side stereo widener.
 */

#include <stdbool.h>
#include <stdint.h>

#include "phon/proto/gatt_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_SPATIAL_ERR_ARG (-22)

typedef struct {
    bool              enabled;        /* Master bypass flag */
    phon_bs2b_preset_t preset;
    float             custom_fcut_hz; /* 300 .. 2000 Hz (used when PRESET_CUSTOM) */
    float             custom_feed_db; /* 1.0 .. 15.0 dB (used when PRESET_CUSTOM) */
    float             ms_width;       /* 0.0 (mono) .. 1.0 (unity) .. 2.0 (wide) */
    bool              clip_protect;   /* Stereo-linked peak limiter (default true) */
} phon_spatial_cfg_t;

typedef struct {
    uint32_t          sample_rate_hz;
    phon_spatial_cfg_t cfg;
    float             active_fcut_hz;
    float             active_feed_db;
    float             bs2b_b0;
    float             bs2b_a1;
    float             bs2b_k;
    float             diff_x1;
    float             diff_y1;
    float             lim_gain;
    float             lim_rel_alpha;
} phon_spatial_bs2b_t;

void phon_spatial_default_cfg(phon_spatial_cfg_t *cfg);
int  phon_spatial_init(phon_spatial_bs2b_t *st,
                      uint32_t sample_rate_hz,
                      const phon_spatial_cfg_t *cfg);
int  phon_spatial_set_cfg(phon_spatial_bs2b_t *st, const phon_spatial_cfg_t *cfg);
int  phon_spatial_set_preset(phon_spatial_bs2b_t *st, phon_bs2b_preset_t preset);
int  phon_spatial_set_width(phon_spatial_bs2b_t *st, float width);
void phon_spatial_reset(phon_spatial_bs2b_t *st);
int  phon_spatial_process_f32(phon_spatial_bs2b_t *st,
                             float *pcm_l,
                             float *pcm_r,
                             uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_SPATIAL_BS2B_H */
