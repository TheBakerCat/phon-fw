#ifndef S40_DSP_SPATIAL_BS2B_H
#define S40_DSP_SPATIAL_BS2B_H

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

#ifdef __cplusplus
extern "C" {
#endif

#define S40_SPATIAL_ERR_ARG (-22)

typedef enum {
    S40_BS2B_PRESET_OFF     = 0,
    S40_BS2B_PRESET_DEFAULT = 1, /* 700 Hz / 4.5 dB */
    S40_BS2B_PRESET_CMOY    = 2, /* 700 Hz / 6.0 dB */
    S40_BS2B_PRESET_JMEIER  = 3, /* 650 Hz / 9.5 dB */
    S40_BS2B_PRESET_CUSTOM  = 4
} s40_bs2b_preset_t;

typedef struct {
    bool              enabled;        /* Master bypass flag */
    s40_bs2b_preset_t preset;
    float             custom_fcut_hz; /* 300 .. 2000 Hz (used when PRESET_CUSTOM) */
    float             custom_feed_db; /* 1.0 .. 15.0 dB (used when PRESET_CUSTOM) */
    float             ms_width;       /* 0.0 (mono) .. 1.0 (unity) .. 2.0 (wide) */
    bool              clip_protect;   /* Stereo-linked peak limiter (default true) */
} s40_spatial_cfg_t;

typedef struct {
    uint32_t          sample_rate_hz;
    s40_spatial_cfg_t cfg;
    float             active_fcut_hz;
    float             active_feed_db;
    float             bs2b_b0;
    float             bs2b_a1;
    float             bs2b_k;
    float             diff_x1;
    float             diff_y1;
    float             lim_gain;
    float             lim_rel_alpha;
} s40_spatial_bs2b_t;

void s40_spatial_default_cfg(s40_spatial_cfg_t *cfg);
int  s40_spatial_init(s40_spatial_bs2b_t *st,
                      uint32_t sample_rate_hz,
                      const s40_spatial_cfg_t *cfg);
int  s40_spatial_set_cfg(s40_spatial_bs2b_t *st, const s40_spatial_cfg_t *cfg);
int  s40_spatial_set_preset(s40_spatial_bs2b_t *st, s40_bs2b_preset_t preset);
int  s40_spatial_set_width(s40_spatial_bs2b_t *st, float width);
void s40_spatial_reset(s40_spatial_bs2b_t *st);
int  s40_spatial_process_f32(s40_spatial_bs2b_t *st,
                             float *pcm_l,
                             float *pcm_r,
                             uint32_t frames);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_SPATIAL_BS2B_H */
