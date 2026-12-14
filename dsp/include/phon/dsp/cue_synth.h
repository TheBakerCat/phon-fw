#ifndef PHON_DSP_CUE_SYNTH_H
#define PHON_DSP_CUE_SYNTH_H

/*
 * 16-Event Zero-DC Polyphonic Musical Audio Cue Synthesizer
 *
 * Signal invariants guaranteed across all 16 cues and valid sample rates:
 *   - Smooth raised-cosine attack (>= 8 ms) and release (>= 15 ms)
 *   - Exact 0 first sample (L=0, R=0) and exact 0 final sample (L=0, R=0)
 *   - Residual DC offset strictly < 2 LSB (envelope-weighted zero-DC projection)
 *   - Default -12 dBFS peak at vol_pct = 60; hard ceiling <= -6 dBFS at vol_pct = 100
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_CUE_COUNT                   16u
#define PHON_CUE_DEFAULT_SR_HZ           48000u
#ifndef PHON_CUE_DEFAULT_VOL_PCT
#define PHON_CUE_DEFAULT_VOL_PCT        60u
#endif
#define PHON_CUE_ALL_ENABLED_MASK        0x0000FFFFu
#define PHON_CUE_MAX_DURATION_MS         560u
#define PHON_CUE_MAX_FRAMES_48K          26880u
#define PHON_CUE_MAX_VOICES              4u
#define PHON_CUE_STREAM_CHUNK_FRAMES     256u

typedef enum {
    PHON_CUE_NONE             = 0,
    PHON_CUE_POWER_ON         = 1,  /* Ascending C5-E5-G5-D6 warm bell chord */
    PHON_CUE_POWER_OFF        = 2,  /* Descending D6-G5-E5-C5 warm fade */
    PHON_CUE_BT_PAIRING       = 3,  /* Soft dual sonar A5-E5 */
    PHON_CUE_BT_CONNECTED     = 4,  /* Crisp F5->C6 fifth */
    PHON_CUE_BT_DISCONNECTED  = 5,  /* Soft C6->G5 */
    PHON_CUE_ANC_ON           = 6,  /* Velvet G4->D4 */
    PHON_CUE_ANC_TRANSPARENCY = 7,  /* Airy E5->B5 shimmer */
    PHON_CUE_ANC_ADAPTIVE     = 8,  /* D5->A5 */
    PHON_CUE_ANC_OFF          = 9,  /* Neutral E4 marimba tap */
    PHON_CUE_MODE_LDAC        = 10, /* Hi-Res C6-E6-G6 sparkle */
    PHON_CUE_MODE_LE_AUDIO    = 11, /* A5->E6 */
    PHON_CUE_MODE_AURACAST    = 12, /* G5-C6-D6 beacon */
    PHON_CUE_VOLUME_LIMIT     = 13, /* Soft G6 tick */
    PHON_CUE_GESTURE_TICK     = 14, /* < 40 ms crisp tactile click */
    PHON_CUE_LOW_BATTERY      = 15, /* Gentle E4-C4 double chime */
    PHON_CUE_DFU_OR_OTA       = 16  /* D5-F#5-A5 service triad */
} phon_cue_id_t;

typedef struct {
    size_t start_f;
    size_t end_f;
    size_t atk_f;
    size_t rel_f;
    float  inv_atk;
    float  inv_rel;
    float  s_cur;
    float  c_cur;
    float  s_step;
    float  c_step;
    float  decay_cur;
    float  decay_step;
    float  harm_cur;
    float  harm_step;
    float  pan_l;
    float  pan_r;
} phon_cue_osc_state_t;

typedef struct {
    uint8_t             cue_id;
    bool                muted;
    size_t              frame_idx;
    size_t              total_frames;
    size_t              m_atk;
    size_t              m_rel;
    float               m_inv_atk;
    float               m_inv_rel;
    float               harm2;
    float               harm3;
    float               dc_kl;
    float               dc_kr;
    float               scale;
    phon_cue_osc_state_t osc[PHON_CUE_MAX_VOICES];
} phon_cue_stream_t;

const char *phon_cue_synth_name(phon_cue_id_t id);
uint16_t    phon_cue_synth_duration_ms(phon_cue_id_t id);
size_t      phon_cue_synth_frame_count(phon_cue_id_t id, uint32_t sr_hz);

/*
 * Initializes a streaming zero-DC cue synthesis session (zero static RAM).
 * Computes exact DC-offset and peak normalization analytically, then emits
 * continuous-phase chunks via phon_cue_synth_stream().
 */
int phon_cue_synth_stream_init(phon_cue_stream_t *stream,
                              phon_cue_id_t id,
                              uint32_t sr_hz,
                              uint8_t vol_pct);

/*
 * Emits up to max_frames interleaved 16-bit stereo PCM frames into
 * out_stereo_lr with continuous oscillator phase across chunk boundaries.
 */
int phon_cue_synth_stream(phon_cue_stream_t *stream,
                         int16_t *out_stereo_lr,
                         size_t max_frames,
                         size_t *out_frames,
                         bool *out_done);

/*
 * Renders interleaved 16-bit stereo PCM (L, R, L, R, ...) into out_stereo_lr
 * (capacity >= 2 * max_frames int16_t elements) and writes rendered frame count
 * to *out_frames. Returns 0 on success or negative error code on invalid args.
 */
int phon_cue_synth_render(phon_cue_id_t id,
                         uint32_t sr_hz,
                         uint8_t vol_pct,
                         int16_t *out_stereo_lr,
                         size_t max_frames,
                         size_t *out_frames);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_CUE_SYNTH_H */
