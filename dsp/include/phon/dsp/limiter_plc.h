#ifndef PHON_DSP_LIMITER_PLC_H
#define PHON_DSP_LIMITER_PLC_H

/*
 * R2 Open Modular C11 Brickwall Lookahead Limiter & Audio PLC
 *
 * Pure freestanding C11 (zero <math.h>, zero HAL macros, zero heap, zero static .bss,
 * stack < 384 B on pi32v2). Portable replacement foundation for closed-source
 * lib_limiter.a, lib_advaudio_plc.a, and lib_esco_audio_plc.a:
 *
 *   1. phon_limiter_t: Stereo-linked brickwall lookahead limiter (0..32 samples lookahead,
 *      default -0.3 dBFS ceiling, smooth attack/release, exact zero-overshoot ceiling).
 *   2. phon_plc_t: Pitch-synchronous audio packet loss concealment for A2DP/LC3 stereo
 *      (44.1/48 kHz) and eSCO/mSBC/CVSD mono (8/16 kHz) with progressive energy decay
 *      and click-free raised-cosine OLA recovery crossfade.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_R2_ERR_ARG          (-22)
#define PHON_LIM_MAX_LOOKAHEAD   32u
#define PHON_PLC_HIST_LEN        384u
#define PHON_PLC_XFADE_MAX       32u

/* =========================================================================
 * 1. Brickwall Lookahead Limiter
 * ========================================================================= */

typedef struct {
    bool    enabled;           /* Bit-exact passthrough when false */
    bool    soft_clip;         /* Smooth linked soft-knee near ceiling (default true) */
    float   ceiling_db;        /* -60.0 .. 0.0 dBFS (default -0.3 dBFS) */
    float   release_ms;        /* 1.0 .. 1500.0 ms (default 50.0 ms) */
    float   input_gain_db;     /* -50.0 .. +20.0 dB (default 0.0 dB) */
    float   output_gain_db;    /* -50.0 .. +20.0 dB (default 0.0 dB) */
    uint8_t lookahead_samples; /* 0 (zero-latency) .. 32 (default 16) */
} phon_limiter_cfg_t;

typedef struct {
    uint32_t          sample_rate_hz;
    phon_limiter_cfg_t cfg;
    float             ceiling_lin;
    float             in_gain_lin;
    float             out_gain_lin;
    float             atk_alpha;
    float             rel_alpha;
    float             gain_cur;
    float             win_peak;
    uint8_t           wr_pos;
    float             delay_l[PHON_LIM_MAX_LOOKAHEAD];
    float             delay_r[PHON_LIM_MAX_LOOKAHEAD];
    float             peak_ring[PHON_LIM_MAX_LOOKAHEAD];
} phon_limiter_t;

void  phon_limiter_default_cfg(phon_limiter_cfg_t *cfg);
int   phon_limiter_init(phon_limiter_t *st,
                       uint32_t sample_rate_hz,
                       const phon_limiter_cfg_t *cfg);
int   phon_limiter_set_cfg(phon_limiter_t *st, const phon_limiter_cfg_t *cfg);
void  phon_limiter_reset(phon_limiter_t *st);
float phon_limiter_get_gain_reduction_db(const phon_limiter_t *st);

int   phon_limiter_process_f32(phon_limiter_t *st,
                              float *pcm_l,
                              float *pcm_r,
                              uint32_t frames);
int   phon_limiter_process_i16(phon_limiter_t *st,
                              int16_t *pcm_interleaved,
                              uint32_t frames,
                              uint8_t channels);
int   phon_limiter_process_i16_io(phon_limiter_t *st,
                                 const int16_t *in_interleaved,
                                 int16_t *out_interleaved,
                                 uint32_t frames,
                                 uint8_t channels);
int   phon_limiter_process_q23(phon_limiter_t *st,
                              const int32_t *in_interleaved,
                              int32_t *out_interleaved,
                              uint32_t frames,
                              uint8_t channels,
                              uint8_t qval);
int   phon_limiter_process_mixed(phon_limiter_t *st,
                                const void *in_interleaved,
                                void *out_interleaved,
                                uint32_t frames,
                                uint8_t channels,
                                bool in_is_32bit,
                                bool out_is_32bit,
                                uint8_t qval);

/* =========================================================================
 * 2. Audio Packet Loss Concealment (A2DP / LC3 Stereo & eSCO Mono)
 * ========================================================================= */

typedef struct {
    uint8_t  channels;       /* 1 (eSCO mono) or 2 (A2DP/LC3 stereo) */
    float    decay_ms;       /* Exponential fade time constant (10..250 ms, default 45 ms) */
    uint16_t max_conceal_ms; /* Hard mute limit during long dropout (20..500 ms, default 120 ms) */
} phon_plc_cfg_t;

typedef struct {
    uint32_t      sample_rate_hz;
    phon_plc_cfg_t cfg;
    float         decay_per_sample;
    uint32_t      max_conceal_samples;
    uint32_t      lost_samples;
    uint16_t      hist_filled;
    uint16_t      pitch_period;
    uint16_t      read_offset;
    uint8_t       xfade_len;
    uint8_t       xfade_pos;
    bool          in_loss;
    float         atten;
    float         hist[2][PHON_PLC_HIST_LEN];
    float         tail_l[PHON_PLC_XFADE_MAX];
    float         tail_r[PHON_PLC_XFADE_MAX];
} phon_plc_t;

void phon_plc_default_cfg(phon_plc_cfg_t *cfg, uint8_t channels);
int  phon_plc_init(phon_plc_t *st,
                  uint32_t sample_rate_hz,
                  const phon_plc_cfg_t *cfg);
void phon_plc_reset(phon_plc_t *st);

/* Feed a received good packet (performs click-free OLA crossfade if recovering from loss) */
int  phon_plc_good_frame_f32(phon_plc_t *st,
                            float *pcm_l,
                            float *pcm_r,
                            uint32_t frames);

/* Synthesize a concealed packet for a dropped frame */
int  phon_plc_conceal_frame_f32(phon_plc_t *st,
                               float *out_l,
                               float *out_r,
                               uint32_t frames);

/* Interleaved int16 / 32-bit Q23 convenience wrappers (eSCO / A2DP / LC3) */
int  phon_plc_good_frame_i16(phon_plc_t *st,
                            int16_t *pcm_interleaved,
                            uint32_t frames);
int  phon_plc_good_frame_i16_io(phon_plc_t *st,
                               const int16_t *in_interleaved,
                               int16_t *out_interleaved,
                               uint32_t frames);
int  phon_plc_conceal_frame_i16(phon_plc_t *st,
                               int16_t *out_interleaved,
                               uint32_t frames);
int  phon_plc_good_frame_q23(phon_plc_t *st,
                            const int32_t *in_interleaved,
                            int32_t *out_interleaved,
                            uint32_t frames,
                            uint8_t qval);
int  phon_plc_conceal_frame_q23(phon_plc_t *st,
                               int32_t *out_interleaved,
                               uint32_t frames,
                               uint8_t qval);

bool     phon_plc_is_in_loss(const phon_plc_t *st);
uint16_t phon_plc_get_pitch_period(const phon_plc_t *st);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_LIMITER_PLC_H */
