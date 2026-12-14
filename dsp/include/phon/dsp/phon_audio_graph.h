#ifndef PHON_DSP_PHON_AUDIO_GRAPH_H
#define PHON_DSP_PHON_AUDIO_GRAPH_H

/*
 * Opt-In Phon Audio Graph Scaffolding (Source Ring -> SRC -> FX -> Limiter -> Sink)
 *
 * Designed as a clean replacement candidate for closed jlstream plumbing
 * behind PHON_OPEN_AUDIO_GRAPH=OFF (leaving live jlstream path untouched).
 * Zero <stdatomic.h> (pi32v2 XIP safe), zero heap in process loop, zero soft-double.
 */

#include "phon/dsp/limiter_plc.h"
#include "phon/dsp/src_polyphase.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_AUDIO_GRAPH_RING_FRAMES  512u /* power of 2 for wrap masking */
#define PHON_AUDIO_GRAPH_BLOCK_FRAMES 128u
#define PHON_AUDIO_MAX_FX_STAGES      4u   /* Ordered typed FX stages (PEQ, Loudness, Spatial, Convolver) */

enum {
    PHON_AUDIO_NODE_BYPASS_SRC     = (1u << 0),
    PHON_AUDIO_NODE_BYPASS_FX      = (1u << 1),
    PHON_AUDIO_NODE_BYPASS_LIMITER = (1u << 2)
};

typedef void (*phon_audio_fx_cb_t)(void *user, float *stereo_lr, size_t frames, uint32_t out_rate_hz);
typedef void (*phon_audio_sink_cb_t)(void *user, const float *stereo_lr, size_t frames, uint32_t out_rate_hz);

typedef struct {
    phon_audio_fx_cb_t cb;
    void           *user;
    bool            enabled;
} phon_audio_fx_stage_t;

typedef struct {
    volatile uint32_t wr;
    volatile uint32_t rd;
    uint32_t capacity_frames;
    float    samples[PHON_AUDIO_GRAPH_RING_FRAMES * 2u];
} phon_spsc_pcm_t;

typedef struct {
    phon_spsc_pcm_t      in_ring;
    phon_src_polyphase_t src;
    phon_limiter_t       limiter;
    float               work_in[PHON_AUDIO_GRAPH_BLOCK_FRAMES * 2u];
    float               work_out[PHON_AUDIO_GRAPH_BLOCK_FRAMES * 2u];
    int32_t             q23_tmp[PHON_AUDIO_GRAPH_BLOCK_FRAMES * 2u];
    uint32_t            in_rate_hz;
    uint32_t            out_rate_hz;
    uint32_t            bypass_mask;
    float               master_gain;
    float               cur_gain;        /* Clickless 4 ms slewed gain (eliminates volume/mute pops) */
    float               gain_slew_step;  /* Max linear delta per sample */
    float               recovery_gain;   /* Clickless 4 ms fade-in after underrun */
    bool                muted;
    bool                servo_enabled;
    uint16_t            servo_target_frames;
    float               servo_int_ppm;
    float               servo_drift_ppm;
    phon_audio_fx_cb_t     fx_cb;
    void               *fx_user;
    phon_audio_fx_stage_t  fx_stages[PHON_AUDIO_MAX_FX_STAGES];
    phon_audio_sink_cb_t   sink_cb;
    void               *sink_user;
    uint64_t            frames_pushed;
    uint64_t            frames_rendered;
    uint32_t            overruns;
    uint32_t            underruns;
    uint8_t             initialized;
} phon_audio_graph_t;

int  phon_audio_spsc_init(phon_spsc_pcm_t *q);
void phon_audio_spsc_reset(phon_spsc_pcm_t *q);
size_t phon_audio_spsc_available(const phon_spsc_pcm_t *q);
size_t phon_audio_spsc_free_space(const phon_spsc_pcm_t *q);
size_t phon_audio_spsc_push(phon_spsc_pcm_t *q, const float *stereo_lr, size_t frames);
size_t phon_audio_spsc_pop(phon_spsc_pcm_t *q, float *out_stereo_lr, size_t max_frames);
/* Zero-copy contiguous read span (handles ring wrap without copying when unsplit). */
const float *phon_audio_spsc_peek_read(const phon_spsc_pcm_t *q, size_t *out_contig_frames);
void phon_audio_spsc_consume(phon_spsc_pcm_t *q, size_t frames);

int  phon_audio_graph_init(phon_audio_graph_t *g, uint32_t in_rate_hz, uint32_t out_rate_hz);
void phon_audio_graph_reset(phon_audio_graph_t *g);
int  phon_audio_graph_set_rates(phon_audio_graph_t *g, uint32_t in_rate_hz, uint32_t out_rate_hz,
                             float drift_ppm);
void phon_audio_graph_set_callbacks(phon_audio_graph_t *g, phon_audio_fx_cb_t fx_cb, void *fx_user,
                                 phon_audio_sink_cb_t sink_cb, void *sink_user);
int  phon_audio_graph_set_fx_stage(phon_audio_graph_t *g, uint8_t stage_idx,
                                phon_audio_fx_cb_t cb, void *user, bool enabled);
void phon_audio_graph_set_drift_servo(phon_audio_graph_t *g, bool enabled, uint16_t target_fill_frames);
void phon_audio_graph_set_bypass(phon_audio_graph_t *g, uint32_t bypass_mask);
void phon_audio_graph_set_gain(phon_audio_graph_t *g, float linear_gain, bool muted);

size_t phon_audio_graph_push_pcm(phon_audio_graph_t *g, const float *stereo_lr, size_t frames);
int    phon_audio_graph_tick(phon_audio_graph_t *g, float *opt_out_stereo, size_t max_out_frames);
uint32_t phon_audio_graph_latency_us(const phon_audio_graph_t *g);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_PHON_AUDIO_GRAPH_H */
