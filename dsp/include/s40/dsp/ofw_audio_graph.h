#ifndef S40_DSP_OFW_AUDIO_GRAPH_H
#define S40_DSP_OFW_AUDIO_GRAPH_H

/*
 * Opt-In OpenFW Audio Graph Scaffolding (Source Ring -> SRC -> FX -> Limiter -> Sink)
 *
 * Designed as a clean replacement candidate for closed jlstream plumbing
 * behind S40_OPEN_AUDIO_GRAPH=OFF (leaving live jlstream path untouched).
 * Zero <stdatomic.h> (pi32v2 XIP safe), zero heap in process loop, zero soft-double.
 */

#include "s40/dsp/limiter_plc.h"
#include "s40/dsp/src_polyphase.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_OFW_GRAPH_RING_FRAMES  512u /* power of 2 for wrap masking */
#define S40_OFW_GRAPH_BLOCK_FRAMES 128u
#define S40_OFW_MAX_FX_STAGES      4u   /* Ordered typed FX stages (PEQ, Loudness, Spatial, Convolver) */

enum {
    S40_OFW_NODE_BYPASS_SRC     = (1u << 0),
    S40_OFW_NODE_BYPASS_FX      = (1u << 1),
    S40_OFW_NODE_BYPASS_LIMITER = (1u << 2)
};

typedef void (*s40_ofw_fx_cb_t)(void *user, float *stereo_lr, size_t frames, uint32_t out_rate_hz);
typedef void (*s40_ofw_sink_cb_t)(void *user, const float *stereo_lr, size_t frames, uint32_t out_rate_hz);

typedef struct {
    s40_ofw_fx_cb_t cb;
    void           *user;
    bool            enabled;
} s40_ofw_fx_stage_t;

typedef struct {
    volatile uint32_t wr;
    volatile uint32_t rd;
    uint32_t capacity_frames;
    float    samples[S40_OFW_GRAPH_RING_FRAMES * 2u];
} s40_spsc_pcm_t;

typedef struct {
    s40_spsc_pcm_t      in_ring;
    s40_src_polyphase_t src;
    s40_limiter_t       limiter;
    float               work_in[S40_OFW_GRAPH_BLOCK_FRAMES * 2u];
    float               work_out[S40_OFW_GRAPH_BLOCK_FRAMES * 2u];
    int32_t             q23_tmp[S40_OFW_GRAPH_BLOCK_FRAMES * 2u];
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
    s40_ofw_fx_cb_t     fx_cb;
    void               *fx_user;
    s40_ofw_fx_stage_t  fx_stages[S40_OFW_MAX_FX_STAGES];
    s40_ofw_sink_cb_t   sink_cb;
    void               *sink_user;
    uint64_t            frames_pushed;
    uint64_t            frames_rendered;
    uint32_t            overruns;
    uint32_t            underruns;
    uint8_t             initialized;
} s40_ofw_graph_t;

int  s40_ofw_spsc_init(s40_spsc_pcm_t *q);
void s40_ofw_spsc_reset(s40_spsc_pcm_t *q);
size_t s40_ofw_spsc_available(const s40_spsc_pcm_t *q);
size_t s40_ofw_spsc_free_space(const s40_spsc_pcm_t *q);
size_t s40_ofw_spsc_push(s40_spsc_pcm_t *q, const float *stereo_lr, size_t frames);
size_t s40_ofw_spsc_pop(s40_spsc_pcm_t *q, float *out_stereo_lr, size_t max_frames);
/* Zero-copy contiguous read span (handles ring wrap without copying when unsplit). */
const float *s40_ofw_spsc_peek_read(const s40_spsc_pcm_t *q, size_t *out_contig_frames);
void s40_ofw_spsc_consume(s40_spsc_pcm_t *q, size_t frames);

int  s40_ofw_graph_init(s40_ofw_graph_t *g, uint32_t in_rate_hz, uint32_t out_rate_hz);
void s40_ofw_graph_reset(s40_ofw_graph_t *g);
int  s40_ofw_graph_set_rates(s40_ofw_graph_t *g, uint32_t in_rate_hz, uint32_t out_rate_hz,
                             float drift_ppm);
void s40_ofw_graph_set_callbacks(s40_ofw_graph_t *g, s40_ofw_fx_cb_t fx_cb, void *fx_user,
                                 s40_ofw_sink_cb_t sink_cb, void *sink_user);
int  s40_ofw_graph_set_fx_stage(s40_ofw_graph_t *g, uint8_t stage_idx,
                                s40_ofw_fx_cb_t cb, void *user, bool enabled);
void s40_ofw_graph_set_drift_servo(s40_ofw_graph_t *g, bool enabled, uint16_t target_fill_frames);
void s40_ofw_graph_set_bypass(s40_ofw_graph_t *g, uint32_t bypass_mask);
void s40_ofw_graph_set_gain(s40_ofw_graph_t *g, float linear_gain, bool muted);

size_t s40_ofw_graph_push_pcm(s40_ofw_graph_t *g, const float *stereo_lr, size_t frames);
int    s40_ofw_graph_tick(s40_ofw_graph_t *g, float *opt_out_stereo, size_t max_out_frames);
uint32_t s40_ofw_graph_latency_us(const s40_ofw_graph_t *g);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_OFW_AUDIO_GRAPH_H */
