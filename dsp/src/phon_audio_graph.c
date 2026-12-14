/*
 * dsp/src/phon_audio_graph.c — Lock-free SPSC + Phon Audio Processing Graph
 */

#include "phon/dsp/phon_audio_graph.h"
#include "dsp_math.h"

#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define PHON_AUDIO_BARRIER() __asm__ __volatile__("" ::: "memory")
#else
#define PHON_AUDIO_BARRIER() do {} while (0)
#endif

static inline int32_t graph_f32_to_q23(float x)
{
    const float v = x * 8388608.0f;
    if (v > 8388607.0f)  { return 8388607; }
    if (v < -8388608.0f) { return -8388608; }
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

int phon_audio_spsc_init(phon_spsc_pcm_t *q)
{
    if (q == NULL) { return -1; }
    memset(q, 0, sizeof(*q));
    q->capacity_frames = PHON_AUDIO_GRAPH_RING_FRAMES;
    return 0;
}

void phon_audio_spsc_reset(phon_spsc_pcm_t *q)
{
    if (q == NULL) { return; }
    q->rd = 0u;
    q->wr = 0u;
    PHON_AUDIO_BARRIER();
}

size_t phon_audio_spsc_available(const phon_spsc_pcm_t *q)
{
    if (q == NULL || q->capacity_frames == 0u) { return 0u; }
    const uint32_t w = q->wr;
    const uint32_t r = q->rd;
    return (size_t)(w - r);
}

size_t phon_audio_spsc_free_space(const phon_spsc_pcm_t *q)
{
    if (q == NULL || q->capacity_frames == 0u) { return 0u; }
    const size_t avail = phon_audio_spsc_available(q);
    return (avail < q->capacity_frames) ? ((size_t)q->capacity_frames - avail) : 0u;
}

size_t phon_audio_spsc_push(phon_spsc_pcm_t *q, const float *stereo_lr, size_t frames)
{
    if (q == NULL || stereo_lr == NULL || frames == 0u || q->capacity_frames == 0u) {
        return 0u;
    }
    const uint32_t mask = q->capacity_frames - 1u;
    const uint32_t r = q->rd;
    PHON_AUDIO_BARRIER();
    const uint32_t w = q->wr;
    const uint32_t free_n = q->capacity_frames - (w - r);
    const size_t to_write = (frames < free_n) ? frames : (size_t)free_n;
    if (to_write == 0u) { return 0u; }

    for (size_t i = 0u; i < to_write; ++i) {
        const uint32_t slot = (w + (uint32_t)i) & mask;
        q->samples[(slot * 2u)]      = stereo_lr[(i * 2u)];
        q->samples[(slot * 2u) + 1u] = stereo_lr[(i * 2u) + 1u];
    }
    PHON_AUDIO_BARRIER();
    q->wr = w + (uint32_t)to_write;
    return to_write;
}

size_t phon_audio_spsc_pop(phon_spsc_pcm_t *q, float *out_stereo_lr, size_t max_frames)
{
    if (q == NULL || out_stereo_lr == NULL || max_frames == 0u || q->capacity_frames == 0u) {
        return 0u;
    }
    const uint32_t mask = q->capacity_frames - 1u;
    const uint32_t w = q->wr;
    PHON_AUDIO_BARRIER();
    const uint32_t r = q->rd;
    const uint32_t avail = w - r;
    const size_t to_read = (max_frames < avail) ? max_frames : (size_t)avail;
    if (to_read == 0u) { return 0u; }

    for (size_t i = 0u; i < to_read; ++i) {
        const uint32_t slot = (r + (uint32_t)i) & mask;
        out_stereo_lr[(i * 2u)]      = q->samples[(slot * 2u)];
        out_stereo_lr[(i * 2u) + 1u] = q->samples[(slot * 2u) + 1u];
    }
    PHON_AUDIO_BARRIER();
    q->rd = r + (uint32_t)to_read;
    return to_read;
}

const float *phon_audio_spsc_peek_read(const phon_spsc_pcm_t *q, size_t *out_contig_frames)
{
    if (out_contig_frames != NULL) { *out_contig_frames = 0u; }
    if (q == NULL || q->capacity_frames == 0u) { return NULL; }
    const uint32_t w = q->wr;
    PHON_AUDIO_BARRIER();
    const uint32_t r = q->rd;
    const uint32_t avail = w - r;
    if (avail == 0u) { return NULL; }
    const uint32_t mask = q->capacity_frames - 1u;
    const uint32_t idx = r & mask;
    const uint32_t to_end = q->capacity_frames - idx;
    const size_t contig = (avail < to_end) ? (size_t)avail : (size_t)to_end;
    if (out_contig_frames != NULL) { *out_contig_frames = contig; }
    return &q->samples[idx * 2u];
}

void phon_audio_spsc_consume(phon_spsc_pcm_t *q, size_t frames)
{
    if (q == NULL || frames == 0u) { return; }
    const size_t avail = phon_audio_spsc_available(q);
    if (frames > avail) { frames = avail; }
    PHON_AUDIO_BARRIER();
    q->rd += (uint32_t)frames;
}

static float graph_slew_step_for_rate(uint32_t out_rate_hz)
{
    /* 4.0 ms full-scale slew (~192 samples at 48 kHz) eliminates volume/mute clicks. */
    const float ramp_samples = (out_rate_hz >= 8000u) ? ((float)out_rate_hz * 0.004f) : 32.0f;
    return 1.0f / ramp_samples;
}

int phon_audio_graph_init(phon_audio_graph_t *g, uint32_t in_rate_hz, uint32_t out_rate_hz)
{
    if (g == NULL) { return -1; }
    memset(g, 0, sizeof(*g));
    if (phon_audio_spsc_init(&g->in_ring) != 0) { return -1; }
    if (phon_src_init(&g->src, in_rate_hz, out_rate_hz, 2u) != 0) { return -1; }
    phon_limiter_cfg_t lcfg;
    phon_limiter_default_cfg(&lcfg);
    lcfg.enabled = true;
    lcfg.ceiling_db = -0.1f;
    lcfg.lookahead_samples = 16u;
    (void)phon_limiter_init(&g->limiter, out_rate_hz, &lcfg);
    g->in_rate_hz          = in_rate_hz;
    g->out_rate_hz         = out_rate_hz;
    g->master_gain         = 1.0f;
    g->cur_gain            = 1.0f;
    g->gain_slew_step      = graph_slew_step_for_rate(out_rate_hz);
    g->recovery_gain       = 1.0f;
    g->servo_target_frames = PHON_AUDIO_GRAPH_RING_FRAMES / 2u;
    g->initialized         = 1u;
    return 0;
}

void phon_audio_graph_reset(phon_audio_graph_t *g)
{
    if (g == NULL) { return; }
    phon_audio_spsc_reset(&g->in_ring);
    phon_src_reset(&g->src);
    phon_limiter_reset(&g->limiter);
    g->cur_gain        = g->muted ? 0.0f : g->master_gain;
    g->recovery_gain   = 1.0f;
    g->servo_int_ppm   = 0.0f;
    g->servo_drift_ppm = 0.0f;
    g->frames_pushed   = 0u;
    g->frames_rendered = 0u;
    g->overruns        = 0u;
    g->underruns       = 0u;
}

int phon_audio_graph_set_rates(phon_audio_graph_t *g, uint32_t in_rate_hz, uint32_t out_rate_hz,
                            float drift_ppm)
{
    if (g == NULL || !g->initialized) { return -1; }
    if (phon_src_set_rates(&g->src, in_rate_hz, out_rate_hz) != 0) { return -1; }
    phon_src_set_drift_ppm(&g->src, drift_ppm);
    if (g->out_rate_hz != out_rate_hz) {
        phon_limiter_cfg_t lcfg;
        phon_limiter_default_cfg(&lcfg);
        lcfg.enabled = true;
        lcfg.ceiling_db = -0.1f;
        lcfg.lookahead_samples = 16u;
        (void)phon_limiter_init(&g->limiter, out_rate_hz, &lcfg);
        g->gain_slew_step = graph_slew_step_for_rate(out_rate_hz);
    }
    g->in_rate_hz  = in_rate_hz;
    g->out_rate_hz = out_rate_hz;
    return 0;
}

void phon_audio_graph_set_callbacks(phon_audio_graph_t *g, phon_audio_fx_cb_t fx_cb, void *fx_user,
                                 phon_audio_sink_cb_t sink_cb, void *sink_user)
{
    if (g == NULL) { return; }
    g->fx_cb     = fx_cb;
    g->fx_user   = fx_user;
    g->sink_cb   = sink_cb;
    g->sink_user = sink_user;
}

int phon_audio_graph_set_fx_stage(phon_audio_graph_t *g, uint8_t stage_idx,
                               phon_audio_fx_cb_t cb, void *user, bool enabled)
{
    if (g == NULL || stage_idx >= PHON_AUDIO_MAX_FX_STAGES) { return -1; }
    g->fx_stages[stage_idx].cb      = cb;
    g->fx_stages[stage_idx].user    = user;
    g->fx_stages[stage_idx].enabled = enabled && (cb != NULL);
    return 0;
}

void phon_audio_graph_set_drift_servo(phon_audio_graph_t *g, bool enabled, uint16_t target_fill_frames)
{
    if (g == NULL) { return; }
    g->servo_enabled = enabled;
    if (target_fill_frames >= 32u && target_fill_frames <= (PHON_AUDIO_GRAPH_RING_FRAMES - 32u)) {
        g->servo_target_frames = target_fill_frames;
    }
    if (!enabled) {
        g->servo_int_ppm   = 0.0f;
        g->servo_drift_ppm = 0.0f;
    }
}

void phon_audio_graph_set_bypass(phon_audio_graph_t *g, uint32_t bypass_mask)
{
    if (g == NULL) { return; }
    g->bypass_mask = bypass_mask;
}

void phon_audio_graph_set_gain(phon_audio_graph_t *g, float linear_gain, bool muted)
{
    if (g == NULL) { return; }
    g->master_gain = phon_dsp_clampf(linear_gain, 0.0f, 4.0f);
    g->muted       = muted;
    /* Before first rendered frame (fresh init/reset), snap immediately so
     * starting muted produces exact silence; mid-stream changes slew smoothly. */
    if (g->frames_rendered == 0u) {
        g->cur_gain = muted ? 0.0f : g->master_gain;
    }
}

size_t phon_audio_graph_push_pcm(phon_audio_graph_t *g, const float *stereo_lr, size_t frames)
{
    if (g == NULL || !g->initialized || stereo_lr == NULL || frames == 0u) { return 0u; }
    const size_t pushed = phon_audio_spsc_push(&g->in_ring, stereo_lr, frames);
    g->frames_pushed += (uint64_t)pushed;
    if (pushed < frames) {
        ++g->overruns;
    }
    return pushed;
}

int phon_audio_graph_tick(phon_audio_graph_t *g, float *opt_out_stereo, size_t max_out_frames)
{
    if (g == NULL || !g->initialized) { return -1; }
    const size_t avail = phon_audio_spsc_available(&g->in_ring);
    if (avail == 0u) {
        ++g->underruns;
        g->recovery_gain = 0.0f; /* Arm 4 ms clickless fade-in on next valid frame */
        return 0;
    }

    /* Optional PI clock-drift servo: track ring fill vs target and nudge SRC ppm smoothly. */
    if (g->servo_enabled && (g->bypass_mask & PHON_AUDIO_NODE_BYPASS_SRC) == 0u) {
        const float err = (float)avail - (float)g->servo_target_frames;
        g->servo_int_ppm = phon_dsp_clampf(g->servo_int_ppm + (err * 0.04f), -1200.0f, 1200.0f);
        g->servo_drift_ppm = phon_dsp_clampf((err * 2.5f) + g->servo_int_ppm, -1500.0f, 1500.0f);
        phon_src_set_drift_ppm(&g->src, g->servo_drift_ppm);
    }

    size_t out_limit = PHON_AUDIO_GRAPH_BLOCK_FRAMES;
    if (opt_out_stereo != NULL && max_out_frames > 0u && max_out_frames < out_limit) {
        out_limit = max_out_frames;
    }

    /* Compute bounded input pull proportional to SRC ratio (1:1 when SRC is bypassed) */
    const float ratio = ((g->bypass_mask & PHON_AUDIO_NODE_BYPASS_SRC) == 0u && g->out_rate_hz > 0u)
                      ? ((float)g->in_rate_hz / (float)g->out_rate_hz) : 1.0f;
    size_t want_in = (size_t)((float)out_limit * ratio);
    if (want_in < 1u) { want_in = 1u; }
    if (want_in > PHON_AUDIO_GRAPH_BLOCK_FRAMES) { want_in = PHON_AUDIO_GRAPH_BLOCK_FRAMES; }
    if (want_in > avail) { want_in = avail; }

    /* Zero-copy fast path when input ring span is contiguous; copy only across wrap boundary. */
    size_t contig = 0u;
    const float *in_ptr = phon_audio_spsc_peek_read(&g->in_ring, &contig);
    size_t got_in = 0u;
    if (in_ptr != NULL && contig >= want_in) {
        got_in = want_in;
    } else {
        got_in = phon_audio_spsc_pop(&g->in_ring, g->work_in, want_in);
        in_ptr = g->work_in;
    }
    if (got_in == 0u) {
        ++g->underruns;
        g->recovery_gain = 0.0f;
        return 0;
    }

    int out_n = 0;
    if ((g->bypass_mask & PHON_AUDIO_NODE_BYPASS_SRC) != 0u) {
        const size_t n = (got_in < out_limit) ? got_in : out_limit;
        memcpy(g->work_out, in_ptr, n * 2u * sizeof(float));
        out_n = (int)n;
    } else {
        out_n = phon_src_process_f32(&g->src, in_ptr, got_in, g->work_out, out_limit);
    }
    if (in_ptr != g->work_in) {
        phon_audio_spsc_consume(&g->in_ring, got_in);
    }
    if (out_n <= 0) { return 0; }

    const size_t n_out = (size_t)out_n;
    const float target_gain = g->muted ? 0.0f : g->master_gain;
    const float step = (g->gain_slew_step > 0.0f) ? g->gain_slew_step : 0.0052f;
    if (g->frames_rendered == 0u && g->muted) {
        g->cur_gain = 0.0f;
    }
    const bool need_gain = g->muted ||
                           phon_dsp_fabsf(g->cur_gain - 1.0f) > 1.0e-5f ||
                           phon_dsp_fabsf(target_gain - 1.0f) > 1.0e-5f ||
                           g->recovery_gain < 0.9999f;
    if (need_gain) {
        for (size_t i = 0u; i < n_out; ++i) {
            const float diff = target_gain - g->cur_gain;
            if (diff > step)       { g->cur_gain += step; }
            else if (diff < -step) { g->cur_gain -= step; }
            else                   { g->cur_gain  = target_gain; }
            if (g->recovery_gain < 1.0f) {
                g->recovery_gain += step;
                if (g->recovery_gain > 1.0f) { g->recovery_gain = 1.0f; }
            }
            const float g_tot = g->cur_gain * g->recovery_gain;
            g->work_out[(i * 2u)]      *= g_tot;
            g->work_out[(i * 2u) + 1u] *= g_tot;
        }
    }

    if ((g->bypass_mask & PHON_AUDIO_NODE_BYPASS_FX) == 0u) {
        if (g->fx_cb != NULL) {
            g->fx_cb(g->fx_user, g->work_out, n_out, g->out_rate_hz);
        }
        for (uint8_t s = 0u; s < PHON_AUDIO_MAX_FX_STAGES; ++s) {
            if (g->fx_stages[s].enabled && g->fx_stages[s].cb != NULL) {
                g->fx_stages[s].cb(g->fx_stages[s].user, g->work_out, n_out, g->out_rate_hz);
            }
        }
    }

    if ((g->bypass_mask & PHON_AUDIO_NODE_BYPASS_LIMITER) == 0u) {
        for (size_t i = 0u; i < n_out * 2u; ++i) {
            g->q23_tmp[i] = graph_f32_to_q23(g->work_out[i]);
        }
        (void)phon_limiter_process_q23(&g->limiter, g->q23_tmp, g->q23_tmp, (uint32_t)n_out, 2u, 23u);
        const float inv_q23 = 1.0f / 8388608.0f;
        for (size_t i = 0u; i < n_out * 2u; ++i) {
            g->work_out[i] = (float)g->q23_tmp[i] * inv_q23;
        }
    }

    if (opt_out_stereo != NULL && max_out_frames >= n_out) {
        memcpy(opt_out_stereo, g->work_out, n_out * 2u * sizeof(float));
    }
    if (g->sink_cb != NULL) {
        g->sink_cb(g->sink_user, g->work_out, n_out, g->out_rate_hz);
    }
    g->frames_rendered += (uint64_t)n_out;
    return out_n;
}

uint32_t phon_audio_graph_latency_us(const phon_audio_graph_t *g)
{
    if (g == NULL || !g->initialized || g->in_rate_hz == 0u || g->out_rate_hz == 0u) {
        return 0u;
    }
    const size_t ring_frames = phon_audio_spsc_available(&g->in_ring);
    const float ring_us = ((float)ring_frames * 1000000.0f) / (float)g->in_rate_hz;
    const float src_us = ((g->bypass_mask & PHON_AUDIO_NODE_BYPASS_SRC) == 0u)
                       ? ((0.5f * (float)PHON_SRC_TAPS * 1000000.0f) / (float)g->in_rate_hz)
                       : 0.0f;
    const float lim_us = ((g->bypass_mask & PHON_AUDIO_NODE_BYPASS_LIMITER) == 0u &&
                          g->limiter.cfg.lookahead_samples > 0u)
                       ? (((float)g->limiter.cfg.lookahead_samples * 1000000.0f) / (float)g->out_rate_hz)
                       : 0.0f;
    return (uint32_t)(ring_us + src_us + lim_us);
}
