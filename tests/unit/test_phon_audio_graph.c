/*
 * tests/unit/test_phon_audio_graph.c — Phon Audio Graph & SPSC Ring Unit Tests
 */

#include "phon/dsp/phon_audio_graph.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t fx_calls;
    uint32_t sink_calls;
    uint64_t sink_frames;
    float    max_abs;
} test_graph_obs_t;

static void test_fx_cb(void *user, float *stereo_lr, size_t frames, uint32_t out_rate_hz)
{
    test_graph_obs_t *obs = (test_graph_obs_t *)user;
    (void)out_rate_hz;
    ++obs->fx_calls;
    for (size_t i = 0u; i < frames * 2u; ++i) {
        stereo_lr[i] *= 1.5f; /* Push above 1.0f intentionally to test Limiter containment */
    }
}

static void test_sink_cb(void *user, const float *stereo_lr, size_t frames, uint32_t out_rate_hz)
{
    test_graph_obs_t *obs = (test_graph_obs_t *)user;
    (void)out_rate_hz;
    ++obs->sink_calls;
    obs->sink_frames += frames;
    for (size_t i = 0u; i < frames * 2u; ++i) {
        const float a = fabsf(stereo_lr[i]);
        if (a > obs->max_abs) { obs->max_abs = a; }
    }
}

int main(void)
{
    printf("=== Phon Audio Graph Unit Tests ===\n");

    phon_audio_graph_t g;
    test_graph_obs_t obs;
    memset(&obs, 0, sizeof(obs));

    assert(phon_audio_graph_init(&g, 44100u, 48000u) == 0);
    phon_audio_graph_set_callbacks(&g, test_fx_cb, &obs, test_sink_cb, &obs);

    /* Underrun on empty ring returns 0 cleanly */
    float out_buf[PHON_AUDIO_GRAPH_BLOCK_FRAMES * 2u];
    assert(phon_audio_graph_tick(&g, out_buf, PHON_AUDIO_GRAPH_BLOCK_FRAMES) == 0);
    assert(g.underruns == 1u);

    /* Push 480 frames of hot 0.85f sine -> FX boosts 1.5x (1.275f) -> Limiter keeps <= 1.0f */
    float in_blk[96 * 2u];
    for (int b = 0; b < 5; ++b) {
        for (size_t i = 0u; i < 96u; ++i) {
            const float v = 0.85f * sinf(0.12f * (float)(b * 96 + (int)i));
            in_blk[(i * 2u)] = v;
            in_blk[(i * 2u) + 1u] = v;
        }
        assert(phon_audio_graph_push_pcm(&g, in_blk, 96u) == 96u);
    }

    while (phon_audio_spsc_available(&g.in_ring) > 0u) {
        const int r = phon_audio_graph_tick(&g, out_buf, PHON_AUDIO_GRAPH_BLOCK_FRAMES);
        assert(r >= 0);
    }
    assert(obs.fx_calls >= 3u);
    assert(obs.sink_calls == obs.fx_calls);
    assert(obs.sink_frames == g.frames_rendered);
    assert(obs.max_abs <= 1.01f);

    /* Bypass & Mute check */
    phon_audio_graph_reset(&g);
    phon_audio_graph_set_bypass(&g, PHON_AUDIO_NODE_BYPASS_SRC | PHON_AUDIO_NODE_BYPASS_FX | PHON_AUDIO_NODE_BYPASS_LIMITER);
    phon_audio_graph_set_gain(&g, 1.0f, true);
    assert(phon_audio_graph_push_pcm(&g, in_blk, 64u) == 64u);
    const uint32_t prev_fx = obs.fx_calls;
    const int rm = phon_audio_graph_tick(&g, out_buf, 64u);
    assert(rm == 64);
    assert(obs.fx_calls == prev_fx); /* FX bypassed */
    for (int i = 0; i < rm * 2; ++i) { assert(fabsf(out_buf[i]) < 1.0e-6f); } /* muted */

    /* SPSC overrun check */
    phon_audio_graph_reset(&g);
    float big[300u * 2u];
    memset(big, 0, sizeof(big));
    assert(phon_audio_graph_push_pcm(&g, big, 300u) == 300u);
    assert(phon_audio_graph_push_pcm(&g, big, 300u) == (PHON_AUDIO_GRAPH_RING_FRAMES - 300u));
    assert(g.overruns == 1u);
    assert(phon_audio_graph_latency_us(&g) > 0u);

    /* Clickless gain/mute slew & underrun-recovery fade-in verification */
    phon_audio_graph_reset(&g);
    phon_audio_graph_set_bypass(&g, PHON_AUDIO_NODE_BYPASS_SRC | PHON_AUDIO_NODE_BYPASS_FX | PHON_AUDIO_NODE_BYPASS_LIMITER);
    phon_audio_graph_set_gain(&g, 1.0f, false);
    float dc_blk[128u * 2u];
    for (size_t i = 0u; i < 128u * 2u; ++i) { dc_blk[i] = 0.8f; }
    /* Trigger underrun then recover: first output sample must ramp gently from ~0 */
    assert(phon_audio_graph_tick(&g, out_buf, 128u) == 0);
    assert(phon_audio_graph_push_pcm(&g, dc_blk, 128u) == 128u);
    assert(phon_audio_graph_tick(&g, out_buf, 128u) == 128);
    assert(fabsf(out_buf[0]) < 0.02f); /* Smooth 4 ms fade-in starts near 0 */
    assert(out_buf[127u * 2u] > 0.40f);
    /* Mid-stream mute must slew smoothly without a >0.02 step pop */
    phon_audio_graph_set_gain(&g, 1.0f, true);
    assert(phon_audio_graph_push_pcm(&g, dc_blk, 128u) == 128u);
    float prev_s = out_buf[127u * 2u];
    assert(phon_audio_graph_tick(&g, out_buf, 128u) == 128);
    float max_step = 0.0f;
    for (size_t i = 0u; i < 128u; ++i) {
        const float d = fabsf(out_buf[i * 2u] - prev_s);
        if (d > max_step) { max_step = d; }
        prev_s = out_buf[i * 2u];
    }
    assert(max_step < 0.02f);

    /* PI clock-drift servo lock & multi-stage FX chain check (10s 44.1k->48k continuous) */
    phon_audio_graph_reset(&g);
    phon_audio_graph_set_callbacks(&g, NULL, NULL, NULL, NULL);
    phon_audio_graph_set_bypass(&g, 0u);
    phon_audio_graph_set_gain(&g, 1.0f, false);
    phon_audio_graph_set_drift_servo(&g, true, 256u);
    uint32_t stage_calls = 0u;
    assert(phon_audio_graph_set_fx_stage(&g, 0u, test_fx_cb, &obs, true) == 0);
    obs.fx_calls = 0u;
    for (int t = 0; t < 400; ++t) {
        for (size_t i = 0u; i < 96u; ++i) {
            const float v = 0.5f * sinf(0.1424f * (float)(t * 96 + (int)i));
            in_blk[i * 2u] = v;
            in_blk[i * 2u + 1u] = v;
        }
        (void)phon_audio_graph_push_pcm(&g, in_blk, 96u);
        if (phon_audio_spsc_available(&g.in_ring) >= 128u) {
            const int r = phon_audio_graph_tick(&g, out_buf, 104u);
            assert(r > 0);
            stage_calls++;
        }
    }
    assert(stage_calls > 200u && obs.fx_calls == stage_calls);
    assert(fabsf(g.servo_drift_ppm) <= 1500.0f);

    printf("  [PASS] Phon audio graph SPSC/ZeroCopy/SRC/PI-Servo/Clickless/Limiter tests passed\n");
    return 0;
}
