/*
 * Unit Test Suite: 16-Event Zero-DC Polyphonic Musical Audio Cue Synthesizer
 */

#include "s40/dsp/cue_synth.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static void verify_all_16_cues_at_rate(uint32_t sr_hz)
{
    const size_t cap_frames = ((size_t)S40_CUE_MAX_DURATION_MS * (size_t)sr_hz) / 1000u + 64u;
    int16_t *pcm = (int16_t *)calloc(cap_frames * 2u, sizeof(int16_t));
    CHECK_TRUE(pcm != NULL, "alloc test buffer");
    if (pcm == NULL) return;

    for (uint32_t id_u = 1u; id_u <= S40_CUE_COUNT; id_u++) {
        const s40_cue_id_t id = (s40_cue_id_t)id_u;
        const char *name = s40_cue_synth_name(id);
        const uint16_t dur_ms = s40_cue_synth_duration_ms(id);
        CHECK_TRUE(name != NULL && strcmp(name, "NONE") != 0, "valid cue name");
        CHECK_TRUE(dur_ms >= 23u && dur_ms <= S40_CUE_MAX_DURATION_MS, "cue duration bounds");
        if (id == S40_CUE_GESTURE_TICK) {
            CHECK_TRUE(dur_ms < 40u, "GESTURE_TICK strictly < 40 ms");
        }

        /* 1. Default vol_pct = 60 (-12 dBFS ~= 8230 peak) */
        size_t frames = 0u;
        memset(pcm, 0x5A, cap_frames * 2u * sizeof(int16_t));
        CHECK_TRUE(s40_cue_synth_render(id, sr_hz, S40_CUE_DEFAULT_VOL_PCT,
                                        pcm, cap_frames, &frames) == 0,
                   "render vol=60");
        CHECK_TRUE(frames == s40_cue_synth_frame_count(id, sr_hz) && frames >= 16u,
                   "exact frame count");

        /* Exact 0 start and 0 end sample on both L and R */
        CHECK_TRUE(pcm[0] == 0 && pcm[1] == 0, "exact 0 start sample (L,R)");
        CHECK_TRUE(pcm[2u * (frames - 1u)] == 0 && pcm[2u * (frames - 1u) + 1u] == 0,
                   "exact 0 end sample (L,R)");

        int64_t sum_l = 0, sum_r = 0;
        int32_t peak_abs = 0, early_2ms_peak = 0, tail_2ms_peak = 0, max_step = 0;
        const size_t f_2ms = ((size_t)2u * sr_hz) / 1000u;

        for (size_t n = 0u; n < frames; n++) {
            const int32_t l = pcm[2u * n];
            const int32_t r = pcm[2u * n + 1u];
            sum_l += l;
            sum_r += r;
            const int32_t al = (l < 0) ? -l : l;
            const int32_t ar = (r < 0) ? -r : r;
            const int32_t m  = (al > ar) ? al : ar;
            if (m > peak_abs) peak_abs = m;
            if (n < f_2ms && m > early_2ms_peak) early_2ms_peak = m;
            if (n >= (frames - f_2ms) && m > tail_2ms_peak) tail_2ms_peak = m;
            if (n > 0u) {
                const int32_t dl = abs(l - (int32_t)pcm[2u * (n - 1u)]);
                const int32_t dr = abs(r - (int32_t)pcm[2u * (n - 1u) + 1u]);
                if (dl > max_step) max_step = dl;
                if (dr > max_step) max_step = dr;
            }
        }

        const double mean_l = fabs((double)sum_l / (double)frames);
        const double mean_r = fabs((double)sum_r / (double)frames);
        CHECK_TRUE(mean_l < 2.0 && mean_r < 2.0, "< 2 LSB DC mean at vol=60");
        CHECK_TRUE(peak_abs >= 8150 && peak_abs <= 8310, "-12 dBFS peak at vol=60");
        CHECK_TRUE(early_2ms_peak < (peak_abs / 3), "smooth >=8ms raised-cosine attack");
        CHECK_TRUE(tail_2ms_peak  < (peak_abs / 4), "smooth >=15ms raised-cosine release");
        CHECK_TRUE(max_step < 4000, "zero step/click discontinuity");

        /* 2. Max vol_pct = 100 -> hard ceiling <= -6 dBFS (<= 16383) & < 2 LSB DC */
        size_t f100 = 0u;
        CHECK_TRUE(s40_cue_synth_render(id, sr_hz, 100u, pcm, cap_frames, &f100) == 0,
                   "render vol=100");
        int64_t s100_l = 0, s100_r = 0;
        int32_t p100 = 0;
        for (size_t n = 0u; n < f100; n++) {
            const int32_t l = pcm[2u * n], r = pcm[2u * n + 1u];
            s100_l += l; s100_r += r;
            if (abs(l) > p100) p100 = abs(l);
            if (abs(r) > p100) p100 = abs(r);
        }
        CHECK_TRUE(p100 >= 16200 && p100 <= 16383, "vol=100 ceiling <= -6.0 dBFS (16383)");
        CHECK_TRUE(fabs((double)s100_l / (double)f100) < 2.0 &&
                   fabs((double)s100_r / (double)f100) < 2.0, "< 2 LSB DC mean at vol=100");
        CHECK_TRUE(pcm[0] == 0 && pcm[1] == 0 &&
                   pcm[2u * (f100 - 1u)] == 0 && pcm[2u * (f100 - 1u) + 1u] == 0,
                   "exact 0 endpoints at vol=100");
    }

    /* 3. Mute (vol_pct = 0) & invalid argument guards */
    size_t f0 = 0u;
    CHECK_TRUE(s40_cue_synth_render(S40_CUE_POWER_ON, sr_hz, 0u, pcm, cap_frames, &f0) == 0, "vol=0");
    for (size_t i = 0u; i < f0 * 2u; i++) {
        if (pcm[i] != 0) { CHECK_TRUE(false, "vol=0 must be exact silence"); break; }
    }
    CHECK_TRUE(s40_cue_synth_render(S40_CUE_NONE, sr_hz, 60u, pcm, cap_frames, &f0) < 0, "reject id=0");
    CHECK_TRUE(s40_cue_synth_render((s40_cue_id_t)17, sr_hz, 60u, pcm, cap_frames, &f0) < 0, "reject id=17");
    CHECK_TRUE(s40_cue_synth_render(S40_CUE_POWER_ON, sr_hz, 60u, pcm, 10u, &f0) < 0, "reject small buf");
    CHECK_TRUE(s40_cue_synth_render(S40_CUE_POWER_ON, 0u, 60u, pcm, cap_frames, &f0) < 0, "reject sr=0");

    free(pcm);
}

static void verify_streaming_parity(uint32_t sr_hz)
{
    const size_t cap_frames = ((size_t)S40_CUE_MAX_DURATION_MS * (size_t)sr_hz) / 1000u + 64u;
    int16_t *whole = (int16_t *)calloc(cap_frames * 2u, sizeof(int16_t));
    int16_t *streamed = (int16_t *)calloc(cap_frames * 2u, sizeof(int16_t));
    CHECK_TRUE(whole != NULL && streamed != NULL, "alloc stream parity buffers");
    if (whole == NULL || streamed == NULL) { free(whole); free(streamed); return; }

    static const size_t chunk_sizes[2] = { S40_CUE_STREAM_CHUNK_FRAMES, 73u };
    for (uint32_t id_u = 1u; id_u <= S40_CUE_COUNT; id_u++) {
        const s40_cue_id_t id = (s40_cue_id_t)id_u;
        size_t whole_frames = 0u;
        CHECK_TRUE(s40_cue_synth_render(id, sr_hz, S40_CUE_DEFAULT_VOL_PCT,
                                        whole, cap_frames, &whole_frames) == 0,
                   "whole render for stream parity");
        for (size_t c = 0u; c < 2u; c++) {
            s40_cue_stream_t st;
            CHECK_TRUE(s40_cue_synth_stream_init(&st, id, sr_hz, S40_CUE_DEFAULT_VOL_PCT) == 0,
                       "stream init");
            size_t total = 0u;
            bool done = false;
            memset(streamed, 0xA5, cap_frames * 2u * sizeof(int16_t));
            while (!done) {
                size_t got = 0u;
                CHECK_TRUE(s40_cue_synth_stream(&st, &streamed[total * 2u],
                                                chunk_sizes[c], &got, &done) == 0,
                           "stream step");
                CHECK_TRUE(got <= chunk_sizes[c] && (done || got == chunk_sizes[c]),
                           "stream chunk size invariant");
                total += got;
                CHECK_TRUE(total <= cap_frames, "stream within capacity");
            }
            CHECK_TRUE(total == whole_frames, "streamed frame count matches render");
            CHECK_TRUE(memcmp(whole, streamed, whole_frames * 2u * sizeof(int16_t)) == 0,
                       "streamed PCM bit-exact with render across chunk boundaries");
        }
    }
    s40_cue_stream_t bad;
    CHECK_TRUE(s40_cue_synth_stream_init(NULL, S40_CUE_POWER_ON, sr_hz, 60u) < 0, "reject NULL stream");
    CHECK_TRUE(s40_cue_synth_stream_init(&bad, S40_CUE_NONE, sr_hz, 60u) < 0, "reject id=0 stream");
    CHECK_TRUE(s40_cue_synth_stream_init(&bad, S40_CUE_POWER_ON, sr_hz, 0u) == 0, "muted stream init");
    size_t got0 = 0u;
    bool done0 = false;
    CHECK_TRUE(s40_cue_synth_stream(&bad, whole, cap_frames, &got0, &done0) == 0 && done0,
               "muted stream finishes");
    for (size_t i = 0u; i < got0 * 2u; i++) {
        if (whole[i] != 0) { CHECK_TRUE(false, "muted stream must be exact silence"); break; }
    }
    free(whole);
    free(streamed);
}

int main(void)
{
    verify_all_16_cues_at_rate(48000u);
    verify_all_16_cues_at_rate(96000u);
    verify_all_16_cues_at_rate(44100u);
    verify_streaming_parity(48000u);
    verify_streaming_parity(96000u);
    verify_streaming_parity(44100u);

    if (g_failures != 0) {
        fprintf(stderr, "[FAILED] test_cue_synth: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("[PASS] test_cue_synth: all 16 cues verified across 44.1k/48k/96k "
           "(0-endpoints, <2 LSB DC, >=8ms/>=15ms cosine env, -12/-6 dBFS ceiling)\n");
    return 0;
}
