/*
 * Unit Test Suite: 16-Event Zero-DC Polyphonic Musical Audio Cue Synthesizer
 */

#include "phon/dsp/cue_synth.h"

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
    const size_t cap_frames = ((size_t)PHON_CUE_MAX_DURATION_MS * (size_t)sr_hz) / 1000u + 64u;
    int16_t *pcm = (int16_t *)calloc(cap_frames * 2u, sizeof(int16_t));
    CHECK_TRUE(pcm != NULL, "alloc test buffer");
    if (pcm == NULL) return;

    int32_t peak60_by_id[PHON_CUE_COUNT + 1u];
    int32_t peak100_by_id[PHON_CUE_COUNT + 1u];
    memset(peak60_by_id, 0, sizeof(peak60_by_id));
    memset(peak100_by_id, 0, sizeof(peak100_by_id));

    for (uint32_t id_u = 1u; id_u <= PHON_CUE_COUNT; id_u++) {
        const phon_cue_id_t id = (phon_cue_id_t)id_u;
        const char *name = phon_cue_synth_name(id);
        const uint16_t dur_ms = phon_cue_synth_duration_ms(id);
        CHECK_TRUE(name != NULL && strcmp(name, "NONE") != 0, "valid cue name");
        CHECK_TRUE(dur_ms >= 23u && dur_ms <= PHON_CUE_MAX_DURATION_MS, "cue duration bounds");
        if (id == PHON_CUE_GESTURE_TICK) {
            CHECK_TRUE(dur_ms < 40u, "GESTURE_TICK strictly < 40 ms");
        }

        /* 1. Default vol_pct = 60 (polyphony-scaled <= -13 dBFS = 7335 peak) */
        size_t frames = 0u;
        memset(pcm, 0x5A, cap_frames * 2u * sizeof(int16_t));
        CHECK_TRUE(phon_cue_synth_render(id, sr_hz, PHON_CUE_DEFAULT_VOL_PCT,
                                        pcm, cap_frames, &frames) == 0,
                   "render vol=60");
        CHECK_TRUE(frames == phon_cue_synth_frame_count(id, sr_hz) && frames >= 16u,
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
        CHECK_TRUE(peak_abs >= 5000 && peak_abs <= 7380, "polyphony-scaled <= -13 dBFS peak at vol=60");
        CHECK_TRUE(early_2ms_peak < (peak_abs / 3), "smooth >=8ms raised-cosine attack");
        CHECK_TRUE(tail_2ms_peak  < (peak_abs / 4), "smooth >=15ms raised-cosine release");
        CHECK_TRUE(max_step < 4000, "zero step/click discontinuity");
        peak60_by_id[id_u] = peak_abs;

        /* 2. Max vol_pct = 100 -> polyphony-scaled hard ceiling <= -7 dBFS (<= 14680) & < 2 LSB DC */
        size_t f100 = 0u;
        CHECK_TRUE(phon_cue_synth_render(id, sr_hz, 100u, pcm, cap_frames, &f100) == 0,
                   "render vol=100");
        int64_t s100_l = 0, s100_r = 0;
        int32_t p100 = 0, max_step100 = 0;
        for (size_t n = 0u; n < f100; n++) {
            const int32_t l = pcm[2u * n], r = pcm[2u * n + 1u];
            s100_l += l; s100_r += r;
            if (abs(l) > p100) p100 = abs(l);
            if (abs(r) > p100) p100 = abs(r);
            if (n > 0u) {
                const int32_t dl = abs(l - (int32_t)pcm[2u * (n - 1u)]);
                const int32_t dr = abs(r - (int32_t)pcm[2u * (n - 1u) + 1u]);
                if (dl > max_step100) max_step100 = dl;
                if (dr > max_step100) max_step100 = dr;
            }
        }
        CHECK_TRUE(p100 >= 10000 && p100 <= 14680, "vol=100 ceiling <= -7.0 dBFS (14680)");
        CHECK_TRUE(max_step100 < 8000, "zero step/click discontinuity at vol=100");
        CHECK_TRUE(fabs((double)s100_l / (double)f100) < 2.0 &&
                   fabs((double)s100_r / (double)f100) < 2.0, "< 2 LSB DC mean at vol=100");
        CHECK_TRUE(pcm[0] == 0 && pcm[1] == 0 &&
                   pcm[2u * (f100 - 1u)] == 0 && pcm[2u * (f100 - 1u) + 1u] == 0,
                   "exact 0 endpoints at vol=100");
        peak100_by_id[id_u] = p100;
    }

    /* 2b. Polyphonic headroom balance: 4-voice < 3-voice < 1-voice */
    const int32_t p60_1v  = peak60_by_id[PHON_CUE_ANC_OFF];
    const int32_t p60_3v  = peak60_by_id[PHON_CUE_MODE_LDAC];
    const int32_t p60_4on = peak60_by_id[PHON_CUE_POWER_ON];
    const int32_t p60_4of = peak60_by_id[PHON_CUE_POWER_OFF];
    CHECK_TRUE(p60_1v >= 7280 && p60_1v <= 7380, "1-voice vol=60 hits -13 dBFS (~7335)");
    CHECK_TRUE(p60_4on < p60_3v && p60_3v < p60_1v, "vol=60 polyphony scaling: 4v < 3v < 1v");
    CHECK_TRUE(p60_4of < p60_3v && p60_4of < p60_1v, "vol=60 POWER_OFF 4v < 3v < 1v");
    CHECK_TRUE(peak60_by_id[PHON_CUE_MODE_AURACAST] < p60_1v &&
               peak60_by_id[PHON_CUE_DFU_OR_OTA] < p60_1v, "3-voice chords scaled below 1-voice");

    const int32_t p100_1v  = peak100_by_id[PHON_CUE_VOLUME_LIMIT];
    const int32_t p100_4on = peak100_by_id[PHON_CUE_POWER_ON];
    const int32_t p100_4of = peak100_by_id[PHON_CUE_POWER_OFF];
    CHECK_TRUE(p100_1v >= 14550 && p100_1v <= 14680, "1-voice vol=100 hits -7 dBFS (~14636)");
    CHECK_TRUE(p100_4on < p100_1v && p100_4of < p100_1v, "vol=100 4-voice strictly below 1-voice");

    /* 3. Mute (vol_pct = 0) & invalid argument guards */
    size_t f0 = 0u;
    CHECK_TRUE(phon_cue_synth_render(PHON_CUE_POWER_ON, sr_hz, 0u, pcm, cap_frames, &f0) == 0, "vol=0");
    for (size_t i = 0u; i < f0 * 2u; i++) {
        if (pcm[i] != 0) { CHECK_TRUE(false, "vol=0 must be exact silence"); break; }
    }
    CHECK_TRUE(phon_cue_synth_render(PHON_CUE_NONE, sr_hz, 60u, pcm, cap_frames, &f0) < 0, "reject id=0");
    CHECK_TRUE(phon_cue_synth_render((phon_cue_id_t)17, sr_hz, 60u, pcm, cap_frames, &f0) < 0, "reject id=17");
    CHECK_TRUE(phon_cue_synth_render(PHON_CUE_POWER_ON, sr_hz, 60u, pcm, 10u, &f0) < 0, "reject small buf");
    CHECK_TRUE(phon_cue_synth_render(PHON_CUE_POWER_ON, 0u, 60u, pcm, cap_frames, &f0) < 0, "reject sr=0");

    free(pcm);
}

static void verify_streaming_parity(uint32_t sr_hz)
{
    const size_t cap_frames = ((size_t)PHON_CUE_MAX_DURATION_MS * (size_t)sr_hz) / 1000u + 64u;
    int16_t *whole = (int16_t *)calloc(cap_frames * 2u, sizeof(int16_t));
    int16_t *streamed = (int16_t *)calloc(cap_frames * 2u, sizeof(int16_t));
    CHECK_TRUE(whole != NULL && streamed != NULL, "alloc stream parity buffers");
    if (whole == NULL || streamed == NULL) { free(whole); free(streamed); return; }

    static const size_t chunk_sizes[2] = { PHON_CUE_STREAM_CHUNK_FRAMES, 73u };
    for (uint32_t id_u = 1u; id_u <= PHON_CUE_COUNT; id_u++) {
        const phon_cue_id_t id = (phon_cue_id_t)id_u;
        size_t whole_frames = 0u;
        CHECK_TRUE(phon_cue_synth_render(id, sr_hz, PHON_CUE_DEFAULT_VOL_PCT,
                                        whole, cap_frames, &whole_frames) == 0,
                   "whole render for stream parity");
        for (size_t c = 0u; c < 2u; c++) {
            phon_cue_stream_t st;
            CHECK_TRUE(phon_cue_synth_stream_init(&st, id, sr_hz, PHON_CUE_DEFAULT_VOL_PCT) == 0,
                       "stream init");
            size_t total = 0u;
            bool done = false;
            memset(streamed, 0xA5, cap_frames * 2u * sizeof(int16_t));
            while (!done) {
                size_t got = 0u;
                CHECK_TRUE(phon_cue_synth_stream(&st, &streamed[total * 2u],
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
    phon_cue_stream_t bad;
    CHECK_TRUE(phon_cue_synth_stream_init(NULL, PHON_CUE_POWER_ON, sr_hz, 60u) < 0, "reject NULL stream");
    CHECK_TRUE(phon_cue_synth_stream_init(&bad, PHON_CUE_NONE, sr_hz, 60u) < 0, "reject id=0 stream");
    CHECK_TRUE(phon_cue_synth_stream_init(&bad, PHON_CUE_POWER_ON, sr_hz, 0u) == 0, "muted stream init");
    size_t got0 = 0u;
    bool done0 = false;
    CHECK_TRUE(phon_cue_synth_stream(&bad, whole, cap_frames, &got0, &done0) == 0 && done0,
               "muted stream finishes");
    for (size_t i = 0u; i < got0 * 2u; i++) {
        if (whole[i] != 0) { CHECK_TRUE(false, "muted stream must be exact silence"); break; }
    }
    free(whole);
    free(streamed);
}

static void verify_warmth_and_distinguishability(void)
{
    const uint32_t sr_hz = 48000u;
    const size_t cap = ((size_t)PHON_CUE_MAX_DURATION_MS * sr_hz) / 1000u + 64u;
    int16_t *pcm = (int16_t *)calloc(cap * 2u, sizeof(int16_t));
    CHECK_TRUE(pcm != NULL, "alloc warmth/distinguishability buffer");
    if (pcm == NULL) { return; }

    /* Track (duration_ms, first-half ZCR Hz, second-half ZCR Hz) per cue */
    double f1_hz[PHON_CUE_COUNT + 1u];
    double f2_hz[PHON_CUE_COUNT + 1u];
    uint16_t dur[PHON_CUE_COUNT + 1u];
    memset(f1_hz, 0, sizeof(f1_hz));
    memset(f2_hz, 0, sizeof(f2_hz));
    memset(dur, 0, sizeof(dur));

    for (uint32_t id = 1u; id <= PHON_CUE_COUNT; ++id) {
        size_t frames = 0u;
        CHECK_TRUE(phon_cue_synth_render((phon_cue_id_t)id, sr_hz, 60u, pcm, cap, &frames) == 0,
                   "render 48k warmth check");
        const size_t half = frames / 2u;
        uint32_t zc1 = 0u, zc2 = 0u;
        for (size_t n = 1u; n < frames; ++n) {
            const int32_t prev = pcm[2u * (n - 1u)];
            const int32_t cur  = pcm[2u * n];
            if ((prev <= 0 && cur > 0) || (prev >= 0 && cur < 0)) {
                if (n < half) { zc1++; } else { zc2++; }
            }
        }
        const double h_sec = (double)half / (double)sr_hz;
        f1_hz[id] = ((double)zc1 * 0.5) / h_sec;
        f2_hz[id] = ((double)zc2 * 0.5) / h_sec;
        dur[id]   = phon_cue_synth_duration_ms((phon_cue_id_t)id);

        /* Non-fatiguing acoustic warmth invariant: effective pitch stays <= 1350 Hz */
        CHECK_TRUE(f1_hz[id] >= 200.0 && f1_hz[id] <= 1350.0, "warm non-piercing 1st-half pitch <= 1350 Hz");
        CHECK_TRUE(f2_hz[id] >= 200.0 && f2_hz[id] <= 1350.0, "warm non-piercing 2nd-half pitch <= 1350 Hz");
    }

    /* Directional contour invariants for opposing pairs */
    CHECK_TRUE(f2_hz[PHON_CUE_POWER_ON] > f1_hz[PHON_CUE_POWER_ON], "POWER_ON ascends");
    CHECK_TRUE(f2_hz[PHON_CUE_POWER_OFF] < f1_hz[PHON_CUE_POWER_OFF], "POWER_OFF descends");
    CHECK_TRUE(f2_hz[PHON_CUE_BT_CONNECTED] > f1_hz[PHON_CUE_BT_CONNECTED], "BT_CONNECTED ascends");
    CHECK_TRUE(f2_hz[PHON_CUE_BT_DISCONNECTED] < f1_hz[PHON_CUE_BT_DISCONNECTED], "BT_DISCONNECTED descends");
    CHECK_TRUE(f2_hz[PHON_CUE_ANC_ON] < f1_hz[PHON_CUE_ANC_ON], "ANC_ON descends (acoustic seal)");
    CHECK_TRUE(f2_hz[PHON_CUE_ANC_TRANSPARENCY] > f1_hz[PHON_CUE_ANC_TRANSPARENCY], "ANC_TRANSPARENCY ascends (open air)");
    CHECK_TRUE(f2_hz[PHON_CUE_LOW_BATTERY] < f1_hz[PHON_CUE_LOW_BATTERY], "LOW_BATTERY descends gently");

    /* Pairwise distinguishability across all 16 cues */
    for (uint32_t i = 1u; i <= PHON_CUE_COUNT; ++i) {
        for (uint32_t j = i + 1u; j <= PHON_CUE_COUNT; ++j) {
            const double df1 = fabs(f1_hz[i] - f1_hz[j]);
            const double df2 = fabs(f2_hz[i] - f2_hz[j]);
            const double dd  = fabs((double)dur[i] - (double)dur[j]);
            CHECK_TRUE((df1 > 25.0 || df2 > 25.0 || dd > 25.0),
                       "every cue pair must have a clearly distinct pitch/duration signature");
        }
    }
    free(pcm);
}

int main(void)
{
    verify_all_16_cues_at_rate(48000u);
    verify_all_16_cues_at_rate(96000u);
    verify_all_16_cues_at_rate(44100u);
    verify_streaming_parity(48000u);
    verify_streaming_parity(96000u);
    verify_streaming_parity(44100u);
    verify_warmth_and_distinguishability();

    if (g_failures != 0) {
        fprintf(stderr, "[FAILED] test_cue_synth: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("[PASS] test_cue_synth: all 16 cues verified across 44.1k/48k/96k "
           "(0-endpoints, <2 LSB DC, >=8ms/>=15ms cosine env, polyphony-scaled -13/-7 dBFS)\n");
    return 0;
}
