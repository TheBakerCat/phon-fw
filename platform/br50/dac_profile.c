/* Audio-task observations; console reads stable copies outside the graph. */
#include "audio_diagnostics.h"
#include "audio_profile.h"
#include "jlstream.h"
#include "system/includes.h"

#include <string.h>

#define PHON_DAC_LEVEL_BUCKETS 80u
#define PHON_DAC_LEVEL_STEP 64u
#define PHON_DAC_START_POINTS 16u
#define PHON_DAC_HISTORY_POINTS 40u
#define PHON_DAC_HISTORY_PERIOD_MS 100u

struct dac_level {
    uint32_t epoch;
    uint32_t samples;
    uint32_t min;
    uint32_t max;
    uint32_t bins[PHON_DAC_LEVEL_BUCKETS];
};

static volatile struct dac_level g_pre;
static volatile struct dac_level g_write;
static volatile struct {
    uint32_t epoch;
    uint32_t start_count;
    uint32_t history_total;
    uint32_t last_ms;
    bool frozen;
    phon_dac_trace_point_t startup[PHON_DAC_START_POINTS];
    phon_dac_trace_point_t history[PHON_DAC_HISTORY_POINTS];
} g_trace;
static volatile struct dac_start {
    uint32_t epoch;
    uint16_t delay_ms;
    uint16_t protect_ms;
    uint8_t write_mode;
    bool attr_seen;
    bool start_seen;
    uint32_t start_pns;
    uint32_t start_queued;
} g_start;
static uint32_t g_start_tick;
static volatile uint32_t g_run;
static volatile uint32_t g_run_epoch;
static volatile bool g_recording;

static bool can_record(void)
{
    return g_recording && phon_audio_profile_ready();
}

void phon_br50_dac_trace_begin(void)
{
    g_recording = false;
    if (!phon_audio_profile_ready()) { return; }
    ++g_run_epoch;
    __asm__ volatile("csync" ::: "memory");
    memset((void *)&g_pre, 0, sizeof(g_pre));
    memset((void *)&g_write, 0, sizeof(g_write));
    memset((void *)&g_trace, 0, sizeof(g_trace));
    memset((void *)&g_start, 0, sizeof(g_start));
    g_start_tick = phon_audio_profile_ticks();
    ++g_run;
    __asm__ volatile("csync" ::: "memory");
    ++g_run_epoch;
    g_recording = true;
}

/* Called by the DAC node on its first frame, filtered to the A2DP scene. */
void phon_dac_profile_attr(uint8_t scene, uint16_t delay_ms, uint16_t protect_ms, uint8_t write_mode)
{
    if (scene != STREAM_SCENE_A2DP || !can_record()) { return; }
    ++g_start.epoch;
    g_start.delay_ms = delay_ms;
    g_start.protect_ms = protect_ms;
    g_start.write_mode = write_mode;
    g_start.attr_seen = true;
    __asm__ volatile("csync" ::: "memory");
    ++g_start.epoch;
}

void phon_dac_profile_start(uint8_t scene)
{
    if (scene != STREAM_SCENE_A2DP || !can_record()) { return; }
    ++g_start.epoch;
    g_start.start_pns = JL_AUDDAC->DAC_PNS;
    const int queued = audio_dac_buffered_frames(&dac_hdl);
    g_start.start_queued = queued < 0 ? 0u : (uint32_t)queued;
    g_start.start_seen = true;
    __asm__ volatile("csync" ::: "memory");
    ++g_start.epoch;
}

static void observe_level(volatile struct dac_level *level, uint32_t frames)
{
    ++level->epoch;
    if (level->samples == 0u || frames < level->min) { level->min = frames; }
    if (frames > level->max) { level->max = frames; }
    const unsigned bin = frames / PHON_DAC_LEVEL_STEP;
    ++level->bins[bin < PHON_DAC_LEVEL_BUCKETS ? bin : PHON_DAC_LEVEL_BUCKETS - 1u];
    ++level->samples;
    __asm__ volatile("csync" ::: "memory");
    ++level->epoch;
}

void phon_br50_dac_trace_write(int frames)
{
    if (frames >= 0 && can_record()) { observe_level(&g_write, (uint32_t)frames); }
}

void phon_br50_dac_trace_pre_peq(int frames)
{
    if (frames < 0 || !can_record()) { return; }
    observe_level(&g_pre, (uint32_t)frames);
    if (g_trace.frozen && g_trace.start_count == PHON_DAC_START_POINTS) { return; }
    const uint32_t elapsed_ms = (phon_audio_profile_ticks() - g_start_tick) / 3000u;
    const phon_dac_trace_point_t point = { elapsed_ms, (uint32_t)frames };
    ++g_trace.epoch;
    if (g_trace.start_count < PHON_DAC_START_POINTS) {
        g_trace.startup[g_trace.start_count++] = point;
    }
    if (!g_trace.frozen && (g_trace.history_total == 0u ||
        elapsed_ms - g_trace.last_ms >= PHON_DAC_HISTORY_PERIOD_MS)) {
        g_trace.history[g_trace.history_total++ % PHON_DAC_HISTORY_POINTS] = point;
        g_trace.last_ms = elapsed_ms;
    }
    __asm__ volatile("csync" ::: "memory");
    ++g_trace.epoch;
}

bool phon_br50_dac_trace_freeze(uint32_t ticks, int frames)
{
    if (!g_recording || g_trace.frozen || frames < 0) { return false; }
    const phon_dac_trace_point_t point = { (ticks - g_start_tick) / 3000u, (uint32_t)frames };
    ++g_trace.epoch;
    g_trace.history[g_trace.history_total++ % PHON_DAC_HISTORY_POINTS] = point;
    g_trace.frozen = true;
    __asm__ volatile("csync" ::: "memory");
    ++g_trace.epoch;
    return true;
}

static bool read_level(const volatile struct dac_level *level, phon_dac_level_t *out)
{
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t epoch = level->epoch;
        if ((epoch & 1u) != 0u) { continue; }
        *out = (phon_dac_level_t){ .samples = level->samples, .min_frames = level->min,
                                .max_frames = level->max };
        const uint32_t rank = out->samples / 2u + out->samples % 2u;
        uint32_t covered = 0u;
        for (unsigned i = 0u; rank != 0u && i < PHON_DAC_LEVEL_BUCKETS; ++i) {
            covered += level->bins[i];
            if (covered >= rank) {
                const uint32_t upper = (i + 1u) * PHON_DAC_LEVEL_STEP - 1u;
                out->median_frames = i + 1u == PHON_DAC_LEVEL_BUCKETS || upper > out->max_frames ?
                                     out->max_frames : upper;
                break;
            }
        }
        __asm__ volatile("csync" ::: "memory");
        if (epoch == level->epoch) { return true; }
    }
    return false;
}

bool phon_hal_dac_profile(phon_dac_profile_t *out)
{
    if (out == NULL || g_run == 0u) { return false; }
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t run_epoch = g_run_epoch;
        const uint32_t start_epoch = g_start.epoch;
        const uint32_t trace_epoch = g_trace.epoch;
        if (((run_epoch | start_epoch | trace_epoch) & 1u) != 0u) { continue; }
        const struct dac_start start = g_start;
        const uint32_t history = g_trace.history_total;
        *out = (phon_dac_profile_t){
            .run = g_run, .rate_hz = dac_hdl.sample_rate, .ring_len = JL_AUDDAC->DAC_LEN,
            .pns = JL_AUDDAC->DAC_PNS, .start_pns = start.start_pns,
            .start_queued = start.start_queued, .prepare_points = dac_hdl.prepare_points,
            .delay_points = dac_hdl.delay_points, .start_points = dac_hdl.start_points,
            .irq_points = dac_hdl.irq_points, .hw_protect_ms = dac_hdl.protect_time,
            .delay_ms = start.delay_ms, .protect_ms = start.protect_ms,
            .write_mode = start.write_mode, .attr_seen = start.attr_seen,
            .start_seen = start.start_seen, .frozen = g_trace.frozen,
            .startup_count = g_trace.start_count,
            .history_count = history < PHON_DAC_HISTORY_POINTS ? history : PHON_DAC_HISTORY_POINTS,
        };
        const bool valid = read_level(&g_pre, &out->before_peq) && read_level(&g_write, &out->after_write);
        __asm__ volatile("csync" ::: "memory");
        if (valid && run_epoch == g_run_epoch && start_epoch == g_start.epoch &&
            trace_epoch == g_trace.epoch) { return true; }
    }
    return false;
}

bool phon_hal_dac_trace(bool startup, unsigned index, phon_dac_trace_point_t *out)
{
    if (out == NULL || g_run == 0u) { return false; }
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t run_epoch = g_run_epoch;
        const uint32_t epoch = g_trace.epoch;
        if (((run_epoch | epoch) & 1u) != 0u) { continue; }
        if (startup && index < g_trace.start_count) {
            *out = g_trace.startup[index];
        } else if (!startup && index < g_trace.history_total && index < PHON_DAC_HISTORY_POINTS) {
            const uint32_t total = g_trace.history_total;
            const uint32_t oldest = total > PHON_DAC_HISTORY_POINTS ? total - PHON_DAC_HISTORY_POINTS : 0u;
            *out = g_trace.history[(oldest + index) % PHON_DAC_HISTORY_POINTS];
        } else {
            return false;
        }
        __asm__ volatile("csync" ::: "memory");
        if (run_epoch == g_run_epoch && epoch == g_trace.epoch) { return true; }
    }
    return false;
}
