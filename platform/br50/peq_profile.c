/* Bounded EQ DMA edge capture; aggregate only after the synchronous job. */
#include "peq_internal.h"
#include "audio_profile.h"
#include "graph_trace.h"
#include "asm/cpu.h"

#include <string.h>

#define PHON_EQ_PROFILE_BAND_COUNT 5u

struct phon_eq_profile_stats {
    uint32_t epoch;
    uint32_t core_mask;
    uint32_t work_frames;
    uint32_t work_us;
    phon_audio_timing_t call;
    phon_audio_timing_t submit;
    phon_audio_timing_t dma;
    phon_audio_timing_t completion;
};

static volatile struct phon_eq_profile_stats g_live[PHON_EQ_PROFILE_BAND_COUNT];
static volatile struct phon_eq_profile_stats g_bench;
static unsigned g_bench_bands;
static phon_eq_frame_timing_t *g_frame;

/* One PEQ job at a time under g_peq.mutex. IRQ writes aligned words only. */
static volatile struct {
    const void *channel;
    uint32_t started;
    uint32_t irq;
    uint32_t start_seen;
    uint32_t irq_seen;
} g_edge;
static struct {
    volatile struct phon_eq_profile_stats *stats;
    const void *channel;
    unsigned frames;
    unsigned core;
    bool full_frame;
    uint32_t begin;
} g_job;

static int phon_eq_profile_band_index(unsigned bands)
{
    static const uint8_t allowed[] = {16u, 20u, 24u, 32u, 64u};
    for (unsigned i = 0u; i < PHON_EQ_PROFILE_BAND_COUNT; ++i) {
        if (bands == allowed[i]) { return (int)i; }
    }
    return -1;
}

void phon_eq_profile_frame_begin(phon_eq_frame_timing_t *frame)
{
    memset(frame, 0, sizeof(*frame));
    g_frame = frame;
}

void phon_eq_profile_frame_end(void)
{
    g_frame = NULL;
}

bool phon_eq_profile_begin(const void *channel, unsigned bands, unsigned frames, bool bench)
{
    const int index = phon_eq_profile_band_index(bands);
    if (channel == NULL || frames == 0u || !phon_audio_profile_ready() ||
        g_job.channel != NULL || (bench && (index < 0 || bands != g_bench_bands)) ||
        (index < 0 && g_frame == NULL)) { return false; }
    g_job.stats = bench ? &g_bench : index < 0 ? NULL : &g_live[index];
    g_job.channel = channel;
    g_job.frames = frames;
    g_job.full_frame = frames == PHON_PEQ_BLOCK_FRAMES;
    g_job.core = (unsigned)current_cpu_id();
    g_edge.start_seen = 0u;
    g_edge.irq_seen = 0u;
    g_job.begin = phon_audio_profile_ticks();
    __asm__ volatile("csync" ::: "memory");
    g_edge.channel = (g_job.full_frame || g_frame != NULL) ? channel : NULL;
    return true;
}

/* Inserted immediately before the SDK writes the EQ GO bits. */
__attribute__((section(".volatile_ram_code"), noinline))
void phon_eq_profile_start(const void *channel)
{
    phon_graph_trace_eq_go(channel);
    if (g_edge.channel == channel) {
        g_edge.started = phon_audio_profile_ticks();
        __asm__ volatile("csync" ::: "memory");
        g_edge.start_seen = 1u;
    }
}

/* Inserted on the matching EQ IRQ before active is cleared and semaphore posted. */
__attribute__((section(".volatile_ram_code"), noinline))
void phon_eq_profile_irq(const void *channel)
{
    phon_graph_trace_eq_irq(channel);
    if (g_edge.channel == channel && g_edge.start_seen != 0u) {
        g_edge.irq = phon_audio_profile_ticks();
        __asm__ volatile("csync" ::: "memory");
        g_edge.irq_seen = 1u;
    }
}

void phon_eq_profile_end(const void *channel, bool succeeded)
{
    const uint32_t end = phon_audio_profile_ticks();
    const bool valid_clock = phon_audio_profile_ready();
    __asm__ volatile("csync" ::: "memory");
    if (g_job.channel != channel || channel == NULL) { return; }
    const bool started = g_edge.start_seen != 0u;
    const bool completed = g_edge.irq_seen != 0u;
    const uint32_t start = g_edge.started;
    const uint32_t irq = g_edge.irq;
    g_edge.channel = NULL;
    __asm__ volatile("csync" ::: "memory");
    volatile struct phon_eq_profile_stats *stats = g_job.stats;
    g_job.channel = NULL;
    const int call_us = succeeded && valid_clock ? phon_audio_profile_us(g_job.begin, end) : -1;
    const int submit_us = call_us >= 0 && started ? phon_audio_profile_us(g_job.begin, start) : -1;
    const int dma_us = call_us >= 0 && started && completed ? phon_audio_profile_us(start, irq) : -1;
    const int completion_us = call_us >= 0 && completed ? phon_audio_profile_us(irq, end) : -1;
    if (g_frame != NULL) {
        ++g_frame->jobs;
        if (submit_us < 0 || dma_us < 0 || completion_us < 0) {
            ++g_frame->invalid_jobs;
        } else {
            g_frame->total.frames += g_job.frames;
            g_frame->total.call_us += (uint32_t)call_us;
            g_frame->total.submit_us += (uint32_t)submit_us;
            g_frame->total.dma_us += (uint32_t)dma_us;
            g_frame->total.completion_us += (uint32_t)completion_us;
            if ((uint32_t)call_us >= g_frame->slowest.call_us) {
                g_frame->slowest = (phon_eq_job_timing_t){ g_job.frames, (uint32_t)call_us,
                    (uint32_t)submit_us, (uint32_t)dma_us, (uint32_t)completion_us };
            }
        }
    }
    if (stats == NULL) { return; }
    ++stats->epoch;
    __asm__ volatile("csync" ::: "memory");
    if (g_job.core < 32u) { stats->core_mask |= 1u << g_job.core; }
    if (call_us >= 0) {
        stats->work_frames += g_job.frames;
        stats->work_us += (uint32_t)call_us;
    }
    if (g_job.full_frame) {
        phon_audio_timing_add(&stats->call, call_us);
        phon_audio_timing_add(&stats->submit, submit_us);
        phon_audio_timing_add(&stats->dma, dma_us);
        phon_audio_timing_add(&stats->completion, completion_us);
    }
    __asm__ volatile("csync" ::: "memory");
    ++stats->epoch;
}

static bool phon_eq_profile_read(const volatile struct phon_eq_profile_stats *stats,
                                unsigned bands, phon_eq_profile_t *out)
{
    if (out == NULL) { return false; }
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t epoch = stats->epoch;
        if ((epoch & 1u) != 0u) { continue; }
        memset(out, 0, sizeof(*out));
        out->bands = bands;
        out->frames = PHON_PEQ_BLOCK_FRAMES;
        out->synchronous = true;
        out->core_mask = stats->core_mask;
        out->work_frames = stats->work_frames;
        out->work_us = stats->work_us;
        const bool read = phon_audio_timing_read(&stats->call, &out->call) &&
                          phon_audio_timing_read(&stats->submit, &out->submit) &&
                          phon_audio_timing_read(&stats->dma, &out->dma) &&
                          phon_audio_timing_read(&stats->completion, &out->completion);
        __asm__ volatile("csync" ::: "memory");
        if (read && epoch == stats->epoch) { return true; }
    }
    return false;
}

bool phon_hal_eq_profile(unsigned bands, phon_eq_profile_t *out)
{
    const int index = phon_eq_profile_band_index(bands);
    return index >= 0 && phon_eq_profile_read(&g_live[index], bands, out);
}

void phon_eq_profile_clear_bench(unsigned bands)
{
    memset((void *)&g_bench, 0, sizeof(g_bench));
    g_bench_bands = bands;
}

bool phon_eq_profile_read_bench(unsigned bands, phon_eq_profile_t *out)
{
    return bands == g_bench_bands && phon_eq_profile_read(&g_bench, bands, out);
}
