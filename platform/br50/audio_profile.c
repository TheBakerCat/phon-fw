/* Shared timing base for profile code that runs in both tasks and the EQ IRQ. */
#include "audio_profile.h"
#include "graph_trace.h"
#include "asm/gptimer_hw.h"
#include "phon/hal/types.h"

/* TIMER2 has no linked owner on Phon BR50. Arm only for the diagnostic session. */
#define PHON_PROFILE_TIMER GPTIMER2
#define PHON_PROFILE_TIMER_CONFIG (GPTIMER_CLK_SRC_STD12M | GPTIMER_CLK_DIV_4 | GPTIMER_TIMER_MODE)
#define PHON_PROFILE_TIMER_MASK ((0x0fu << 10u) | (0x0fu << 4u) | 3u)
#define PHON_PROFILE_TICKS_PER_US 3u
#define PHON_PROFILE_LIMIT_US 1000000u
#define PHON_TIMING_FINE_BUCKETS 48u
#define PHON_TIMING_FINE_STEP_US 64u
#define PHON_TIMING_COARSE_STEP_US 256u

static struct {
    uint32_t control;
    uint32_t period;
    uint32_t count;
} g_saved_timer;
static volatile bool g_timer_armed;

__attribute__((section(".volatile_ram_code")))
bool phon_audio_profile_ready(void)
{
    return g_timer_armed &&
           (PHON_PROFILE_TIMER->CON & PHON_PROFILE_TIMER_MASK) == PHON_PROFILE_TIMER_CONFIG;
}

bool phon_hal_audio_profile_enabled(void)
{
    return phon_audio_profile_ready();
}

int phon_hal_audio_profile_set_enabled(bool enabled)
{
    if (!enabled) {
        if (!g_timer_armed) { return PHON_OK; }
        const bool restore = phon_audio_profile_ready();
        phon_graph_trace_disarm();
        g_timer_armed = false;
        if (!restore) { return PHON_ERR_STATE; }
        PHON_PROFILE_TIMER->CON = GPTIMER_PND_CLR;
        PHON_PROFILE_TIMER->PRD = g_saved_timer.period;
        PHON_PROFILE_TIMER->CNT = g_saved_timer.count;
        PHON_PROFILE_TIMER->CON = g_saved_timer.control;
        return PHON_OK;
    }
    if (phon_audio_profile_ready()) { return PHON_OK; }
    const uint32_t control = PHON_PROFILE_TIMER->CON;
    if ((control & (3u | GPTIMER_PND)) != 0u) { return PHON_ERR_BUSY; }
    g_saved_timer.control = control & ~GPTIMER_PND_CLR;
    g_saved_timer.period = PHON_PROFILE_TIMER->PRD;
    g_saved_timer.count = PHON_PROFILE_TIMER->CNT;
    PHON_PROFILE_TIMER->CON = GPTIMER_PND_CLR;
    PHON_PROFILE_TIMER->PRD = UINT32_MAX;
    PHON_PROFILE_TIMER->CNT = 0u;
    PHON_PROFILE_TIMER->CON = PHON_PROFILE_TIMER_CONFIG;
    g_timer_armed = true;
    return PHON_OK;
}

__attribute__((section(".volatile_ram_code"), noinline))
uint32_t phon_audio_profile_ticks(void)
{
    return PHON_PROFILE_TIMER->CNT;
}

uint32_t phon_hal_audio_profile_counter(void)
{
    return phon_audio_profile_ready() ? phon_audio_profile_ticks() : 0u;
}

int phon_audio_profile_us(uint32_t begin, uint32_t end)
{
    const uint32_t ticks = end - begin;
    if (ticks > PHON_PROFILE_LIMIT_US * PHON_PROFILE_TICKS_PER_US) { return -1; }
    return (int)(ticks / PHON_PROFILE_TICKS_PER_US);
}

static unsigned timing_bucket(uint32_t us)
{
    const uint32_t fine_end = PHON_TIMING_FINE_BUCKETS * PHON_TIMING_FINE_STEP_US;
    const unsigned bucket = us < fine_end ? us / PHON_TIMING_FINE_STEP_US :
        PHON_TIMING_FINE_BUCKETS + (us - fine_end) / PHON_TIMING_COARSE_STEP_US;
    return bucket < PHON_TIMING_BUCKETS ? bucket : PHON_TIMING_BUCKETS - 1u;
}

void phon_audio_timing_add(volatile phon_audio_timing_t *stats, int us)
{
    ++stats->epoch;
    if (us < 0) {
        ++stats->invalid;
    } else {
        const uint32_t value = (uint32_t)us;
        ++stats->buckets[timing_bucket(value)];
        stats->total_us += value;
        if (value > stats->max_us) { stats->max_us = value; }
        ++stats->count;
    }
    ++stats->epoch;
}

bool phon_audio_timing_merge(const volatile phon_audio_timing_t *stats, phon_audio_timing_t *sum)
{
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t epoch = stats->epoch;
        if ((epoch & 1u) != 0u) { continue; }
        const phon_audio_timing_t snapshot = *stats;
        if (epoch != stats->epoch) { continue; }
        sum->count += snapshot.count;
        sum->total_us += snapshot.total_us;
        sum->invalid += snapshot.invalid;
        if (snapshot.max_us > sum->max_us) { sum->max_us = snapshot.max_us; }
        for (unsigned i = 0u; i < PHON_TIMING_BUCKETS; ++i) {
            sum->buckets[i] += snapshot.buckets[i];
        }
        return true;
    }
    return false;
}

static uint32_t timing_percentile(const phon_audio_timing_t *stats, uint32_t rank)
{
    uint32_t count = 0u;
    for (unsigned i = 0u; i + 1u < PHON_TIMING_BUCKETS; ++i) {
        count += stats->buckets[i];
        if (count >= rank) {
            const uint32_t upper = i < PHON_TIMING_FINE_BUCKETS ?
                (i + 1u) * PHON_TIMING_FINE_STEP_US - 1u :
                PHON_TIMING_FINE_BUCKETS * PHON_TIMING_FINE_STEP_US +
                (i + 1u - PHON_TIMING_FINE_BUCKETS) * PHON_TIMING_COARSE_STEP_US - 1u;
            return upper < stats->max_us ? upper : stats->max_us;
        }
    }
    return stats->max_us;
}

void phon_audio_timing_summarize(const phon_audio_timing_t *stats, phon_timing_summary_t *out)
{
    *out = (phon_timing_summary_t){
        .count = stats->count,
        .max_us = stats->max_us,
        .total_us = (uint32_t)stats->total_us,
        .invalid = stats->invalid,
    };
    if (stats->count == 0u) { return; }
    out->mean_us = (uint32_t)(stats->total_us / stats->count);
    out->p50_us = timing_percentile(stats, stats->count / 2u + stats->count % 2u);
    out->p99_us = timing_percentile(stats, stats->count - stats->count / 100u);
}

bool phon_audio_timing_read(const volatile phon_audio_timing_t *stats, phon_timing_summary_t *out)
{
    phon_audio_timing_t sum = { .count = 0u };
    if (!phon_audio_timing_merge(stats, &sum)) { return false; }
    phon_audio_timing_summarize(&sum, out);
    return true;
}
