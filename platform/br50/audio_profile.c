/* Shared timing base for profile code that runs in both tasks and the EQ IRQ. */
#include "audio_profile.h"
#include "graph_trace.h"
#include "asm/gptimer_hw.h"
#include "s40/hal/types.h"

/* TIMER2 has no linked owner on OpenFW BR50. Arm only for the diagnostic session. */
#define S40_PROFILE_TIMER GPTIMER2
#define S40_PROFILE_TIMER_CONFIG (GPTIMER_CLK_SRC_STD12M | GPTIMER_CLK_DIV_4 | GPTIMER_TIMER_MODE)
#define S40_PROFILE_TIMER_MASK ((0x0fu << 10u) | (0x0fu << 4u) | 3u)
#define S40_PROFILE_TICKS_PER_US 3u
#define S40_PROFILE_LIMIT_US 1000000u
#define S40_TIMING_FINE_BUCKETS 48u
#define S40_TIMING_FINE_STEP_US 64u
#define S40_TIMING_COARSE_STEP_US 256u

static struct {
    uint32_t control;
    uint32_t period;
    uint32_t count;
} g_saved_timer;
static volatile bool g_timer_armed;

__attribute__((section(".volatile_ram_code")))
bool s40_audio_profile_ready(void)
{
    return g_timer_armed &&
           (S40_PROFILE_TIMER->CON & S40_PROFILE_TIMER_MASK) == S40_PROFILE_TIMER_CONFIG;
}

bool s40_hal_audio_profile_enabled(void)
{
    return s40_audio_profile_ready();
}

int s40_hal_audio_profile_set_enabled(bool enabled)
{
    if (!enabled) {
        if (!g_timer_armed) { return S40_OK; }
        const bool restore = s40_audio_profile_ready();
        s40_graph_trace_disarm();
        g_timer_armed = false;
        if (!restore) { return S40_ERR_STATE; }
        S40_PROFILE_TIMER->CON = GPTIMER_PND_CLR;
        S40_PROFILE_TIMER->PRD = g_saved_timer.period;
        S40_PROFILE_TIMER->CNT = g_saved_timer.count;
        S40_PROFILE_TIMER->CON = g_saved_timer.control;
        return S40_OK;
    }
    if (s40_audio_profile_ready()) { return S40_OK; }
    const uint32_t control = S40_PROFILE_TIMER->CON;
    if ((control & (3u | GPTIMER_PND)) != 0u) { return S40_ERR_BUSY; }
    g_saved_timer.control = control & ~GPTIMER_PND_CLR;
    g_saved_timer.period = S40_PROFILE_TIMER->PRD;
    g_saved_timer.count = S40_PROFILE_TIMER->CNT;
    S40_PROFILE_TIMER->CON = GPTIMER_PND_CLR;
    S40_PROFILE_TIMER->PRD = UINT32_MAX;
    S40_PROFILE_TIMER->CNT = 0u;
    S40_PROFILE_TIMER->CON = S40_PROFILE_TIMER_CONFIG;
    g_timer_armed = true;
    return S40_OK;
}

__attribute__((section(".volatile_ram_code"), noinline))
uint32_t s40_audio_profile_ticks(void)
{
    return S40_PROFILE_TIMER->CNT;
}

uint32_t s40_hal_audio_profile_counter(void)
{
    return s40_audio_profile_ready() ? s40_audio_profile_ticks() : 0u;
}

int s40_audio_profile_us(uint32_t begin, uint32_t end)
{
    const uint32_t ticks = end - begin;
    if (ticks > S40_PROFILE_LIMIT_US * S40_PROFILE_TICKS_PER_US) { return -1; }
    return (int)(ticks / S40_PROFILE_TICKS_PER_US);
}

static unsigned timing_bucket(uint32_t us)
{
    const uint32_t fine_end = S40_TIMING_FINE_BUCKETS * S40_TIMING_FINE_STEP_US;
    const unsigned bucket = us < fine_end ? us / S40_TIMING_FINE_STEP_US :
        S40_TIMING_FINE_BUCKETS + (us - fine_end) / S40_TIMING_COARSE_STEP_US;
    return bucket < S40_TIMING_BUCKETS ? bucket : S40_TIMING_BUCKETS - 1u;
}

void s40_audio_timing_add(volatile s40_audio_timing_t *stats, int us)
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

bool s40_audio_timing_merge(const volatile s40_audio_timing_t *stats, s40_audio_timing_t *sum)
{
    for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
        const uint32_t epoch = stats->epoch;
        if ((epoch & 1u) != 0u) { continue; }
        const s40_audio_timing_t snapshot = *stats;
        if (epoch != stats->epoch) { continue; }
        sum->count += snapshot.count;
        sum->total_us += snapshot.total_us;
        sum->invalid += snapshot.invalid;
        if (snapshot.max_us > sum->max_us) { sum->max_us = snapshot.max_us; }
        for (unsigned i = 0u; i < S40_TIMING_BUCKETS; ++i) {
            sum->buckets[i] += snapshot.buckets[i];
        }
        return true;
    }
    return false;
}

static uint32_t timing_percentile(const s40_audio_timing_t *stats, uint32_t rank)
{
    uint32_t count = 0u;
    for (unsigned i = 0u; i + 1u < S40_TIMING_BUCKETS; ++i) {
        count += stats->buckets[i];
        if (count >= rank) {
            const uint32_t upper = i < S40_TIMING_FINE_BUCKETS ?
                (i + 1u) * S40_TIMING_FINE_STEP_US - 1u :
                S40_TIMING_FINE_BUCKETS * S40_TIMING_FINE_STEP_US +
                (i + 1u - S40_TIMING_FINE_BUCKETS) * S40_TIMING_COARSE_STEP_US - 1u;
            return upper < stats->max_us ? upper : stats->max_us;
        }
    }
    return stats->max_us;
}

void s40_audio_timing_summarize(const s40_audio_timing_t *stats, s40_timing_summary_t *out)
{
    *out = (s40_timing_summary_t){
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

bool s40_audio_timing_read(const volatile s40_audio_timing_t *stats, s40_timing_summary_t *out)
{
    s40_audio_timing_t sum = { .count = 0u };
    if (!s40_audio_timing_merge(stats, &sum)) { return false; }
    s40_audio_timing_summarize(&sum, out);
    return true;
}
