#ifndef S40_BR50_AUDIO_PROFILE_H
#define S40_BR50_AUDIO_PROFILE_H

#include "s40/hal/audio_profile.h"

#define S40_TIMING_BUCKETS 64u

/* One writer per histogram. Readers take bounded snapshots from app_core. */
typedef struct {
    uint32_t epoch;
    uint32_t count;
    uint32_t max_us;
    uint32_t invalid;
    uint64_t total_us;
    uint32_t buckets[S40_TIMING_BUCKETS];
} s40_audio_timing_t;

bool s40_audio_profile_ready(void);
uint32_t s40_audio_profile_ticks(void);
int s40_audio_profile_us(uint32_t begin, uint32_t end);
void s40_audio_timing_add(volatile s40_audio_timing_t *stats, int us);
bool s40_audio_timing_read(const volatile s40_audio_timing_t *stats, s40_timing_summary_t *out);
bool s40_audio_timing_merge(const volatile s40_audio_timing_t *stats, s40_audio_timing_t *sum);
void s40_audio_timing_summarize(const s40_audio_timing_t *stats, s40_timing_summary_t *out);

#endif
