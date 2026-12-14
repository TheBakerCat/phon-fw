#ifndef PHON_BR50_AUDIO_PROFILE_H
#define PHON_BR50_AUDIO_PROFILE_H

#include "phon/hal/audio_profile.h"

#define PHON_TIMING_BUCKETS 64u

/* One writer per histogram. Readers take bounded snapshots from app_core. */
typedef struct {
    uint32_t epoch;
    uint32_t count;
    uint32_t max_us;
    uint32_t invalid;
    uint64_t total_us;
    uint32_t buckets[PHON_TIMING_BUCKETS];
} phon_audio_timing_t;

bool phon_audio_profile_ready(void);
uint32_t phon_audio_profile_ticks(void);
int phon_audio_profile_us(uint32_t begin, uint32_t end);
void phon_audio_timing_add(volatile phon_audio_timing_t *stats, int us);
bool phon_audio_timing_read(const volatile phon_audio_timing_t *stats, phon_timing_summary_t *out);
bool phon_audio_timing_merge(const volatile phon_audio_timing_t *stats, phon_audio_timing_t *sum);
void phon_audio_timing_summarize(const phon_audio_timing_t *stats, phon_timing_summary_t *out);

#endif
