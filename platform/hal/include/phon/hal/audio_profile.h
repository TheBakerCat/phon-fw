#ifndef PHON_HAL_AUDIO_PROFILE_H
#define PHON_HAL_AUDIO_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t frames;
    uint32_t call_us;
    uint32_t submit_us;
    uint32_t dma_us;
    uint32_t completion_us;
} phon_eq_job_timing_t;

typedef struct {
    uint32_t jobs;
    uint32_t invalid_jobs;
    phon_eq_job_timing_t total;
    phon_eq_job_timing_t slowest;
} phon_eq_frame_timing_t;

typedef struct {
    uint32_t count;
    uint32_t mean_us;
    uint32_t p50_us;
    uint32_t p99_us;
    uint32_t max_us;
    uint32_t total_us;
    uint32_t invalid;
} phon_timing_summary_t;

typedef struct {
    uint32_t bands;
    uint32_t frames;
    uint32_t core_mask;
    uint32_t work_frames;
    uint32_t work_us;
    bool synchronous;
    phon_timing_summary_t call;
    phon_timing_summary_t submit;
    phon_timing_summary_t dma;
    phon_timing_summary_t completion;
} phon_eq_profile_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint32_t pcm_frames;
    uint32_t core_mask;
    uint32_t output_calls;
    uint32_t output_partial;
    phon_timing_summary_t decode;
    phon_timing_summary_t header;
    phon_timing_summary_t output;
} phon_ldac_profile_t;

typedef struct {
    uint32_t sys_hz;
    uint32_t hsb_hz;
    uint32_t eq_hz;
    uint32_t hsb_sel;
    uint32_t hsb_div;
} phon_eq_clock_diag_t;

typedef struct {
    uint32_t count;
    uint32_t ticks;
    uint32_t frame_us;
    uint32_t lock_us;
    int32_t before_frames;
    int32_t after_frames;
    uint32_t input_frames;
    phon_eq_frame_timing_t eq;
} phon_peq_dac_event_t;

typedef struct {
    uint32_t samples;
    uint32_t min_frames;
    uint32_t median_frames;
    uint32_t max_frames;
} phon_dac_level_t;

typedef struct {
    uint32_t run;
    uint32_t rate_hz;
    uint32_t ring_len;
    uint32_t pns;
    uint32_t start_pns;
    uint32_t start_queued;
    uint32_t prepare_points;
    uint32_t delay_points;
    uint32_t start_points;
    uint32_t irq_points;
    int32_t hw_protect_ms;
    uint16_t delay_ms;
    uint16_t protect_ms;
    uint8_t write_mode;
    bool attr_seen;
    bool start_seen;
    bool frozen;
    uint32_t startup_count;
    uint32_t history_count;
    phon_dac_level_t before_peq;
    phon_dac_level_t after_write;
} phon_dac_profile_t;

typedef struct {
    uint32_t elapsed_ms;
    uint32_t frames;
} phon_dac_trace_point_t;

/* Start and stop the diagnostic timebase from app_core while audio is idle. */
int phon_hal_audio_profile_set_enabled(bool enabled);
bool phon_hal_audio_profile_enabled(void);
uint32_t phon_hal_audio_profile_counter(void);
bool phon_hal_eq_profile(unsigned bands, phon_eq_profile_t *out);
int phon_hal_eq_bench(unsigned bands, phon_eq_profile_t *out);
bool phon_hal_ldac_profile(phon_ldac_profile_t *out);
bool phon_hal_eq_clock_diag(phon_eq_clock_diag_t *out);
bool phon_hal_eq_dac_event(phon_peq_dac_event_t *out);
bool phon_hal_eq_dac_first(phon_peq_dac_event_t *out);
bool phon_hal_dac_profile(phon_dac_profile_t *out);
bool phon_hal_dac_trace(bool startup, unsigned index, phon_dac_trace_point_t *out);

#endif
