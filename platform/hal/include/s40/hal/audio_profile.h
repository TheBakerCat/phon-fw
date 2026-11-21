#ifndef S40_HAL_AUDIO_PROFILE_H
#define S40_HAL_AUDIO_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t frames;
    uint32_t call_us;
    uint32_t submit_us;
    uint32_t dma_us;
    uint32_t completion_us;
} s40_eq_job_timing_t;

typedef struct {
    uint32_t jobs;
    uint32_t invalid_jobs;
    s40_eq_job_timing_t total;
    s40_eq_job_timing_t slowest;
} s40_eq_frame_timing_t;

typedef struct {
    uint32_t count;
    uint32_t mean_us;
    uint32_t p50_us;
    uint32_t p99_us;
    uint32_t max_us;
    uint32_t total_us;
    uint32_t invalid;
} s40_timing_summary_t;

typedef struct {
    uint32_t bands;
    uint32_t frames;
    uint32_t core_mask;
    uint32_t work_frames;
    uint32_t work_us;
    bool synchronous;
    s40_timing_summary_t call;
    s40_timing_summary_t submit;
    s40_timing_summary_t dma;
    s40_timing_summary_t completion;
} s40_eq_profile_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint32_t pcm_frames;
    uint32_t core_mask;
    uint32_t output_calls;
    uint32_t output_partial;
    s40_timing_summary_t decode;
    s40_timing_summary_t header;
    s40_timing_summary_t output;
} s40_ldac_profile_t;

typedef struct {
    uint32_t sys_hz;
    uint32_t hsb_hz;
    uint32_t eq_hz;
    uint32_t hsb_sel;
    uint32_t hsb_div;
} s40_eq_clock_diag_t;

typedef struct {
    uint32_t count;
    uint32_t ticks;
    uint32_t frame_us;
    uint32_t lock_us;
    int32_t before_frames;
    int32_t after_frames;
    uint32_t input_frames;
    s40_eq_frame_timing_t eq;
} s40_peq_dac_event_t;

typedef struct {
    uint32_t samples;
    uint32_t min_frames;
    uint32_t median_frames;
    uint32_t max_frames;
} s40_dac_level_t;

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
    s40_dac_level_t before_peq;
    s40_dac_level_t after_write;
} s40_dac_profile_t;

typedef struct {
    uint32_t elapsed_ms;
    uint32_t frames;
} s40_dac_trace_point_t;

/* Start and stop the diagnostic timebase from app_core while audio is idle. */
int s40_hal_audio_profile_set_enabled(bool enabled);
bool s40_hal_audio_profile_enabled(void);
uint32_t s40_hal_audio_profile_counter(void);
bool s40_hal_eq_profile(unsigned bands, s40_eq_profile_t *out);
int s40_hal_eq_bench(unsigned bands, s40_eq_profile_t *out);
bool s40_hal_ldac_profile(s40_ldac_profile_t *out);
bool s40_hal_eq_clock_diag(s40_eq_clock_diag_t *out);
bool s40_hal_eq_dac_event(s40_peq_dac_event_t *out);
bool s40_hal_eq_dac_first(s40_peq_dac_event_t *out);
bool s40_hal_dac_profile(s40_dac_profile_t *out);
bool s40_hal_dac_trace(bool startup, unsigned index, s40_dac_trace_point_t *out);

#endif
