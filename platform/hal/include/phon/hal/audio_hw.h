#ifndef PHON_HAL_AUDIO_HW_H
#define PHON_HAL_AUDIO_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int phon_hal_audio_init_diff_dac(void);
/* Hold around cue synthesis and PCM writes so the shared buffer has one owner. */
int phon_hal_audio_begin_cue(bool blocking);
void phon_hal_audio_end_cue(void);
int phon_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames, uint32_t sr_hz, bool blocking);
/* Optional non-blocking offload to a dedicated RTOS cue worker thread (returns false on host/sim). */
bool phon_hal_audio_dispatch_async_cue(uint8_t cue_id);
/* Zero means the platform has no active or configured output rate. */
uint32_t phon_hal_eq_output_rate(void);
int phon_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5],
                          size_t count, uint32_t sample_rate_hz,
                          float preamp_l_db, float preamp_r_db,
                          const float (*driver_slots)[5], size_t driver_count);
int phon_hal_eq_push_slots_lr(const float (*slots_l)[5], const float (*slots_r)[5],
                             size_t count, uint32_t sample_rate_hz,
                             float preamp_l_db, float preamp_r_db,
                             const float (*driver_slots_l)[5],
                             const float (*driver_slots_r)[5], size_t driver_count);

typedef struct {
    unsigned samples;
    unsigned at_most_64;
    unsigned nonpositive;
    int min_frames;
    int max_frames;
} phon_dac_queue_diag_t;

typedef struct {
    uint32_t peak[2];
    uint32_t rail_samples[2];
    uint32_t boundary_step[2];
} phon_eq_pcm_diag_t;

typedef struct {
    bool active;
    bool pending;
    bool fault;
    bool native64;
    uint32_t sample_rate_hz;
    uint32_t requested_generation;
    uint32_t active_generation;
    uint32_t frames_processed;
    uint32_t crossfades_completed;
    uint32_t hardware_jobs;
    uint32_t hardware_failures;
    uint8_t sections[2];
    uint32_t peak_us;
    uint32_t frame_peak_us;
    uint32_t late_blocks;
    uint32_t clock_errors;
    uint32_t max_input_frames;
    uint32_t measured_blocks;
    phon_eq_pcm_diag_t pcm_in;
    phon_eq_pcm_diag_t pcm_out;
    phon_dac_queue_diag_t dac_before;
    phon_dac_queue_diag_t dac_after;
} phon_eq_diag_t;
bool phon_hal_eq_diagnostics(phon_eq_diag_t *out);
typedef struct {
    bool enabled;
    bool attached;
    bool occupied;
    uint32_t submitted;
    uint32_t published;
    uint32_t discarded;
    uint32_t cores;
} phon_eq_worker_diag_t;
int phon_hal_eq_worker_set(bool enabled);
void phon_hal_eq_worker_diag(phon_eq_worker_diag_t *out);
typedef struct {
    int run_rc[2];
    uint32_t pass_us[2];
    unsigned frames;
    int32_t left[2][3];
    int32_t right[2][3];
    uint32_t max_error[2];
} phon_eq_selftest_t;
/* The diagnostic uses private synthetic PCM buffers and does not write to DAC. */
int phon_hal_eq_selftest(phon_eq_selftest_t *result);
int phon_hal_eq_selftest64(phon_eq_selftest_t *result);
/* True only once a physical ANC backend has been initialized. */
bool phon_hal_anc_backend_ready(void);
/* Validated views, indexed by ear and by FF, FB, CMP, transparency. */
typedef struct {
    uint16_t scene;
    uint8_t sections[2][4];
    const uint8_t *filters[2][4];
    float gain[2][4];
} phon_anc_coeff_layout_t;
int phon_hal_anc_load_factory(const uint8_t *gains, size_t gains_size,
                             const phon_anc_coeff_layout_t *layout);
typedef struct {
    int setup_result;
    int switch_result;
    uint8_t sdk_mode;
    bool hfp_reserved;
    bool settling;
    bool core_active;
    uint32_t dac_con1;
} phon_anc_hw_diag_t;
void phon_hal_anc_hw_diag(phon_anc_hw_diag_t *diag);
typedef struct {
    int result;
    uint32_t file_size;
    uint32_t mapped_address;
    uint32_t expected_address;
    uint32_t bytes_compared;
} phon_anc_vfs_record_t;
/* Compare SDK ANC resource mappings against the corresponding raw NOR record. */
void phon_hal_anc_vfs_probe(bool coefficients, phon_anc_vfs_record_t *record);
typedef struct {
    int result;
    uint32_t payload_address;
    uint32_t payload_size;
} phon_anc_db_record_t;
/* Call only after the raw record and VFS mapping have both been verified. */
const uint8_t *phon_hal_anc_db_probe(bool coefficients, const phon_anc_vfs_record_t *vfs,
                                    phon_anc_db_record_t *record);
int phon_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en);

typedef enum { PHON_ANC_BQ_PEAKING = 0, PHON_ANC_BQ_LOW_SHELF = 1, PHON_ANC_BQ_HIGH_SHELF = 2 } phon_anc_bq_type_t;
typedef struct { uint8_t type; bool enabled; float freq_hz; float gain_db; float q; } phon_anc_biquad_spec_t;
typedef struct {
    phon_anc_biquad_spec_t ff_slot0[2];       /* L/R override for FF[0] (Hood LPF/cut) */
    phon_anc_biquad_spec_t fb_extra[2][2];    /* L/R free FB[5..6] ([5]=Hum narrowband peaking, [6]=Fit trim) */
    phon_anc_biquad_spec_t trans_extra[2][3]; /* L/R free TRANS[7..9] (Voice Boost) */
} phon_anc_overlay_t;

int phon_hal_anc_set_channel_gains_q14(uint16_t lff_q14, uint16_t lfb_q14, uint16_t rff_q14, uint16_t rfb_q14);
int phon_hal_anc_set_anti_shock_drc(bool enabled, uint16_t threshold_10b, uint8_t ratio);
int phon_hal_anc_set_overlay(const phon_anc_overlay_t *overlay);
int phon_hal_anc_dma_enable(bool enabled);
size_t phon_hal_anc_dma_read_4ch(int16_t *lff, int16_t *lfb, int16_t *rff, int16_t *rfb, size_t max_frames);
void phon_hal_anc_set_dac_cmp_enabled(bool enabled);
void phon_hal_audio_set_media_duck_pct(uint8_t duck_pct);
int phon_hal_audio_cue_queued_frames(void);
uint16_t phon_hal_audio_get_playback_level_q15(void);
void phon_hal_audio_set_volume_pct(uint8_t pct);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_AUDIO_HW_H */
