#ifndef S40_BR50_PEQ_INTERNAL_H
#define S40_BR50_PEQ_INTERNAL_H

#include "s40/hal/audio_hw.h"
#include "s40/hal/types.h"
#include "app_config.h"
#include "system/includes.h"
#include "effects/audio_eq.h"
#include "jlstream.h"
#include "s40/hal/audio_profile.h"

#define S40_PEQ_NODE_UUID 0x5346u
#define S40_PEQ_SECTIONS 32u
#define S40_PEQ_TOTAL_SECTIONS (2u * S40_PEQ_SECTIONS)
#define S40_PEQ_FRAMES 64u
#define S40_PEQ_BLOCK_FRAMES 256u
#define S40_PEQ_SAMPLES (S40_PEQ_BLOCK_FRAMES * 2u)
#define S40_PEQ_BANKS 2u

struct s40_peq_config {
    float coeff[2][S40_PEQ_TOTAL_SECTIONS][5] __attribute__((aligned(32)));
    float gain[2];
    uint32_t rate;
    uint32_t generation;
    uint8_t sections[2];
    bool factory;
};

struct s40_peq_bank {
    struct s40_peq_config config;
    struct audio_eq *eq[2];
};

struct s40_peq_state {
    OS_MUTEX mutex;
    bool initialized;
    bool graph_started;
    bool fault;
    bool prepared;
    bool has_staged;
    bool opening;
    bool native64;
    unsigned opening_bank;
    unsigned opening_pass;
    uint32_t rate;
    struct s40_peq_config requested;
    struct s40_peq_config staged;
    struct s40_peq_bank bank[S40_PEQ_BANKS];
    unsigned active;
    unsigned fade;
    uint32_t frames_processed;
    uint32_t crossfades_completed;
    uint32_t hardware_jobs;
    uint32_t hardware_failures;
    uint32_t max_input_frames;
#ifdef S40_AUDIO_TRACE
    uint32_t peak_us;
    uint32_t frame_peak_us;
    uint32_t late_blocks;
    uint32_t clock_errors;
    uint32_t measured_blocks;
    s40_eq_pcm_diag_t pcm_in;
    s40_eq_pcm_diag_t pcm_out;
#endif
    s40_dac_queue_diag_t dac_before;
    s40_dac_queue_diag_t dac_after;
    int32_t input[S40_PEQ_SAMPLES] __attribute__((aligned(32)));
    int32_t scratch[S40_PEQ_SAMPLES] __attribute__((aligned(32)));
    int32_t output[2][S40_PEQ_SAMPLES] __attribute__((aligned(32)));
};

extern struct s40_peq_state g_peq;


bool s40_peq_close_bank(struct s40_peq_bank *bank);
bool s40_peq_open_bank(unsigned index, const struct s40_peq_config *cfg);
bool s40_peq_open_for_rate(uint32_t rate);
bool s40_peq_run_bank(unsigned index, unsigned bytes);
int s40_peq_enable_native64(void);
struct s40_peq_job_timing {
    unsigned jobs;
    uint32_t dma_us;
    uint32_t completion_us;
};
void s40_peq_process_frame(struct stream_frame *frame, bool balance,
                           struct s40_peq_job_timing *worker);
bool s40_peq_worker_offer(struct stream_iport *iport, struct stream_note *note);
void s40_peq_worker_publish(struct stream_iport *iport, struct stream_note *note);
void s40_peq_worker_stop(struct stream_iport *iport);
void s40_peq_worker_bind(struct jlstream *stream);
void s40_peq_worker_unbind(struct jlstream *stream);

/* Called with the PEQ mutex held; hooks execute in the SDK scheduler/IRQ. */
void s40_eq_profile_frame_begin(s40_eq_frame_timing_t *frame);
void s40_eq_profile_frame_end(void);
bool s40_eq_profile_begin(const void *channel, unsigned bands, unsigned frames, bool bench);
void s40_eq_profile_end(const void *channel, bool succeeded);
void s40_eq_profile_clear_bench(unsigned bands);
bool s40_eq_profile_read_bench(unsigned bands, s40_eq_profile_t *out);

#endif
