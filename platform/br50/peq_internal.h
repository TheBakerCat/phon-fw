#ifndef PHON_BR50_PEQ_INTERNAL_H
#define PHON_BR50_PEQ_INTERNAL_H

#include "phon/hal/audio_hw.h"
#include "phon/hal/types.h"
#include "app_config.h"
#include "system/includes.h"
#include "effects/audio_eq.h"
#include "jlstream.h"
#include "phon/hal/audio_profile.h"

#define PHON_PEQ_NODE_UUID 0x5346u
#define PHON_PEQ_SECTIONS 32u
#define PHON_PEQ_TOTAL_SECTIONS (2u * PHON_PEQ_SECTIONS)
#define PHON_PEQ_FRAMES 64u
#define PHON_PEQ_BLOCK_FRAMES 256u
#define PHON_PEQ_SAMPLES (PHON_PEQ_BLOCK_FRAMES * 2u)
#define PHON_PEQ_BANKS 2u

struct phon_peq_config {
    float coeff[2][PHON_PEQ_TOTAL_SECTIONS][5] __attribute__((aligned(32)));
    float gain[2];
    uint32_t rate;
    uint32_t generation;
    uint8_t sections[2];
    bool factory;
};

struct phon_peq_bank {
    struct phon_peq_config config;
    struct audio_eq *eq[2];
};

struct phon_peq_state {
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
    uint8_t channels;
    struct phon_peq_config requested;
    struct phon_peq_config staged;
    struct phon_peq_bank bank[PHON_PEQ_BANKS];
    unsigned active;
    unsigned fade;
    uint32_t frames_processed;
    uint32_t crossfades_completed;
    uint32_t hardware_jobs;
    uint32_t hardware_failures;
    uint32_t max_input_frames;
#ifdef PHON_AUDIO_TRACE
    uint32_t peak_us;
    uint32_t frame_peak_us;
    uint32_t late_blocks;
    uint32_t clock_errors;
    uint32_t measured_blocks;
    phon_eq_pcm_diag_t pcm_in;
    phon_eq_pcm_diag_t pcm_out;
#endif
    phon_dac_queue_diag_t dac_before;
    phon_dac_queue_diag_t dac_after;
    int32_t input[PHON_PEQ_SAMPLES] __attribute__((aligned(32)));
    int32_t scratch[PHON_PEQ_SAMPLES] __attribute__((aligned(32)));
    int32_t output[2][PHON_PEQ_SAMPLES] __attribute__((aligned(32)));
};

extern struct phon_peq_state g_peq;


bool phon_peq_close_bank(struct phon_peq_bank *bank);
bool phon_peq_open_bank(unsigned index, const struct phon_peq_config *cfg);
bool phon_peq_open_for_rate(uint32_t rate);
bool phon_peq_run_bank(unsigned index, unsigned bytes);
int phon_peq_enable_native64(void);
struct phon_peq_job_timing {
    unsigned jobs;
    uint32_t dma_us;
    uint32_t completion_us;
};
void phon_peq_process_frame(struct stream_frame *frame, bool balance,
                           struct phon_peq_job_timing *worker);
bool phon_peq_worker_offer(struct stream_iport *iport, struct stream_note *note);
void phon_peq_worker_publish(struct stream_iport *iport, struct stream_note *note);
void phon_peq_worker_stop(struct stream_iport *iport);
void phon_peq_worker_bind(struct jlstream *stream);
void phon_peq_worker_unbind(struct jlstream *stream);

/* Called with the PEQ mutex held; hooks execute in the SDK scheduler/IRQ. */
void phon_eq_profile_frame_begin(phon_eq_frame_timing_t *frame);
void phon_eq_profile_frame_end(void);
bool phon_eq_profile_begin(const void *channel, unsigned bands, unsigned frames, bool bench);
void phon_eq_profile_end(const void *channel, bool succeeded);
void phon_eq_profile_clear_bench(unsigned bands);
bool phon_eq_profile_read_bench(unsigned bands, phon_eq_profile_t *out);

#endif
