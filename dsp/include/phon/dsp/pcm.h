#ifndef PHON_DSP_PCM_H
#define PHON_DSP_PCM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Interleaved stereo, signed Q23 samples in int32_t containers. */
#define PHON_PCM_Q23_MAX 8388607
#define PHON_PCM_GAIN_ONE 65536u
#define PHON_PCM_GAIN_MAX (4u * PHON_PCM_GAIN_ONE)

/* Apply two Q16 gains, mix, and hard-limit to +/- ceiling. b may be NULL
 * only when gain_b is zero. out may be identical to a or b. */
int phon_pcm_mix_q23(int32_t *out, const int32_t *a, const int32_t *b,
                    size_t frames, uint32_t gain_a, uint32_t gain_b, int32_t ceiling);

/* Linear interpolation: useful for bounded cue conversion, but has no
 * anti-alias filter and is not a production downsampler for arbitrary audio. */
typedef struct {
    uint32_t input_rate;
    uint32_t output_rate;
    uint32_t phase;
    int32_t previous[2];
    bool have_previous;
    bool finishing;
    bool finished;
} phon_pcm_src_t;

int phon_pcm_src_init(phon_pcm_src_t *src, uint32_t input_rate, uint32_t output_rate);

/* Reports consumed/produced frames. Output must not overlap input. If the
 * next input interval cannot fit completely in output, it is not consumed.
 * For forward progress provide at least ceil(output_rate/input_rate) frames. */
int phon_pcm_src_process(phon_pcm_src_t *src, const int32_t *input, size_t input_frames,
                        size_t *consumed, int32_t *output, size_t output_capacity,
                        size_t *produced);

/* Repeat the last sample through the final input interval. Call until done;
 * the total output is ceil(total_input_frames * output_rate / input_rate). */
int phon_pcm_src_finish(phon_pcm_src_t *src, int32_t *output, size_t output_capacity,
                       size_t *produced, bool *done);

/* 79-tap linear-phase half-band FIR for stereo 96 kHz -> 48 kHz. The causal
 * filter has 39 input frames of delay and starts with zero-valued history.
 * Nominal response is flat through 20 kHz and attenuates the alias band from
 * 28 kHz. Samples and outputs use the same signed Q23 format as the mixer. */
#define PHON_PCM_DECIMATE_2_TAPS 79u
#define PHON_PCM_DECIMATE_2_DELAY_INPUT_FRAMES 39u
typedef struct {
    int32_t history[PHON_PCM_DECIMATE_2_TAPS][2];
    uint8_t position;
    uint8_t phase;
    uint8_t tail_remaining;
    bool have_input;
    bool finishing;
    bool finished;
} phon_pcm_decimate_2_t;

int phon_pcm_decimate_2_init(phon_pcm_decimate_2_t *src);

/* Input and output must not overlap. Each consumed input frame is either
 * retained in the bounded history or emitted exactly once. When an output
 * frame is due and the output is full, input consumption stops before it. */
int phon_pcm_decimate_2_process(phon_pcm_decimate_2_t *src,
                               const int32_t *input, size_t input_frames, size_t *consumed,
                               int32_t *output, size_t output_capacity, size_t *produced);

/* Emit the 78-input-frame FIR tail with zero input. Call until done. For N
 * input frames the total output, including the tail, is ceil(N/2)+39. Empty
 * input has an empty tail. No input may be submitted after finish is called. */
int phon_pcm_decimate_2_finish(phon_pcm_decimate_2_t *src, int32_t *output,
                              size_t output_capacity, size_t *produced, bool *done);

/* Odd-symmetric C1 Q23 headroom soft-clipper: identity for |x| <= knee,
 * smooth rational compression from [knee, ceiling+margin] into [knee, ceiling].
 * out may equal in. out_clipped counts samples with |in| > knee (may be NULL). */
int phon_pcm_soft_clip_q23(int32_t *out, const int32_t *in, size_t frames,
                          int32_t knee, int32_t ceiling, size_t *out_clipped);

/* Standalone PCM boundary queue & clock-drift accounting. */
typedef struct {
    uint32_t nominal_rate_hz;
    uint32_t target_level_frames;
    uint32_t max_level_frames;
    uint32_t queued_frames;
    uint32_t min_level_frames;
    uint32_t peak_level_frames;
    uint64_t produced_frames;
    uint64_t consumed_frames;
    uint32_t underruns;
    uint32_t overruns;
    int32_t  drift_ppm;
} phon_pcm_drift_t;

int phon_pcm_drift_init(phon_pcm_drift_t *d, uint32_t nominal_rate_hz,
                       uint32_t target_level_frames, uint32_t max_level_frames);
int phon_pcm_drift_account(phon_pcm_drift_t *d, size_t pushed_frames,
                          size_t popped_frames, int32_t *out_trim_ppm);

/* Unified PCM boundary pipeline: optional 96->48 kHz Q30 half-band FIR +
 * Q23 mixing + headroom soft-clipping + queue/drift accounting. */
typedef struct {
    bool                 decimate_96_to_48;
    phon_pcm_decimate_2_t decim;
    phon_pcm_drift_t      drift;
    int32_t              knee;
    int32_t              ceiling;
    uint64_t             clipped_samples;
} phon_pcm_boundary_t;

int phon_pcm_boundary_init(phon_pcm_boundary_t *b, bool decimate_96_to_48,
                          uint32_t out_rate_hz, uint32_t target_level_frames,
                          uint32_t max_level_frames, int32_t knee, int32_t ceiling);
int phon_pcm_boundary_process(phon_pcm_boundary_t *b,
                             const int32_t *a, size_t a_frames, uint32_t gain_a,
                             const int32_t *b_aux, uint32_t gain_b,
                             size_t *out_consumed,
                             int32_t *out, size_t out_capacity, size_t *out_produced,
                             size_t dac_popped_frames);

#endif
