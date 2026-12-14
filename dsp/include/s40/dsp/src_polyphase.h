#ifndef S40_DSP_SRC_POLYPHASE_H
#define S40_DSP_SRC_POLYPHASE_H

/*
 * R2b Pure C11 Windowed-Sinc Polyphase Sample Rate Converter (with drift_ppm)
 *
 * Converts arbitrary PCM sample rates (8000..96000 Hz) to target rate (48000 Hz)
 * using a 12-tap x 64-phase Blackman-Harris windowed sinc kernel with linear
 * sub-phase interpolation.
 *   - Zero heap, zero soft-double, stack <= 256 B
 *   - Dynamic drift_ppm [-2000, +2000] trim for BT/LE Audio/UAC clock sync
 */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define S40_SRC_TAPS        16u
#define S40_SRC_PHASES      64u
#define S40_SRC_MAX_CH      2u
#define S40_SRC_MAX_DRIFT_PPM 2000.0f

typedef struct {
    float    hist[S40_SRC_MAX_CH][S40_SRC_TAPS];
    uint32_t in_rate_hz;
    uint32_t out_rate_hz;
    uint8_t  channels;
    float    phase_acc;    /* fractional input sample position in [0, 1) */
    float    base_step;    /* in_rate / out_rate */
    float    drift_ppm;    /* dynamic clock trim (-2000 .. +2000 ppm) */
    float    cutoff_ratio; /* anti-aliasing low-pass ratio <= 1.0f */
    uint8_t  initialized;
} s40_src_polyphase_t;

int s40_src_init(s40_src_polyphase_t *src, uint32_t in_rate_hz,
                 uint32_t out_rate_hz, uint8_t channels);
void s40_src_reset(s40_src_polyphase_t *src);
int s40_src_set_rates(s40_src_polyphase_t *src, uint32_t in_rate_hz, uint32_t out_rate_hz);
void s40_src_set_drift_ppm(s40_src_polyphase_t *src, float drift_ppm);

/* Process interleaved float PCM in_frames -> up to max_out_frames.
 * Returns number of output frames written, or negative error code. */
int s40_src_process_f32(s40_src_polyphase_t *src,
                        const float *in_pcm, size_t in_frames,
                        float *out_pcm, size_t max_out_frames);

/* Q23 (int32_t scaled by 2^23) convenience wrapper for embedded br50 pipelines. */
int s40_src_process_q23(s40_src_polyphase_t *src,
                        const int32_t *in_q23, size_t in_frames,
                        int32_t *out_q23, size_t max_out_frames);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_SRC_POLYPHASE_H */
