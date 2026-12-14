#ifndef PHON_DSP_IR_LOADER_H
#define PHON_DSP_IR_LOADER_H

/*
 * Streaming Chunked .WAV / .IRS & Raw PCM Impulse Response Loader (C4)
 *
 * Pure freestanding C11 (zero <math.h>, zero HAL macros, zero heap, zero static .bss):
 *   - Supports RIFF/WAVE (.wav / .irs) with PCM16, PCM24, IEEE float32, and
 *     WAVE_FORMAT_EXTENSIBLE (skipping arbitrary metadata chunks: LIST/JUNK/fact/etc.)
 *   - Also supports headerless interleaved PCM16 / PCM24 / float32 streams (for GATT 0x16)
 *   - Decodes up to 1024 taps/channel in arbitrary chunk sizes (even 1 byte at a time)
 *   - Automatic mono -> stereo promotion when out_r != NULL
 *   - Stereo-linked RMS/L2 energy normalization with L1 DAC-overload guard
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_IR_ERR_ARG         (-22)
#define PHON_IR_ERR_FORMAT      (-2)
#define PHON_IR_ERR_UNSUPPORTED (-95)
#define PHON_IR_ERR_EMPTY       (-61)

#define PHON_IR_MAX_TAPS        1024u

typedef enum {
    PHON_IR_SAMPLE_PCM16 = 0,
    PHON_IR_SAMPLE_PCM24 = 1,
    PHON_IR_SAMPLE_F32   = 2
} phon_ir_sample_fmt_t;

typedef struct {
    uint32_t            sample_rate_hz;
    uint16_t            loaded_taps;
    uint8_t             source_channels; /* 1 (mono, promoted) or 2 (stereo) */
    uint8_t             sample_fmt;      /* phon_ir_sample_fmt_t */
    float               rms_before;      /* Max-channel L2 norm before normalization */
    float               applied_scale;   /* Normalization scale applied (1.0 if disabled) */
} phon_ir_info_t;

typedef struct {
    float   *out_l;
    float   *out_r;          /* Optional; if non-NULL, mono sources are copied to out_r */
    uint16_t max_taps;       /* 1 .. PHON_IR_MAX_TAPS */
    uint16_t loaded_taps;
    uint8_t  state;          /* Internal streaming parser state */
    uint8_t  source_channels;
    uint8_t  sample_fmt;     /* phon_ir_sample_fmt_t */
    uint8_t  bytes_per_sample;
    uint8_t  frame_bytes;
    uint8_t  fmt_seen;
    uint8_t  data_seen;
    uint8_t  pad_byte;
    uint8_t  hdr_pos;
    uint8_t  hdr_buf[40];    /* Staging for RIFF/chunk/fmt headers or partial sample frame */
    uint32_t sample_rate_hz;
    uint32_t chunk_rem;
} phon_ir_loader_t;

/* Initialize streaming .wav / .irs RIFF parser */
int phon_ir_loader_init_wav(phon_ir_loader_t *ld,
                           float *out_l,
                           float *out_r,
                           uint16_t max_taps);

/* Initialize streaming raw interleaved PCM parser (e.g. GATT 0x16 fmt=0 int16_le) */
int phon_ir_loader_init_pcm(phon_ir_loader_t *ld,
                           phon_ir_sample_fmt_t fmt,
                           uint8_t channels,
                           uint32_t sample_rate_hz,
                           float *out_l,
                           float *out_r,
                           uint16_t max_taps);

/* Feed an arbitrary byte chunk (returns 0 on success, negative error on bad header) */
int phon_ir_loader_feed(phon_ir_loader_t *ld, const uint8_t *data, size_t len);

/*
 * Finalize stream, apply mono->stereo promotion and optional RMS/L2 normalization
 * (normalize=true scales max-channel L2 norm to target_db [typically 0.0 dB],
 *  clamped by an L1 DAC-overload guard of +12 dB).
 */
int phon_ir_loader_finish(phon_ir_loader_t *ld,
                         bool normalize,
                         float target_db,
                         phon_ir_info_t *out_info);

/* Standalone stereo-linked RMS/L2 + L1-guard normalizer */
float phon_ir_normalize_stereo(float *ir_l,
                              float *ir_r,
                              uint16_t num_taps,
                              float target_db,
                              float *out_l2_before);

/* Convenience one-shot wrapper for a complete in-memory .wav / .irs buffer */
int phon_ir_load_wav_buffer(const uint8_t *wav_data,
                           size_t wav_len,
                           float *out_l,
                           float *out_r,
                           uint16_t max_taps,
                           bool normalize,
                           float target_db,
                           phon_ir_info_t *out_info);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_IR_LOADER_H */
