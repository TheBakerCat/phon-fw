#ifndef PHON_DSP_LC3_ENC_H
#define PHON_DSP_LC3_ENC_H

/*
 * Freestanding Pure C11 Bluetooth SIG LC3 v1.0 Encoder (7.5 ms / 10 ms)
 *
 * Zero heap allocation inside encode, zero soft-double in hot paths,
 * per-function stack frames <= 512 B (large intermediates reside in
 * caller-provided phon_lc3_enc_scratch_t).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/dsp/lc3_dec.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float   mdct_mem[PHON_LC3_MAX_OLA];
    float   att_hp_mem[2];
    float   att_en_prev;
    float   gg_bit_offset;
    int32_t prev_nbits_spec;
    int32_t prev_nbits_est;
    int8_t  att_pos_prev;
} phon_lc3_enc_ch_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint16_t frame_dms;
    uint16_t frame_bytes; /* coded bytes per channel (20..400) */
    uint16_t n_samples;   /* N: 60..480 */
    uint16_t ne_bins;     /* NE: coded spectral lines (60..400) */
    uint16_t z_zeros;     /* Z: window zero margin (14..180) */
    uint16_t n_bands;     /* Nb: SNS bands (60 or 64) */
    uint8_t  sr_idx;      /* 0..4 (8/16/24/32/48k) */
    uint8_t  dms_idx;     /* 0=7.5ms, 1=10ms */
    uint8_t  channels;
    uint8_t  initialized;
    phon_lc3_enc_ch_t ch[PHON_LC3_MAX_CHANNELS];
} phon_lc3_enc_t;

typedef struct {
    phon_lc3_scratch_t common;
    float   in_pcm[PHON_LC3_MAX_SAMPLES];
    float   orig_spec[PHON_LC3_MAX_CODED_BINS];
    float   band_en[PHON_LC3_MAX_BANDS];
    float   sns_target[PHON_LC3_SNS_NUM_BANDS];
    float   sns_rot[PHON_LC3_SNS_NUM_BANDS];
    float   sns_q[PHON_LC3_SNS_NUM_BANDS];
    uint8_t res_bits[PHON_LC3_MAX_CODED_BINS];
    uint8_t lsb_bits[PHON_LC3_MAX_CODED_BINS * 2u];
    uint8_t tns_num_filters;
} phon_lc3_enc_scratch_t;

size_t phon_lc3_enc_state_size(void);
size_t phon_lc3_enc_scratch_size(void);

int phon_lc3_enc_init(phon_lc3_enc_t *enc, const phon_lc3_cfg_t *cfg);
void phon_lc3_enc_reset(phon_lc3_enc_t *enc);
int phon_lc3_enc_set_frame_bytes(phon_lc3_enc_t *enc, uint16_t per_ch_bytes);

/* Encode one multi-channel LC3 frame into out_bytes (must hold frame_bytes * channels). */
int phon_lc3_enc_frame_i16(phon_lc3_enc_t *enc,
                           phon_lc3_enc_scratch_t *scratch,
                           const int16_t *in_interleaved_pcm,
                           uint8_t *out_bytes,
                           size_t out_cap);

int phon_lc3_enc_frame_q23(phon_lc3_enc_t *enc,
                           phon_lc3_enc_scratch_t *scratch,
                           const int32_t *in_interleaved_q23,
                           uint8_t *out_bytes,
                           size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_LC3_ENC_H */
