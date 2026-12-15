#ifndef PHON_DSP_LC3_DEC_H
#define PHON_DSP_LC3_DEC_H

/*
 * Freestanding Pure C11 Bluetooth SIG LC3 v1.0 Decoder (7.5 ms / 10 ms)
 *
 * Zero heap allocation inside decode, zero soft-double in hot paths,
 * per-function stack frames <= 512 B (large intermediates reside in
 * caller-provided phon_lc3_scratch_t).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_LC3_MAX_CHANNELS     2u
#define PHON_LC3_MAX_SAMPLES      480u
#define PHON_LC3_MAX_CODED_BINS   400u
#define PHON_LC3_MAX_BANDS        64u
#define PHON_LC3_MAX_OLA          300u /* max (N - Z) = 480 - 180 */
#define PHON_LC3_MAX_FRAME_BYTES  400u /* BT-SIG LC3 v1.0 non-HR max per channel */
#define PHON_LC3_LTPF_X_HIST      12u  /* max L_den (11) + 1 */
#define PHON_LC3_LTPF_Y_HIST      872u /* max pitch_int at 48k (855) + L_inter (6) + guard */
#define PHON_LC3_SNS_NUM_BANDS    16u
#define PHON_LC3_TNS_MAX_FILTERS  2u
#define PHON_LC3_TNS_MAX_ORDER    8u

typedef enum {
    PHON_LC3_OK              = 0,
    PHON_LC3_ERR_ARG         = -1,
    PHON_LC3_ERR_UNSUPPORTED = -2,
    PHON_LC3_ERR_BITSTREAM   = -3,
    PHON_LC3_BFI_CONCEALED   = 1
} phon_lc3_status_t;

typedef struct {
    uint32_t sample_rate_hz; /* 8000, 16000, 24000, 32000, 44100, 48000 */
    uint16_t frame_dms;      /* 75 (7.5 ms) or 100 (10 ms) */
    uint16_t frame_bytes;    /* coded bytes per channel (20..400); 0 = compute from bitrate */
    uint32_t bitrate_bps;    /* total stream bitrate (used when frame_bytes == 0) */
    uint8_t  channels;       /* 1 or 2 */
    uint8_t  fade_in_ms;     /* post-PLC recovery ramp duration (default 10 ms) */
} phon_lc3_cfg_t;

typedef struct {
    float    ola[PHON_LC3_MAX_OLA];
    int16_t  prev_spec_q15[PHON_LC3_MAX_CODED_BINS];
    float    prev_spec_scale;
    float    ltpf_x_hist[PHON_LC3_LTPF_X_HIST];
    int16_t  ltpf_y_hist[PHON_LC3_LTPF_Y_HIST];
    uint16_t prev_ltpf_pitch_int;
    uint8_t  prev_ltpf_pitch_fr;
    uint8_t  prev_ltpf_active;
    uint8_t  prev_ltpf_gain_ind;
    uint16_t plc_seed;
    uint16_t plc_loss_count;
    float    plc_att;
    float    recovery_gain;
    float    recovery_step;
} phon_lc3_ch_t;

typedef struct {
    uint32_t sample_rate_hz;
    uint16_t frame_dms;
    uint16_t frame_bytes; /* per channel */
    uint16_t n_samples;   /* N: 60..480 */
    uint16_t ne_bins;     /* NE: coded spectral lines (60..400) */
    uint16_t z_zeros;     /* Z: window zero margin (14..180) */
    uint16_t n_bands;     /* Nb: SNS bands (60 or 64) */
    uint8_t  sr_idx;      /* 0..4 (8/16/24/32/48k) */
    uint8_t  dms_idx;     /* 0=7.5ms, 1=10ms */
    uint8_t  channels;
    uint8_t  initialized;
    uint32_t fade_in_ms;
    phon_lc3_ch_t ch[PHON_LC3_MAX_CHANNELS];
} phon_lc3_dec_t;

typedef struct {
    float   spec[PHON_LC3_MAX_SAMPLES];
    union {
        float   pcm_f[PHON_LC3_MAX_SAMPLES];
        int32_t qspec[PHON_LC3_MAX_CODED_BINS];
    } u_pcm;
    union {
        float td_buf[PHON_LC3_MAX_SAMPLES * 2u];
        struct {
            float re[PHON_LC3_MAX_SAMPLES / 2u];
            float im[PHON_LC3_MAX_SAMPLES / 2u];
            float tmp_re[PHON_LC3_MAX_SAMPLES / 2u];
            float tmp_im[PHON_LC3_MAX_SAMPLES / 2u];
        } fft;
        struct {
            int32_t qspec[PHON_LC3_MAX_CODED_BINS];
            uint8_t save_lev[PHON_LC3_MAX_CODED_BINS / 2u];
        } dec_ac;
        struct {
            float y_out[PHON_LC3_MAX_SAMPLES];
            float z_tmp[PHON_LC3_MAX_SAMPLES / 4u];
        } ltpf;
        struct {
            uint8_t res_bits[PHON_LC3_MAX_CODED_BINS];
            uint8_t lsb_bits[PHON_LC3_MAX_CODED_BINS * 2u];
        } enc_bits;
    } u_work;
    float   scf[PHON_LC3_MAX_BANDS];
    float   sns_scf[PHON_LC3_SNS_NUM_BANDS];
    uint8_t tns_active[PHON_LC3_TNS_MAX_FILTERS];
    uint8_t tns_order[PHON_LC3_TNS_MAX_FILTERS];
    int8_t  tns_rc_idx[PHON_LC3_TNS_MAX_FILTERS][PHON_LC3_TNS_MAX_ORDER];
    float   tns_rc[PHON_LC3_TNS_MAX_FILTERS][PHON_LC3_TNS_MAX_ORDER];
} phon_lc3_scratch_t;

size_t phon_lc3_dec_state_size(void);
size_t phon_lc3_dec_scratch_size(void);

int phon_lc3_dec_init(phon_lc3_dec_t *dec, const phon_lc3_cfg_t *cfg);
void phon_lc3_dec_reset(phon_lc3_dec_t *dec);
int phon_lc3_dec_set_frame_bytes(phon_lc3_dec_t *dec, uint16_t per_ch_bytes);

/* Decode one multi-channel LC3 frame (pass NULL / 0 bytes for BFI PLC). */
int phon_lc3_dec_frame_i16(phon_lc3_dec_t *dec,
                           phon_lc3_scratch_t *scratch,
                           const uint8_t *frame_bytes,
                           size_t total_len,
                           int16_t *out_interleaved_pcm);

int phon_lc3_dec_frame_q23(phon_lc3_dec_t *dec,
                           phon_lc3_scratch_t *scratch,
                           const uint8_t *frame_bytes,
                           size_t total_len,
                           int32_t *out_interleaved_q23);

/* Exposed mathematical building blocks for deterministic verification & unit tests. */
void phon_lc3_imdct_block(const float *spec, uint8_t dms_idx, uint8_t sr_idx,
                          float *ola_state, float *out_pcm, phon_lc3_scratch_t *scratch);
void phon_lc3_mdct_block(const float *in_pcm, uint8_t dms_idx, uint8_t sr_idx,
                         float *ola_state, float *out_spec, phon_lc3_scratch_t *scratch);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_LC3_DEC_H */
