#ifndef PHON_DSP_LC3_INTERNAL_H
#define PHON_DSP_LC3_INTERNAL_H

/*
 * dsp/src/lc3_internal.h
 *
 * Shared internal constants and helper declarations for LC3 v1.0 decoder & encoder.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/dsp/lc3_dec.h"

#if defined(__GNUC__) || defined(__clang__)
#define PHON_LC3_NOINLINE __attribute__((noinline))
#define PHON_LC3_INLINE   static inline __attribute__((always_inline))
#else
#define PHON_LC3_NOINLINE
#define PHON_LC3_INLINE   static inline
#endif

#define PHON_LC3_SNS_SUBMODE_REG      0u
#define PHON_LC3_SNS_SUBMODE_REG_LF   1u
#define PHON_LC3_SNS_SUBMODE_OUT_NEAR 2u
#define PHON_LC3_SNS_SUBMODE_OUT_FAR  3u

#define PHON_LC3_SNS_MPVQ_REG_SZ      2390004u  /* N=10, K=10 half-pyramid count */
#define PHON_LC3_SNS_MPVQ_NEAR_SZ     15158272u /* N=16, K=8 half-pyramid count */
#define PHON_LC3_SNS_MPVQ_FAR_SZ      774912u   /* N=16, K=6 half-pyramid count */
#define PHON_LC3_SNS_JOINT_MSB0_MAX   33460056u /* 14 * 2390004 */
#define PHON_LC3_SNS_JOINT_MSB1_MAX   16708096u /* 15158272 + 2 * 774912 */

/* Normative BT-SIG LC3 v1.0 / ETSI TS 103 634 tables (lc3_tables.c) */
extern const uint16_t phon_lc3_n_samples[2][5];
extern const uint16_t phon_lc3_ne_bins[2][5];
extern const uint16_t phon_lc3_z_zeros[2][5];
extern const uint8_t  phon_lc3_num_bands[2][5];
extern const uint8_t  phon_lc3_nbits_bw[5];
extern const uint8_t  phon_lc3_nbits_lastnz[2][5];
extern const uint16_t phon_lc3_band_offsets[2][5][65];
extern const uint8_t  phon_lc3_bw_start[2][4][4];
extern const uint8_t  phon_lc3_bw_stop[2][4][4];
extern const int16_t *const phon_lc3_mdct_win_q14[2][5];

extern const float    phon_lc3_sns_lfcb[32][8];
extern const float    phon_lc3_sns_hfcb[32][8];
extern const float    phon_lc3_sns_gains[4][8];
extern const uint32_t phon_lc3_mpvq_offsets[16][11];

extern const uint16_t phon_lc3_ac_tns_order_cf[2][9];
extern const uint16_t phon_lc3_ac_tns_coef_cf[8][18];
extern const float    phon_lc3_tns_qpts[17];
extern const float    phon_lc3_tns_lagw[9];

extern const uint8_t  phon_lc3_ac_spec_lookup[4096];
extern const uint16_t phon_lc3_ac_spec_cumfreq[64][18];

extern const float *const phon_lc3_ltpf_num[5];
extern const float *const phon_lc3_ltpf_den[5];

/* Shared parameter & math helpers (lc3_common.c) */
int phon_lc3_resolve_params(const phon_lc3_cfg_t *cfg,
                            uint8_t *out_sr_idx, uint8_t *out_dms_idx,
                            uint16_t *out_n, uint16_t *out_ne,
                            uint16_t *out_z, uint16_t *out_nb,
                            uint16_t *out_fbytes);

int32_t phon_lc3_gg_off(uint32_t nbits, uint8_t sr_idx);
uint32_t phon_lc3_rate_flag(uint32_t nbits, uint8_t sr_idx);
uint8_t phon_lc3_mode_flag(uint32_t nbits, uint8_t sr_idx);
uint8_t phon_lc3_tns_lpc_weighting(uint32_t nbits, uint8_t dms_idx);
uint16_t phon_lc3_bw_stop_bin(uint8_t dms_idx, uint8_t p_bw);
void phon_lc3_tns_bands(uint8_t dms_idx, uint8_t p_bw,
                        uint8_t *num_filters,
                        uint16_t start_freq[2], uint16_t stop_freq[2]);
void phon_lc3_tns_subbands(uint8_t dms_idx, uint8_t p_bw, uint8_t f,
                           uint16_t sub_start[3], uint16_t sub_stop[3]);

/* Orthogonalized 16-pt DCT-II (analysis) and IDCT-II (synthesis) */
void phon_lc3_dct16_fwd(const float in[16], float out[16]);
void phon_lc3_dct16_inv(const float in[16], float out[16]);

/* MPVQ combinatorial index / de-index */
void phon_lc3_mpvq_deindex(uint8_t dim, uint8_t k_pulses, uint8_t ls_ind,
                           uint32_t idx, int16_t *out_vec);
uint32_t phon_lc3_mpvq_index(const int16_t *vec, uint8_t dim, uint8_t *out_ls_ind);

/* SNS synthesis: reconstruct 16 log-domain scf -> Nb linear scale factors */
void phon_lc3_sns_reconstruct_16(uint8_t ind_lf, uint8_t ind_hf,
                                 uint8_t shape_j, uint8_t gain_i,
                                 uint8_t ls_a, uint32_t idx_a,
                                 uint8_t ls_b, int32_t idx_b,
                                 float out_scf16[16]);
void phon_lc3_sns_interpolate_scf(const float scf16[16], uint16_t n_bands,
                                  bool invert, float *out_lin_scf);

/* Pure-float math helpers (zero soft-double) */
float phon_lc3_exp2f(float x);
float phon_lc3_pow10f(float x);
float phon_lc3_log2f(float x);
float phon_lc3_log10f(float x);

/* Fast pure-float floor(log2(x)) for 24-bit positive integers */
uint32_t phon_lc3_floor_log2_u32(uint32_t x);

#endif /* PHON_DSP_LC3_INTERNAL_H */
