/*
 * dsp/src/lc3_dec.c
 *
 * Freestanding Pure C11 Bluetooth SIG LC3 v1.0 Decoder (7.5 ms / 10 ms).
 *
 * Implements the full BT-SIG LC3 v1.0 / ETSI TS 103 634 non-HR decode pipeline:
 *   1. Backward side-info reader (P_bw, lastnz, lsbMode, gg_ind, tns_active,
 *      pitch_present, 38-bit SNS VQ, ltpf_data, nf_ind)
 *   2. 24-bit arithmetic range decoder (TNS order/coefs + 2-tuple spectral symbols
 *      with 2-line neighborhood context, bit-plane escape, signs, and residual/LSB bits)
 *   3. Noise filling (exact symmetric k +/- NF_width zero-window rule) + global gain
 *   4. TNS all-pole synthesis lattice (with state carry f=0 -> f=1)
 *   5. SNS 2-stage reconstruction (LFCB/HFCB + MPVQ + IDCT-16 + band interpolation)
 *   6. Asymmetric low-delay IMDCT + Z-offset OLA
 *   7. Polyphase LTPF postfilter with 5-case 2.5 ms transition crossfade
 *   8. BFI Packet Loss Concealment + smooth fade-in recovery
 *
 * Zero heap allocation, zero soft-double in hot paths, <= 512 B stack frames.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "lc3_internal.h"
#include "dsp_math.h"

#include <string.h>

/* ---------------- Pure float PCM conversion helpers ---------------- */

PHON_LC3_INLINE int16_t f32_to_i16(float x)
{
    if (x > 32767.0f)  { return 32767; }
    if (x < -32768.0f) { return -32768; }
    return (x >= 0.0f) ? (int16_t)(x + 0.5f) : (int16_t)(x - 0.5f);
}

static inline int32_t f32_to_q23_from_pcm16(float x16)
{
    const float v = x16 * 256.0f;
    if (v > 8388607.0f)  { return 8388607; }
    if (v < -8388608.0f) { return -8388608; }
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

/* ---------------- Backward Bitstream Reader (End -> Front, LSB-first) ---------------- */

typedef struct {
    const uint8_t *buf;
    int32_t        bp_side;   /* current byte index from end down to 0 */
    uint8_t        mask_side; /* 0x01 -> 0x02 -> ... -> 0x80 */
    uint32_t       bits_read;
    uint32_t       total_bits;
    bool           bec;
} lc3_side_rd_t;

static void side_rd_init(lc3_side_rd_t *rd, const uint8_t *buf, uint16_t nbytes)
{
    rd->buf        = buf;
    rd->bp_side    = (int32_t)nbytes - 1;
    rd->mask_side  = 1u;
    rd->bits_read  = 0u;
    rd->total_bits = (uint32_t)nbytes * 8u;
    rd->bec        = false;
}

PHON_LC3_INLINE uint32_t side_rd_bit(lc3_side_rd_t *rd)
{
    if (rd->bits_read >= rd->total_bits || rd->bp_side < 0) {
        rd->bec = true;
        return 0u;
    }
    const uint32_t bit = ((rd->buf[rd->bp_side] & rd->mask_side) != 0u) ? 1u : 0u;
    if (rd->mask_side == 0x80u) {
        rd->mask_side = 1u;
        rd->bp_side--;
    } else {
        rd->mask_side = (uint8_t)(rd->mask_side << 1u);
    }
    rd->bits_read++;
    return bit;
}

PHON_LC3_INLINE uint32_t side_rd_uint(lc3_side_rd_t *rd, uint8_t nbits)
{
    uint32_t v = 0u;
    for (uint8_t i = 0u; i < nbits; ++i) {
        v |= (side_rd_bit(rd) << i);
    }
    return v;
}

/* ---------------- 24-Bit Forward Arithmetic Range Decoder ---------------- */

typedef struct {
    const uint8_t *buf;
    uint16_t       nbytes;
    uint16_t       bp;
    uint32_t       low;
    uint32_t       range;
    bool           bec;
} lc3_ac_dec_t;

static void ac_dec_init(lc3_ac_dec_t *ac, const uint8_t *buf, uint16_t nbytes)
{
    ac->buf    = buf;
    ac->nbytes = nbytes;
    ac->bp     = 3u;
    ac->range  = 0x00ffffffu;
    ac->low    = ((uint32_t)buf[0] << 16u) | ((uint32_t)buf[1] << 8u) | (uint32_t)buf[2];
    ac->bec    = false;
}

static uint8_t ac_dec_sym(lc3_ac_dec_t *ac, const uint16_t *cumfreq, uint8_t nsyms)
{
    const uint32_t tmp = ac->range >> 10u;
    if (ac->low >= (tmp << 10u)) {
        ac->bec = true;
        return 0u;
    }
    /* Fast-path val == 0 (most frequent LC3 spectral symbol), else binary search */
    uint8_t val = 0u;
    if (nsyms > 1u && ac->low >= (tmp * (uint32_t)cumfreq[1])) {
        uint8_t lo = 1u;
        uint8_t hi = nsyms;
        while ((uint8_t)(lo + 1u) < hi) {
            const uint8_t mid = (uint8_t)((lo + hi) >> 1u);
            if (ac->low < (tmp * (uint32_t)cumfreq[mid])) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        val = lo;
    }
    const uint32_t cf = (uint32_t)cumfreq[val];
    const uint32_t sf = (uint32_t)cumfreq[val + 1u] - cf;
    ac->low  -= tmp * cf;
    ac->range = tmp * sf;
    while (ac->range < 0x00010000u) {
        const uint32_t next_b = (ac->bp < ac->nbytes) ? (uint32_t)ac->buf[ac->bp] : 0u;
        ac->bp++;
        ac->low   = ((ac->low << 8u) & 0x00ffffffu) | next_b;
        ac->range <<= 8u;
    }
    return val;
}

/* ---------------- TNS Synthesis Lattice ---------------- */

static void lc3_tns_synthesize(float *spec, uint8_t dms_idx, uint8_t p_bw,
                               const uint8_t tns_active[2], const uint8_t tns_order[2],
                               float tns_rc[2][PHON_LC3_TNS_MAX_ORDER])
{
    uint8_t num_filters = 0u;
    uint16_t start_f[2] = { 0u, 0u };
    uint16_t stop_f[2]  = { 0u, 0u };
    phon_lc3_tns_bands(dms_idx, p_bw, &num_filters, start_f, stop_f);

    /* State persists across f = 0 -> f = 1 per ETSI TS 103 634 §5.4.8 */
    float st[PHON_LC3_TNS_MAX_ORDER];
    memset(st, 0, sizeof(st));

    for (uint8_t f = 0u; f < num_filters; ++f) {
        const uint8_t ord = tns_order[f];
        if (tns_active[f] == 0u || ord == 0u || ord > PHON_LC3_TNS_MAX_ORDER) {
            continue;
        }
        const float *rc = tns_rc[f];
        for (uint16_t m = start_f[f]; m < stop_f[f]; ++m) {
            float s = spec[m] - (rc[ord - 1u] * st[ord - 1u]);
            for (int l = (int)ord - 2; l >= 0; --l) {
                s -= rc[l] * st[l];
                st[l + 1] = (rc[l] * s) + st[l];
            }
            st[0] = s;
            spec[m] = s;
        }
    }
}

/* ---------------- LTPF Synthesis Postfilter ---------------- */

static void lc3_ltpf_decode_pitch(uint16_t pitch_idx, uint32_t fs_codec,
                                  uint16_t *out_pint, uint8_t *out_pfr)
{
    uint32_t p_int128 = 0u;
    uint32_t p_fr128  = 0u;
    if (pitch_idx < 380u) {
        p_int128 = 32u + ((uint32_t)pitch_idx >> 2u);
        p_fr128  = (uint32_t)pitch_idx & 3u;
    } else if (pitch_idx < 440u) {
        const uint32_t t = (uint32_t)pitch_idx - 380u;
        p_int128 = 127u + (t >> 1u);
        p_fr128  = (t & 1u) * 2u;
    } else {
        p_int128 = (uint32_t)pitch_idx - 283u;
        p_fr128  = 0u;
    }

    /* Rescale pitch_12k8 * fs_codec / 12800 to quarter-sample grid */
    const uint32_t q128 = (p_int128 * 4u) + p_fr128; /* quarter-samples at 12.8 kHz */
    const uint32_t num  = (q128 * (fs_codec / 100u)) + 64u;
    const uint32_t qfs  = num / 128u;
    *out_pint = (uint16_t)(qfs >> 2u);
    *out_pfr  = (uint8_t)(qfs & 3u);
}

static float lc3_ltpf_gain_from_bits(uint32_t nbits, uint8_t dms_idx, uint8_t sr_idx,
                                     uint8_t *out_gain_ind)
{
    /* t_nbits = nbits (10 ms) or round(nbits * 4 / 3) (7.5 ms) */
    const uint32_t t_nbits = (dms_idx == 0u) ? (((nbits * 4u) + 1u) / 3u) : nbits;
    const uint32_t base = (uint32_t)sr_idx * 80u;
    if (t_nbits < (320u + base)) { *out_gain_ind = 0u; return 0.40f; }
    if (t_nbits < (400u + base)) { *out_gain_ind = 1u; return 0.35f; }
    if (t_nbits < (480u + base)) { *out_gain_ind = 2u; return 0.30f; }
    if (t_nbits < (560u + base)) { *out_gain_ind = 3u; return 0.25f; }
    *out_gain_ind = 0u;
    return 0.0f;
}

static void lc3_ltpf_build_coeffs(uint8_t sr_idx, uint8_t p_fr, uint8_t gain_ind, float gain,
                                  float c_num[12], float c_den[11],
                                  uint8_t *out_l_inter, uint8_t *out_l_num, uint8_t *out_l_den)
{
    static const uint8_t l_inter_tab[5] = { 2u, 2u, 3u, 4u, 6u };
    const uint8_t l_inter = l_inter_tab[sr_idx];
    const uint8_t l_num   = (uint8_t)(2u * l_inter);
    const uint8_t l_den   = (uint8_t)(l_num - 1u);
    const float *num_tab  = phon_lc3_ltpf_num[sr_idx] + ((uint32_t)p_fr * (uint32_t)l_num);
    const float *den_tab  = phon_lc3_ltpf_den[sr_idx] + ((uint32_t)gain_ind * (uint32_t)l_den);
    for (uint8_t i = 0u; i < l_num; ++i) {
        c_num[i] = gain * num_tab[i];
    }
    const float g_den = 0.85f * gain;
    for (uint8_t i = 0u; i < l_den; ++i) {
        c_den[i] = g_den * den_tab[i];
    }
    *out_l_inter = l_inter;
    *out_l_num   = l_num;
    *out_l_den   = l_den;
}

PHON_LC3_INLINE float lc3_ltpf_x_at(const float *x_hist, const float *x_cur, int32_t idx)
{
    if (idx >= 0) {
        return x_cur[idx];
    }
    const int32_t hidx = (int32_t)PHON_LC3_LTPF_X_HIST + idx;
    return (hidx >= 0 && hidx < (int32_t)PHON_LC3_LTPF_X_HIST) ? x_hist[hidx] : 0.0f;
}

PHON_LC3_INLINE float lc3_ltpf_y_at(const int16_t *y_hist, const float *y_cur, int32_t idx)
{
    if (idx >= 0) {
        return y_cur[idx];
    }
    const int32_t hidx = (int32_t)PHON_LC3_LTPF_Y_HIST + idx;
    return (hidx >= 0 && hidx < (int32_t)PHON_LC3_LTPF_Y_HIST) ? (float)y_hist[hidx] : 0.0f;
}

static PHON_LC3_NOINLINE void lc3_ltpf_apply(phon_lc3_ch_t *ch, uint8_t dms_idx, uint8_t sr_idx, uint16_t n,
                           uint32_t nbits, uint8_t active, uint16_t pitch_int, uint8_t pitch_fr,
                           float *pcm_inout, float *y_out, float *z_scratch)
{
    uint8_t gain_ind = 0u;
    float gain = lc3_ltpf_gain_from_bits(nbits, dms_idx, sr_idx, &gain_ind);
    if (active == 0u || gain <= 0.0f || pitch_int < 8u || pitch_int >= (PHON_LC3_LTPF_Y_HIST - 8u)) {
        active = 0u;
        gain = 0.0f;
    }

    const uint8_t prev_act = ch->prev_ltpf_active;
    const uint16_t n_trans = (dms_idx == 0u) ? (uint16_t)(n / 3u) : (uint16_t)(n >> 2u);

    float c_num[12], c_den[11], o_num[12], o_den[11];
    uint8_t l_inter = 2u, l_num = 4u, l_den = 3u;
    if (active != 0u) {
        lc3_ltpf_build_coeffs(sr_idx, pitch_fr, gain_ind, gain,
                              c_num, c_den, &l_inter, &l_num, &l_den);
    }
    if (prev_act != 0u) {
        static const float gain_tbl[4] = { 0.40f, 0.35f, 0.30f, 0.25f };
        const float og = gain_tbl[ch->prev_ltpf_gain_ind & 3u];
        lc3_ltpf_build_coeffs(sr_idx, ch->prev_ltpf_pitch_fr, ch->prev_ltpf_gain_ind, og,
                              o_num, o_den, &l_inter, &l_num, &l_den);
    }

    const float inv_ntrans = (n_trans > 0u) ? (1.0f / (float)n_trans) : 1.0f;
    const bool same_pitch = (prev_act != 0u && active != 0u &&
                             ch->prev_ltpf_pitch_int == pitch_int &&
                             ch->prev_ltpf_pitch_fr == pitch_fr &&
                             ch->prev_ltpf_gain_ind == gain_ind);

    if (prev_act == 0u && active == 0u) {
        memcpy(y_out, pcm_inout, (size_t)n * sizeof(float));
    } else if (prev_act != 0u && active != 0u && !same_pitch) {
        /* Case 5: fade-out old filter into z_scratch[0..n_trans-1], then fade-in new filter */
        for (uint16_t i = 0u; i < n_trans; ++i) {
            const float w_old = (float)(n_trans - i) * inv_ntrans;
            float acc = 0.0f;
            for (uint8_t j = 0u; j < l_den; ++j) {
                acc -= o_den[j] * lc3_ltpf_x_at(ch->ltpf_x_hist, pcm_inout, (int32_t)i - (int32_t)j);
            }
            for (uint8_t j = 0u; j < l_num; ++j) {
                const int32_t yi = (int32_t)i - (int32_t)ch->prev_ltpf_pitch_int + (int32_t)l_inter - 1 - (int32_t)j;
                acc += o_num[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, z_scratch, yi);
            }
            z_scratch[i] = pcm_inout[i] + (w_old * acc);
        }
        for (uint16_t i = 0u; i < n_trans; ++i) {
            const float w_new = (float)i * inv_ntrans;
            float acc = 0.0f;
            for (uint8_t j = 0u; j < l_den; ++j) {
                acc -= c_den[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, z_scratch, (int32_t)i - (int32_t)j);
            }
            for (uint8_t j = 0u; j < l_num; ++j) {
                const int32_t yi = (int32_t)i - (int32_t)pitch_int + (int32_t)l_inter - 1 - (int32_t)j;
                acc += c_num[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, y_out, yi);
            }
            y_out[i] = z_scratch[i] + (w_new * acc);
        }
        for (uint16_t i = n_trans; i < n; ++i) {
            float acc = pcm_inout[i];
            for (uint8_t j = 0u; j < l_den; ++j) {
                acc -= c_den[j] * lc3_ltpf_x_at(ch->ltpf_x_hist, pcm_inout, (int32_t)i - (int32_t)j);
            }
            for (uint8_t j = 0u; j < l_num; ++j) {
                const int32_t yi = (int32_t)i - (int32_t)pitch_int + (int32_t)l_inter - 1 - (int32_t)j;
                acc += c_num[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, y_out, yi);
            }
            y_out[i] = acc;
        }
    } else {
        for (uint16_t i = 0u; i < n; ++i) {
            float acc = pcm_inout[i];
            if (i < n_trans && !same_pitch) {
                if (prev_act != 0u && active == 0u) {
                    const float w_old = (float)(n_trans - i) * inv_ntrans;
                    float d = 0.0f;
                    for (uint8_t j = 0u; j < l_den; ++j) {
                        d -= o_den[j] * lc3_ltpf_x_at(ch->ltpf_x_hist, pcm_inout, (int32_t)i - (int32_t)j);
                    }
                    for (uint8_t j = 0u; j < l_num; ++j) {
                        const int32_t yi = (int32_t)i - (int32_t)ch->prev_ltpf_pitch_int + (int32_t)l_inter - 1 - (int32_t)j;
                        d += o_num[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, y_out, yi);
                    }
                    acc += w_old * d;
                } else if (prev_act == 0u && active != 0u) {
                    const float w_new = (float)i * inv_ntrans;
                    float d = 0.0f;
                    for (uint8_t j = 0u; j < l_den; ++j) {
                        d -= c_den[j] * lc3_ltpf_x_at(ch->ltpf_x_hist, pcm_inout, (int32_t)i - (int32_t)j);
                    }
                    for (uint8_t j = 0u; j < l_num; ++j) {
                        const int32_t yi = (int32_t)i - (int32_t)pitch_int + (int32_t)l_inter - 1 - (int32_t)j;
                        d += c_num[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, y_out, yi);
                    }
                    acc += w_new * d;
                }
            } else if (active != 0u) {
                for (uint8_t j = 0u; j < l_den; ++j) {
                    acc -= c_den[j] * lc3_ltpf_x_at(ch->ltpf_x_hist, pcm_inout, (int32_t)i - (int32_t)j);
                }
                for (uint8_t j = 0u; j < l_num; ++j) {
                    const int32_t yi = (int32_t)i - (int32_t)pitch_int + (int32_t)l_inter - 1 - (int32_t)j;
                    acc += c_num[j] * lc3_ltpf_y_at(ch->ltpf_y_hist, y_out, yi);
                }
            }
            y_out[i] = acc;
        }
    }

    /* Update x_hist (tail of unfiltered PCM) & y_hist (tail of filtered PCM) */
    if (n >= PHON_LC3_LTPF_X_HIST) {
        memcpy(ch->ltpf_x_hist, pcm_inout + (n - PHON_LC3_LTPF_X_HIST),
               PHON_LC3_LTPF_X_HIST * sizeof(float));
    } else {
        const uint16_t keep = (uint16_t)(PHON_LC3_LTPF_X_HIST - n);
        memmove(ch->ltpf_x_hist, ch->ltpf_x_hist + n, (size_t)keep * sizeof(float));
        memcpy(ch->ltpf_x_hist + keep, pcm_inout, (size_t)n * sizeof(float));
    }

    const uint16_t y_keep = (uint16_t)(PHON_LC3_LTPF_Y_HIST - n);
    memmove(ch->ltpf_y_hist, ch->ltpf_y_hist + n, (size_t)y_keep * sizeof(int16_t));
    for (uint16_t i = 0u; i < n; ++i) {
        ch->ltpf_y_hist[y_keep + i] = f32_to_i16(y_out[i]);
    }

    memcpy(pcm_inout, y_out, (size_t)n * sizeof(float));
    ch->prev_ltpf_active    = active;
    ch->prev_ltpf_pitch_int = pitch_int;
    ch->prev_ltpf_pitch_fr  = pitch_fr;
    ch->prev_ltpf_gain_ind  = gain_ind;
}

/* ---------------- Single-Channel Decode & BFI PLC ---------------- */

static void lc3_decode_bfi_channel(phon_lc3_dec_t *dec, uint8_t ch_idx,
                                   phon_lc3_scratch_t *sc, float *out_pcm)
{
    phon_lc3_ch_t *ch = &dec->ch[ch_idx];
    const uint16_t n  = dec->n_samples;
    const uint16_t ne = dec->ne_bins;

    ch->plc_loss_count++;
    if (ch->plc_loss_count <= 4u) {
        ch->plc_att = 1.0f;
    } else if (ch->plc_loss_count <= 8u) {
        ch->plc_att *= 0.85f;
    } else {
        ch->plc_att *= 0.65f;
    }
    if (ch->plc_att < 1e-4f) {
        ch->plc_att = 0.0f;
    }

    memset(sc->spec, 0, (size_t)n * sizeof(float));
    uint16_t seed = ch->plc_seed;
    const float spec_gain = ch->prev_spec_scale * ch->plc_att;
    for (uint16_t k = 0u; k < ne; ++k) {
        seed = (uint16_t)((16831u + (uint32_t)seed * 12821u) & 0xffffu);
        const float sgn = (seed < 0x8000u) ? 1.0f : -1.0f;
        sc->spec[k] = (float)ch->prev_spec_q15[k] * spec_gain * sgn;
    }
    ch->plc_seed = seed;

    phon_lc3_imdct_block(sc->spec, dec->dms_idx, dec->sr_idx, ch->ola, out_pcm, sc);

    /* Fade out LTPF cleanly during BFI */
    lc3_ltpf_apply(ch, dec->dms_idx, dec->sr_idx, n,
                   (uint32_t)dec->frame_bytes * 8u, 0u, 0u, 0u, out_pcm,
                   sc->u_work.ltpf.y_out, sc->u_work.ltpf.z_tmp);

    ch->recovery_gain = ch->plc_att;
    const uint32_t fade_samples = (dec->fade_in_ms * dec->sample_rate_hz) / 1000u;
    ch->recovery_step = (fade_samples > 0u) ? ((1.0f - ch->recovery_gain) / (float)fade_samples) : 1.0f;
}

static PHON_LC3_NOINLINE int lc3_decode_channel(phon_lc3_dec_t *dec, uint8_t ch_idx,
                              const uint8_t *frame, uint16_t nbytes,
                              phon_lc3_scratch_t *sc, float *out_pcm)
{
    phon_lc3_ch_t *ch = &dec->ch[ch_idx];
    const uint16_t n  = dec->n_samples;
    const uint16_t ne = dec->ne_bins;
    const uint16_t nb = dec->n_bands;
    const uint32_t nbits = (uint32_t)nbytes * 8u;

    if (frame == NULL || nbytes < 20u) {
        lc3_decode_bfi_channel(dec, ch_idx, sc, out_pcm);
        return PHON_LC3_BFI_CONCEALED;
    }

    lc3_side_rd_t rd;
    side_rd_init(&rd, frame, nbytes);

    /* 1. Backward side info */
    const uint8_t nbits_bw = phon_lc3_nbits_bw[dec->sr_idx];
    const uint8_t p_bw = (nbits_bw > 0u) ? (uint8_t)side_rd_uint(&rd, nbits_bw) : 0u;
    if (p_bw > dec->sr_idx) {
        lc3_decode_bfi_channel(dec, ch_idx, sc, out_pcm);
        return PHON_LC3_BFI_CONCEALED;
    }

    const uint8_t nbits_lastnz = phon_lc3_nbits_lastnz[dec->dms_idx][dec->sr_idx];
    const uint32_t tmp_lastnz = side_rd_uint(&rd, nbits_lastnz);
    const uint16_t lastnz = (uint16_t)((tmp_lastnz + 1u) << 1u);
    if (lastnz > ne) {
        lc3_decode_bfi_channel(dec, ch_idx, sc, out_pcm);
        return PHON_LC3_BFI_CONCEALED;
    }

    const uint8_t lsb_mode = (uint8_t)side_rd_bit(&rd);
    const uint8_t gg_ind   = (uint8_t)side_rd_uint(&rd, 8u);

    const uint8_t num_tns = (p_bw < 3u) ? 1u : 2u;
    sc->tns_active[0] = 0u;
    sc->tns_active[1] = 0u;
    sc->tns_order[0]  = 0u;
    sc->tns_order[1]  = 0u;
    for (uint8_t f = 0u; f < num_tns; ++f) {
        sc->tns_active[f] = (uint8_t)side_rd_bit(&rd);
    }

    const uint8_t pitch_present = (uint8_t)side_rd_bit(&rd);

    /* 38-bit SNS VQ */
    const uint8_t ind_lf      = (uint8_t)side_rd_uint(&rd, 5u);
    const uint8_t ind_hf      = (uint8_t)side_rd_uint(&rd, 5u);
    const uint8_t submode_msb = (uint8_t)side_rd_bit(&rd);
    const uint8_t g_ind_msb   = (uint8_t)side_rd_uint(&rd, (submode_msb == 0u) ? 1u : 2u);
    const uint8_t ls_a        = (uint8_t)side_rd_bit(&rd);

    uint8_t  shape_j = 0u;
    uint8_t  gain_i  = 0u;
    uint32_t idx_a   = 0u;
    uint8_t  ls_b    = 0u;
    int32_t  idx_b   = -1;

    if (submode_msb == 0u) {
        const uint32_t tmp = side_rd_uint(&rd, 25u);
        if (tmp >= PHON_LC3_SNS_JOINT_MSB0_MAX) {
            lc3_decode_bfi_channel(dec, ch_idx, sc, out_pcm);
            return PHON_LC3_BFI_CONCEALED;
        }
        const uint32_t ind = tmp / PHON_LC3_SNS_MPVQ_REG_SZ;
        idx_a = tmp - (ind * PHON_LC3_SNS_MPVQ_REG_SZ);
        if (ind < 2u) {
            shape_j = PHON_LC3_SNS_SUBMODE_REG_LF;
            gain_i  = (uint8_t)((g_ind_msb << 1u) + ind);
            idx_b   = -2;
        } else {
            shape_j = PHON_LC3_SNS_SUBMODE_REG;
            gain_i  = g_ind_msb;
            idx_b   = (int32_t)((ind - 2u) >> 1u);
            ls_b    = (uint8_t)((ind - 2u) & 1u);
        }
    } else {
        const uint32_t tmp = side_rd_uint(&rd, 24u);
        if (tmp >= PHON_LC3_SNS_JOINT_MSB1_MAX) {
            lc3_decode_bfi_channel(dec, ch_idx, sc, out_pcm);
            return PHON_LC3_BFI_CONCEALED;
        }
        if (tmp < PHON_LC3_SNS_MPVQ_NEAR_SZ) {
            shape_j = PHON_LC3_SNS_SUBMODE_OUT_NEAR;
            gain_i  = g_ind_msb;
            idx_a   = tmp;
            idx_b   = -1;
        } else {
            const uint32_t tmp2 = tmp - PHON_LC3_SNS_MPVQ_NEAR_SZ;
            shape_j = PHON_LC3_SNS_SUBMODE_OUT_FAR;
            gain_i  = (uint8_t)((g_ind_msb << 1u) + (tmp2 & 1u));
            idx_a   = tmp2 >> 1u;
            idx_b   = -2;
        }
    }

    uint8_t  ltpf_active = 0u;
    uint16_t pitch_index = 0u;
    if (pitch_present != 0u) {
        ltpf_active = (uint8_t)side_rd_bit(&rd);
        pitch_index = (uint16_t)side_rd_uint(&rd, 9u);
    }

    const uint8_t nf_ind = (uint8_t)side_rd_uint(&rd, 3u);

    /* 2. Forward Arithmetic Decoder: TNS + Spectral 2-tuples */
    lc3_ac_dec_t ac;
    ac_dec_init(&ac, frame, nbytes);

    const uint8_t tns_w = phon_lc3_tns_lpc_weighting(nbits, dec->dms_idx);
    for (uint8_t f = 0u; f < num_tns; ++f) {
        if (sc->tns_active[f] != 0u) {
            sc->tns_order[f] = (uint8_t)(ac_dec_sym(&ac, phon_lc3_ac_tns_order_cf[tns_w], 8u) + 1u);
            for (uint8_t k = 0u; k < sc->tns_order[f]; ++k) {
                const uint8_t qidx = ac_dec_sym(&ac, phon_lc3_ac_tns_coef_cf[k], 17u);
                sc->tns_rc_idx[f][k] = (int8_t)((int)qidx - 8);
                sc->tns_rc[f][k]     = phon_lc3_tns_qpts[qidx];
            }
        }
    }

    int32_t *qspec    = sc->u_work.dec_ac.qspec;
    uint8_t *save_lev = sc->u_work.dec_ac.save_lev;
    memset(qspec, 0, (size_t)ne * sizeof(int32_t));
    memset(save_lev, 0, (size_t)(ne >> 1u));

    const uint32_t rate_flag = phon_lc3_rate_flag(nbits, dec->sr_idx);
    const uint16_t half_ne   = (uint16_t)(ne >> 1u);
    uint32_t c_ctx = 0u;

    for (uint16_t k = 0u; k < lastnz; k = (uint16_t)(k + 2u)) {
        const uint32_t t_base = c_ctx + rate_flag + ((k > half_ne) ? 256u : 0u);
        uint8_t lev = 0u;
        uint8_t sym = 0u;
        int32_t a = 0;
        int32_t b = 0;

        for (;;) {
            const uint32_t lev_c = (lev < 3u) ? (uint32_t)lev : 3u;
            const uint8_t pki = phon_lc3_ac_spec_lookup[t_base + (lev_c * 1024u)];
            sym = ac_dec_sym(&ac, phon_lc3_ac_spec_cumfreq[pki], 17u);
            if (sym < 16u) {
                break;
            }
            if (lsb_mode == 0u || lev > 0u) {
                a |= (int32_t)(side_rd_bit(&rd) << lev);
                b |= (int32_t)(side_rd_bit(&rd) << lev);
            }
            lev++;
            if (lev >= 14u) {
                ac.bec = true;
                break;
            }
        }
        if (ac.bec || rd.bec) {
            break;
        }

        const int32_t a_top = (int32_t)(sym & 3u);
        const int32_t b_top = (int32_t)(sym >> 2u);
        a += (a_top << lev);
        b += (b_top << lev);
        save_lev[k >> 1u] = lev;

        if (a > 0) {
            if (side_rd_bit(&rd) != 0u) { a = -a; }
        }
        if (b > 0) {
            if (side_rd_bit(&rd) != 0u) { b = -b; }
        }
        qspec[k]      = a;
        qspec[k + 1u] = b;

        const uint32_t lev1 = (lev < 3u) ? (uint32_t)lev : 3u;
        const uint32_t t_next = (lev1 <= 1u)
            ? (1u + (((uint32_t)a_top + (uint32_t)b_top) * (lev1 + 1u)))
            : (12u + lev1);
        c_ctx = ((c_ctx & 15u) << 4u) + t_next;

        if ((int32_t)ac.bp - rd.bp_side > 3) {
            ac.bec = true;
            break;
        }
    }

    const int32_t nbits_ari = ((int32_t)ac.bp - 3) * 8 + 25 - (int32_t)phon_lc3_floor_log2_u32(ac.range);
    const int32_t nbits_residual = (int32_t)nbits - ((int32_t)rd.bits_read + nbits_ari);
    if (ac.bec || rd.bec || nbits_residual < 0) {
        lc3_decode_bfi_channel(dec, ch_idx, sc, out_pcm);
        return PHON_LC3_BFI_CONCEALED;
    }

    /* 3. Residual / LSB refinement */
    memset(sc->spec, 0, (size_t)n * sizeof(float));
    if (lsb_mode == 0u) {
        int32_t rem = nbits_residual;
        for (uint16_t k = 0u; k < ne; ++k) {
            const int32_t q = qspec[k];
            float v = (float)q;
            if (q != 0 && rem > 0) {
                const uint32_t bit = side_rd_bit(&rd);
                --rem;
                if (bit == 0u) {
                    v -= (q > 0) ? 0.1875f : 0.3125f;
                } else {
                    v += (q > 0) ? 0.3125f : 0.1875f;
                }
            }
            sc->spec[k] = v;
        }
    } else {
        int32_t rem = nbits_residual;
        for (uint16_t k = 0u; k < lastnz && rem > 0; k = (uint16_t)(k + 2u)) {
            if (save_lev[k >> 1u] == 0u) {
                continue;
            }
            for (uint16_t j = 0u; j < 2u && rem > 0; ++j) {
                const uint16_t idx = (uint16_t)(k + j);
                const uint32_t bit = side_rd_bit(&rd);
                --rem;
                if (bit != 0u) {
                    if (qspec[idx] > 0) {
                        qspec[idx] += 1;
                    } else if (qspec[idx] < 0) {
                        qspec[idx] -= 1;
                    } else if (rem > 0) {
                        const uint32_t sbit = side_rd_bit(&rd);
                        --rem;
                        qspec[idx] = (sbit != 0u) ? -1 : 1;
                    }
                }
            }
        }
        for (uint16_t k = 0u; k < ne; ++k) {
            sc->spec[k] = (float)qspec[k];
        }
    }

    /* 4. Noise Fill (exact ETSI TS 103 634 §5.4.5 symmetric zero-window rule) */
    const bool zero_frame = (lastnz == 2u && qspec[0] == 0 && qspec[1] == 0 &&
                             gg_ind == 0u && nf_ind == 7u);
    if (!zero_frame) {
        uint32_t seed_acc = 0u;
        for (uint16_t k = 0u; k < ne; ++k) {
            const int32_t av = (qspec[k] < 0) ? -qspec[k] : qspec[k];
            seed_acc += ((uint32_t)av & 0x7fffu) * (uint32_t)k;
        }
        uint16_t nf_seed = (uint16_t)(seed_acc & 0xffffu);
        const float l_nf = (float)(8u - (uint32_t)nf_ind) * 0.0625f;
        const uint16_t bw_stop = phon_lc3_bw_stop_bin(dec->dms_idx, p_bw);
        const uint16_t nf_start = (dec->dms_idx == 0u) ? 18u : 24u;
        const uint16_t nf_width = (dec->dms_idx == 0u) ? 2u  : 3u;

        if (nf_start < bw_stop) {
            uint16_t init_hi = (uint16_t)(nf_start + nf_width);
            if (init_hi >= bw_stop) { init_hi = (uint16_t)(bw_stop - 1u); }
            uint32_t nz_cnt = 0u;
            for (uint16_t i = (uint16_t)(nf_start - nf_width); i <= init_hi; ++i) {
                if (qspec[i] != 0) { ++nz_cnt; }
            }
            for (uint16_t k = nf_start; k < bw_stop; ++k) {
                if (nz_cnt == 0u) {
                    nf_seed = (uint16_t)((13849u + (uint32_t)nf_seed * 31821u) & 0xffffu);
                    sc->spec[k] = (nf_seed < 0x8000u) ? l_nf : -l_nf;
                }
                if (qspec[(uint16_t)(k - nf_width)] != 0) { --nz_cnt; }
                const uint16_t next_hi = (uint16_t)(k + 1u + nf_width);
                if (next_hi < bw_stop && qspec[next_hi] != 0) { ++nz_cnt; }
            }
        }
    }

    /* 5. Global Gain */
    const int32_t gg_off = phon_lc3_gg_off(nbits, dec->sr_idx);
    const float gg = phon_lc3_pow10f((float)((int32_t)gg_ind + gg_off) * (1.0f / 28.0f));
    for (uint16_t k = 0u; k < ne; ++k) {
        sc->spec[k] *= gg;
    }

    /* 6. TNS Synthesis */
    lc3_tns_synthesize(sc->spec, dec->dms_idx, p_bw,
                       sc->tns_active, sc->tns_order, sc->tns_rc);

    /* 7. SNS Synthesis */
    phon_lc3_sns_reconstruct_16(ind_lf, ind_hf, shape_j, gain_i,
                                ls_a, idx_a, ls_b, idx_b, sc->sns_scf);
    phon_lc3_sns_interpolate_scf(sc->sns_scf, nb, false, sc->scf);

    const uint16_t *offs = phon_lc3_band_offsets[dec->dms_idx][dec->sr_idx];
    for (uint16_t b = 0u; b < nb; ++b) {
        const uint16_t b0 = offs[b];
        uint16_t b1 = offs[b + 1u];
        if (b1 > ne) { b1 = ne; }
        const float g_b = sc->scf[b];
        for (uint16_t k = b0; k < b1; ++k) {
            sc->spec[k] *= g_b;
        }
    }

    /* Save shaped spectrum in compact block-floating-point Q15 for future BFI PLC */
    float max_spec = 0.0f;
    for (uint16_t k = 0u; k < ne; ++k) {
        const float av = (sc->spec[k] < 0.0f) ? -sc->spec[k] : sc->spec[k];
        if (av > max_spec) { max_spec = av; }
    }
    if (max_spec > 1e-12f) {
        ch->prev_spec_scale = max_spec * (1.0f / 32767.0f);
        const float inv_s = 32767.0f / max_spec;
        for (uint16_t k = 0u; k < ne; ++k) {
            ch->prev_spec_q15[k] = f32_to_i16(sc->spec[k] * inv_s);
        }
    } else {
        ch->prev_spec_scale = 0.0f;
        memset(ch->prev_spec_q15, 0, (size_t)ne * sizeof(int16_t));
    }

    /* 8. IMDCT + OLA */
    phon_lc3_imdct_block(sc->spec, dec->dms_idx, dec->sr_idx, ch->ola, out_pcm, sc);

    /* 9. LTPF Postfilter */
    uint16_t pitch_int = 0u;
    uint8_t  pitch_fr  = 0u;
    if (ltpf_active != 0u) {
        const uint32_t fs_codec = (dec->sample_rate_hz == 44100u) ? 48000u : dec->sample_rate_hz;
        lc3_ltpf_decode_pitch(pitch_index, fs_codec, &pitch_int, &pitch_fr);
    }
    lc3_ltpf_apply(ch, dec->dms_idx, dec->sr_idx, n, nbits,
                   ltpf_active, pitch_int, pitch_fr, out_pcm,
                   sc->u_work.ltpf.y_out, sc->u_work.ltpf.z_tmp);

    /* 10. Post-PLC recovery fade-in */
    if (ch->plc_loss_count > 0u) {
        float g = ch->recovery_gain;
        const float step = ch->recovery_step;
        for (uint16_t i = 0u; i < n && g < 1.0f; ++i) {
            out_pcm[i] *= g;
            g += step;
            if (g > 1.0f) { g = 1.0f; }
        }
        ch->recovery_gain = g;
        if (g >= 1.0f) {
            ch->plc_loss_count = 0u;
            ch->plc_att = 1.0f;
        }
    }

    return PHON_LC3_OK;
}

/* ---------------- Public Decoder API ---------------- */

size_t phon_lc3_dec_state_size(void)   { return sizeof(phon_lc3_dec_t); }
size_t phon_lc3_dec_scratch_size(void) { return sizeof(phon_lc3_scratch_t); }

void phon_lc3_dec_reset(phon_lc3_dec_t *dec)
{
    if (dec == NULL) { return; }
    for (uint8_t c = 0u; c < PHON_LC3_MAX_CHANNELS; ++c) {
        memset(&dec->ch[c], 0, sizeof(dec->ch[c]));
        dec->ch[c].plc_seed      = 24607u;
        dec->ch[c].plc_att       = 1.0f;
        dec->ch[c].recovery_gain = 1.0f;
    }
}

int phon_lc3_dec_init(phon_lc3_dec_t *dec, const phon_lc3_cfg_t *cfg)
{
    if (dec == NULL || cfg == NULL) {
        return PHON_LC3_ERR_ARG;
    }
    memset(dec, 0, sizeof(*dec));

    const int rc = phon_lc3_resolve_params(cfg, &dec->sr_idx, &dec->dms_idx,
                                           &dec->n_samples, &dec->ne_bins,
                                           &dec->z_zeros, &dec->n_bands,
                                           &dec->frame_bytes);
    if (rc != PHON_LC3_OK) {
        return rc;
    }

    dec->sample_rate_hz = cfg->sample_rate_hz;
    dec->frame_dms      = cfg->frame_dms;
    dec->channels       = cfg->channels;
    dec->fade_in_ms     = (cfg->fade_in_ms > 0u) ? cfg->fade_in_ms : 10u;
    phon_lc3_dec_reset(dec);
    dec->initialized    = 1u;
    return PHON_LC3_OK;
}

int phon_lc3_dec_set_frame_bytes(phon_lc3_dec_t *dec, uint16_t per_ch_bytes)
{
    if (dec == NULL || dec->initialized == 0u ||
        per_ch_bytes < 20u || per_ch_bytes > PHON_LC3_MAX_FRAME_BYTES) {
        return PHON_LC3_ERR_ARG;
    }
    dec->frame_bytes = per_ch_bytes;
    return PHON_LC3_OK;
}

int phon_lc3_dec_frame_i16(phon_lc3_dec_t *dec, phon_lc3_scratch_t *sc,
                           const uint8_t *frame_bytes, size_t total_len,
                           int16_t *out_interleaved_pcm)
{
    if (dec == NULL || dec->initialized == 0u || sc == NULL || out_interleaved_pcm == NULL) {
        return PHON_LC3_ERR_ARG;
    }
    const uint8_t  nch    = dec->channels;
    const uint16_t per_ch = dec->frame_bytes;
    const uint16_t n      = dec->n_samples;
    const bool bfi = (frame_bytes == NULL || total_len == 0u);
    if (!bfi && total_len < (size_t)per_ch * (size_t)nch) {
        return PHON_LC3_ERR_BITSTREAM;
    }

    int any_bfi = 0;
    for (uint8_t c = 0u; c < nch; ++c) {
        const uint8_t *ch_in = bfi ? NULL : (frame_bytes + ((size_t)c * (size_t)per_ch));
        const int st = lc3_decode_channel(dec, c, ch_in, per_ch, sc, sc->u_pcm.pcm_f);
        if (st == PHON_LC3_BFI_CONCEALED) {
            any_bfi = 1;
        }
        for (uint16_t i = 0u; i < n; ++i) {
            out_interleaved_pcm[((size_t)i * (size_t)nch) + (size_t)c] = f32_to_i16(sc->u_pcm.pcm_f[i]);
        }
    }
    return any_bfi ? PHON_LC3_BFI_CONCEALED : PHON_LC3_OK;
}

int phon_lc3_dec_frame_q23(phon_lc3_dec_t *dec, phon_lc3_scratch_t *sc,
                           const uint8_t *frame_bytes, size_t total_len,
                           int32_t *out_interleaved_q23)
{
    if (dec == NULL || dec->initialized == 0u || sc == NULL || out_interleaved_q23 == NULL) {
        return PHON_LC3_ERR_ARG;
    }
    const uint8_t  nch    = dec->channels;
    const uint16_t per_ch = dec->frame_bytes;
    const uint16_t n      = dec->n_samples;
    const bool bfi = (frame_bytes == NULL || total_len == 0u);
    if (!bfi && total_len < (size_t)per_ch * (size_t)nch) {
        return PHON_LC3_ERR_BITSTREAM;
    }

    int any_bfi = 0;
    for (uint8_t c = 0u; c < nch; ++c) {
        const uint8_t *ch_in = bfi ? NULL : (frame_bytes + ((size_t)c * (size_t)per_ch));
        const int st = lc3_decode_channel(dec, c, ch_in, per_ch, sc, sc->u_pcm.pcm_f);
        if (st == PHON_LC3_BFI_CONCEALED) {
            any_bfi = 1;
        }
        for (uint16_t i = 0u; i < n; ++i) {
            out_interleaved_q23[((size_t)i * (size_t)nch) + (size_t)c] = f32_to_q23_from_pcm16(sc->u_pcm.pcm_f[i]);
        }
    }
    return any_bfi ? PHON_LC3_BFI_CONCEALED : PHON_LC3_OK;
}
