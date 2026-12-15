/*
 * dsp/src/lc3_enc.c
 *
 * Freestanding Pure C11 Bluetooth SIG LC3 v1.0 Encoder (7.5 ms / 10 ms).
 *
 * Implements the full BT-SIG LC3 v1.0 / ETSI TS 103 634 non-HR encode pipeline:
 *   1. Asymmetric low-delay MDCT analysis + band energy computation
 *   2. 2-stage Bandwidth Detector (P_bw) & Time-Domain Attack Detector
 *   3. SNS analysis (60->64 pad, 3-tap smooth, pre-emphasis, -40 dB floor,
 *      log2, 6-tap decimation, mean removal, attack smoothing) + 2-stage VQ
 *      (32x8 LFCB/HFCB + 16-pt DCT-II + greedy PVQ across 4 shapes / 18 gains
 *      + MPVQ indexing + inverse SNS spectral shaping)
 *   4. TNS analysis (3-subband normalized autocorrelation, lag window,
 *      order-8 Levinson-Durbin, optional LPC weighting, arcsine RC quant,
 *      all-zero analysis lattice with f=0 -> f=1 state carry)
 *   5. Global gain 8-step bisection, dead-zone quantization, bit consumption
 *      + truncation + global gain adjustment + lsbMode selection
 *   6. Residual bit extraction & symmetric-window noise-level estimation
 *   7. Backward side-info + forward 24-bit carry-propagating AC encoder
 *
 * Zero heap allocation, zero soft-double in hot paths, <= 512 B stack frames.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/dsp/lc3_enc.h"
#include "lc3_internal.h"
#include "dsp_math.h"

#include <string.h>

/* ---------------- Pure-float math & bit-cost helpers ---------------- */

PHON_LC3_INLINE float lc3_fabsf(float x)
{
    return (x < 0.0f) ? -x : x;
}

PHON_LC3_INLINE int32_t lc3_nint(float x)
{
    return (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
}

PHON_LC3_INLINE int32_t lc3_clamp_i32(int32_t x, int32_t lo, int32_t hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Pure-float arcsin(x) on [-1, 1], max error < 1e-4 rad (plenty for 17-level TNS) */
static float lc3_asinf(float x)
{
    const float sgn = (x < 0.0f) ? -1.0f : 1.0f;
    float ax = lc3_fabsf(x);
    if (ax > 1.0f) {
        ax = 1.0f;
    }
    /* Abramowitz & Stegun 4.4.45: pi/2 - sqrt(1 - x) * (a0 + a1*x + a2*x^2 + a3*x^3) */
    const float p = 1.5707288f + ax * (-0.2121144f + ax * (0.0742610f - (0.0187293f * ax)));
    const float res = (0.5f * PHON_DSP_PI_F) - (phon_dsp_sqrtf(1.0f - ax) * p);
    return sgn * res;
}

/* Integer-only Q11 Shannon bit cost of a 10-bit AC symbol frequency sf in [1..1024]:
 * bits_q11 = round(2048 * -log2(sf / 1024)) = 20480 - round(2048 * log2(sf)), max err <= 1 Q11 */
PHON_LC3_INLINE uint32_t lc3_ac_sym_bits_q11(uint16_t sf)
{
    static const uint16_t k_log2_q11_lut[33] = {
           0u,   91u,  179u,  265u,  348u,  429u,  508u,  585u,
         659u,  732u,  803u,  873u,  941u, 1007u, 1072u, 1136u,
        1198u, 1259u, 1319u, 1377u, 1435u, 1491u, 1546u, 1600u,
        1653u, 1706u, 1757u, 1808u, 1857u, 1906u, 1954u, 2001u,
        2048u
    };
    if (sf == 0u) {
        return 20480u;
    }
    if (sf >= 1024u) {
        return 0u;
    }
    const uint32_t k    = phon_lc3_floor_log2_u32((uint32_t)sf);
    const uint32_t m    = ((uint32_t)sf << (10u - k)) - 1024u;
    const uint32_t idx  = m >> 5u;
    const uint32_t rem  = m & 31u;
    const uint32_t l2_f = (uint32_t)k_log2_q11_lut[idx] +
                          ((((uint32_t)(k_log2_q11_lut[idx + 1u] - k_log2_q11_lut[idx]) * rem) + 16u) >> 5u);
    return 20480u - ((k << 11u) + l2_f);
}

/* ---------------- Backward Bitstream Writer (End -> Front, LSB-first) ---------------- */

typedef struct {
    uint8_t *buf;
    int32_t  bp_side;
    uint8_t  mask_side;
    uint32_t bits_written;
    uint32_t total_bits;
} lc3_side_wr_t;

static void side_wr_init(lc3_side_wr_t *wr, uint8_t *buf, uint16_t nbytes)
{
    wr->buf          = buf;
    wr->bp_side      = (int32_t)nbytes - 1;
    wr->mask_side    = 1u;
    wr->bits_written = 0u;
    wr->total_bits   = (uint32_t)nbytes * 8u;
}

PHON_LC3_INLINE void side_wr_bit(lc3_side_wr_t *wr, uint32_t bit)
{
    if (wr->bp_side < 0 || wr->bits_written >= wr->total_bits) {
        return;
    }
    if ((bit & 1u) != 0u) {
        wr->buf[wr->bp_side] |= wr->mask_side;
    } else {
        wr->buf[wr->bp_side] &= (uint8_t)(~wr->mask_side);
    }
    if (wr->mask_side == 0x80u) {
        wr->mask_side = 1u;
        wr->bp_side--;
    } else {
        wr->mask_side = (uint8_t)(wr->mask_side << 1u);
    }
    wr->bits_written++;
}

PHON_LC3_INLINE void side_wr_uint(lc3_side_wr_t *wr, uint32_t val, uint8_t nbits)
{
    for (uint8_t i = 0u; i < nbits; ++i) {
        side_wr_bit(wr, (val >> i) & 1u);
    }
}

static void write_uint_forward(uint8_t *buf, uint16_t bp, uint16_t nbytes, uint8_t val, int32_t nbits)
{
    if (bp >= nbytes || nbits <= 0) {
        return;
    }
    uint8_t mask = 0x80u;
    for (int32_t k = 0; k < nbits && mask != 0u; ++k) {
        if ((val & mask) != 0u) {
            buf[bp] |= mask;
        } else {
            buf[bp] &= (uint8_t)(~mask);
        }
        mask >>= 1u;
    }
}

/* ---------------- 24-Bit Forward Arithmetic Range Encoder ---------------- */

typedef struct {
    uint8_t *buf;
    uint16_t nbytes;
    uint16_t bp;
    uint32_t low;
    uint32_t range;
    int32_t  cache;
    uint32_t carry;
    uint32_t carry_count;
} lc3_ac_enc_t;

static void ac_enc_init(lc3_ac_enc_t *ac, uint8_t *buf, uint16_t nbytes)
{
    ac->buf         = buf;
    ac->nbytes      = nbytes;
    ac->bp          = 0u;
    ac->low         = 0u;
    ac->range       = 0x00ffffffu;
    ac->cache       = -1;
    ac->carry       = 0u;
    ac->carry_count = 0u;
}

static void ac_enc_shift(lc3_ac_enc_t *ac)
{
    if (ac->low < 0x00ff0000u || ac->carry != 0u) {
        if (ac->cache >= 0 && ac->bp < ac->nbytes) {
            ac->buf[ac->bp++] = (uint8_t)((uint32_t)ac->cache + ac->carry);
        }
        while (ac->carry_count > 0u) {
            if (ac->bp < ac->nbytes) {
                ac->buf[ac->bp++] = (uint8_t)((ac->carry + 0xffu) & 0xffu);
            }
            ac->carry_count--;
        }
        ac->cache = (int32_t)(ac->low >> 16u);
        ac->carry = 0u;
    } else {
        ac->carry_count++;
    }
    ac->low = (ac->low << 8u) & 0x00ffffffu;
}

PHON_LC3_INLINE void ac_enc_sym(lc3_ac_enc_t *ac, const uint16_t *cumfreq, uint8_t sym)
{
    const uint32_t r  = ac->range >> 10u;
    const uint32_t cf = (uint32_t)cumfreq[sym];
    const uint32_t sf = (uint32_t)cumfreq[sym + 1u] - cf;
    ac->low += r * cf;
    if ((ac->low >> 24u) != 0u) {
        ac->carry = 1u;
    }
    ac->low &= 0x00ffffffu;
    ac->range = r * sf;
    while (ac->range < 0x00010000u) {
        ac->range <<= 8u;
        ac_enc_shift(ac);
    }
}

static int32_t ac_enc_bits_used(const lc3_ac_enc_t *ac)
{
    int32_t nbits = ((int32_t)ac->bp * 8) + 25 - (int32_t)phon_lc3_floor_log2_u32(ac->range);
    if (ac->cache >= 0) {
        nbits += 8;
    }
    if (ac->carry_count > 0u) {
        nbits += (int32_t)ac->carry_count * 8;
    }
    return nbits;
}

static void ac_enc_finish(lc3_ac_enc_t *ac)
{
    int32_t bits = 1;
    while (bits < 24 && (ac->range >> (uint32_t)(24 - bits)) == 0u) {
        bits++;
    }
    uint32_t mask = 0x00ffffffu >> (uint32_t)bits;
    uint32_t val  = ac->low + mask;
    const uint32_t over1 = val >> 24u;
    val &= 0x00ffffffu;
    uint32_t high = ac->low + ac->range;
    const uint32_t over2 = high >> 24u;
    high &= 0x00ffffffu;
    val &= ~mask;

    if (over1 == over2) {
        if ((val + mask) >= high) {
            bits += 1;
            mask >>= 1u;
            val = ((ac->low + mask) & 0x00ffffffu) & ~mask;
        }
        if (val < ac->low) {
            ac->carry = 1u;
        }
    } else if (val < ac->low) {
        ac->carry = 1u;
    }

    ac->low = val;
    for (; bits > 0; bits -= 8) {
        ac_enc_shift(ac);
    }
    bits += 8;

    if (ac->carry_count > 0u) {
        if (ac->bp < ac->nbytes) {
            ac->buf[ac->bp++] = (uint8_t)ac->cache;
        }
        while (ac->carry_count > 1u) {
            if (ac->bp < ac->nbytes) {
                ac->buf[ac->bp++] = 0xffu;
            }
            ac->carry_count--;
        }
        write_uint_forward(ac->buf, ac->bp, ac->nbytes, 0xffu, bits);
    } else {
        write_uint_forward(ac->buf, ac->bp, ac->nbytes, (uint8_t)ac->cache, bits);
    }
}

/* ---------------- Bandwidth Detector (ETSI TS 103 634 §5.3.5) ---------------- */

static uint8_t lc3_detect_bandwidth(uint8_t dms_idx, uint8_t sr_idx, const float *band_en)
{
    if (sr_idx == 0u) {
        return 0u;
    }
    static const float q_thresh[4] = { 20.0f, 10.0f, 10.0f, 10.0f };
    static const float c_thresh[4] = { 15.0f, 23.0f, 20.0f, 20.0f };
    static const uint8_t l_step[4] = { 4u, 4u, 3u, 1u };

    const uint8_t *starts = phon_lc3_bw_start[dms_idx][sr_idx - 1u];
    const uint8_t *stops  = phon_lc3_bw_stop[dms_idx][sr_idx - 1u];

    /* Stage 1: largest k in [0..sr_idx] where region k-1 is above quietness threshold */
    uint8_t bw0 = 0u;
    for (uint8_t k = 0u; k < sr_idx; ++k) {
        const uint8_t b0 = starts[k];
        const uint8_t b1 = stops[k];
        float sum = 0.0f;
        uint32_t cnt = 0u;
        for (uint8_t b = b0; b <= b1; ++b) {
            sum += band_en[b];
            ++cnt;
        }
        const float mean_e = (cnt > 0u) ? (sum / (float)cnt) : 0.0f;
        const float q_db   = 10.0f * phon_lc3_log10f(mean_e + 1e-12f);
        if (q_db >= q_thresh[k]) {
            bw0 = (uint8_t)(k + 1u);
        }
    }

    if (bw0 >= sr_idx) {
        return sr_idx;
    }

    /* Stage 2: confirm sharp spectral roll-off above bw0 cut-off */
    const uint8_t l = l_step[bw0];
    const uint8_t start_idx = starts[bw0];
    const uint8_t n_start = (start_idx > l) ? (uint8_t)(start_idx - l) : 0u;
    const uint8_t n_stop  = (uint8_t)(start_idx + 1u);
    float max_drop = -1000.0f;
    for (uint8_t n = n_start; n <= n_stop; ++n) {
        if ((uint16_t)n + l >= 64u) {
            break;
        }
        const float db_lo = 10.0f * phon_lc3_log10f(band_en[n] + 1e-12f);
        const float db_hi = 10.0f * phon_lc3_log10f(band_en[n + l] + 1e-12f);
        const float drop = db_lo - db_hi;
        if (drop > max_drop) {
            max_drop = drop;
        }
    }
    return (max_drop > c_thresh[bw0]) ? bw0 : sr_idx;
}

/* ---------------- Time-Domain Attack Detector (ETSI TS 103 634 §5.3.6) ---------------- */

static uint8_t lc3_detect_attack(phon_lc3_enc_ch_t *ch, uint8_t dms_idx, uint8_t sr_idx,
                                 uint16_t nbytes, const float *in_pcm)
{
    const bool active = (dms_idx == 1u) &&
        ((sr_idx == 3u && nbytes > 80u && nbytes < 340u) ||
         (sr_idx == 4u && nbytes >= 100u && nbytes < 340u));
    if (!active) {
        return 0u;
    }

    const uint16_t dec = (sr_idx == 3u) ? 2u : 3u;
    float e_blk[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float xm1 = ch->att_hp_mem[0];
    float xm2 = ch->att_hp_mem[1];

    for (uint16_t m = 0u; m < 4u; ++m) {
        float acc = 0.0f;
        for (uint16_t j = 0u; j < 40u; ++j) {
            const uint16_t base = (uint16_t)(((m * 40u) + j) * dec);
            float x = 0.0f;
            for (uint16_t d = 0u; d < dec; ++d) {
                x += in_pcm[base + d];
            }
            const float y = (0.375f * x) - (0.5f * xm1) + (0.125f * xm2);
            xm2 = xm1;
            xm1 = x;
            acc += y * y;
        }
        e_blk[m] = acc;
    }
    ch->att_hp_mem[0] = xm1;
    ch->att_hp_mem[1] = xm2;

    float a_prev = ch->att_en_prev;
    int8_t pos = -1;
    for (uint8_t m = 0u; m < 4u; ++m) {
        const float env = (m == 0u) ? a_prev :
            ((0.25f * a_prev > e_blk[m - 1u]) ? (0.25f * a_prev) : e_blk[m - 1u]);
        a_prev = env;
        if (e_blk[m] > (8.5f * env) && e_blk[m] > 1.0f) {
            pos = (int8_t)m;
        }
    }
    const float next_env = (0.25f * a_prev > e_blk[3]) ? (0.25f * a_prev) : e_blk[3];
    ch->att_en_prev = next_env;

    const uint8_t f_att = (pos >= 0 || ch->att_pos_prev >= 2) ? 1u : 0u;
    ch->att_pos_prev = pos;
    return f_att;
}

/* ---------------- SNS Analysis & 2-Stage PVQ Quantizer (§5.3.7) ---------------- */

static void lc3_pvq_search(const float *target, uint8_t dim, uint8_t k_pulses,
                           int16_t *y_out, float *out_xy, float *out_yy)
{
    float abs_t[16];
    float sum_abs = 0.0f;
    for (uint8_t i = 0u; i < dim; ++i) {
        abs_t[i] = lc3_fabsf(target[i]);
        sum_abs += abs_t[i];
        y_out[i] = 0;
    }

    uint8_t k_cur = 0u;
    float xy = 0.0f;
    float yy = 0.0f;

    if (sum_abs > 1e-12f && k_pulses > 1u) {
        const float proj = (float)(k_pulses - 1u) * phon_dsp_rcpf_pos(sum_abs);
        for (uint8_t i = 0u; i < dim; ++i) {
            const int16_t yi = (int16_t)(abs_t[i] * proj);
            if (yi > 0) {
                y_out[i] = yi;
                k_cur = (uint8_t)(k_cur + (uint8_t)yi);
                xy += (float)yi * abs_t[i];
                yy += (float)yi * (float)yi;
            }
        }
    }

    /* Greedily place remaining pulses maximizing (xy + abs_t[i])^2 / (yy + 2*y[i] + 1) */
    while (k_cur < k_pulses) {
        uint8_t best_i = 0u;
        float best_num = -1.0f;
        float best_den = 1.0f;
        for (uint8_t i = 0u; i < dim; ++i) {
            const float c_xy = xy + abs_t[i];
            const float c_yy = yy + (2.0f * (float)y_out[i]) + 1.0f;
            const float c_num = c_xy * c_xy;
            if ((c_num * best_den) > (best_num * c_yy)) {
                best_i   = i;
                best_num = c_num;
                best_den = c_yy;
            }
        }
        xy += abs_t[best_i];
        yy += (2.0f * (float)y_out[best_i]) + 1.0f;
        y_out[best_i] = (int16_t)(y_out[best_i] + 1);
        ++k_cur;
    }

    for (uint8_t i = 0u; i < dim; ++i) {
        if (target[i] < 0.0f) {
            y_out[i] = (int16_t)(-y_out[i]);
        }
    }
    *out_xy = xy;
    *out_yy = yy;
}

typedef struct {
    uint8_t  ind_lf;
    uint8_t  ind_hf;
    uint8_t  shape_j;
    uint8_t  gain_i;
    uint8_t  ls_a;
    uint32_t idx_a;
    uint8_t  ls_b;
    uint32_t idx_b;
} lc3_sns_params_t;

static PHON_LC3_NOINLINE void lc3_sns_encode(uint8_t sr_idx, uint16_t nb, uint8_t f_att,
                           const float *band_en, phon_lc3_enc_scratch_t *sc,
                           lc3_sns_params_t *out_p)
{
    static const float tilt_tab[5] = { 14.0f, 18.0f, 22.0f, 26.0f, 30.0f };
    static const float dec_w[6] = {
        1.0f / 12.0f, 2.0f / 12.0f, 3.0f / 12.0f,
        3.0f / 12.0f, 2.0f / 12.0f, 1.0f / 12.0f
    };

    /* Reuse common.u_work.td_buf (960 floats, free after MDCT) to keep stack <= 160 B */
    float *e64        = sc->common.u_work.td_buf;
    float *ep         = sc->common.u_work.td_buf + 64u;
    float *sns_target = sc->common.u_work.td_buf + 128u;
    float *sns_rot    = sc->common.u_work.td_buf + 144u;
    if (nb < 64u) {
        const uint16_t n2 = (uint16_t)(64u - nb); /* 4 for 7.5 ms 8 kHz */
        for (uint16_t i = 0u; i < n2; ++i) {
            e64[2u * i]        = band_en[i];
            e64[(2u * i) + 1u] = band_en[i];
        }
        for (uint16_t i = n2; i < nb; ++i) {
            e64[n2 + i] = band_en[i];
        }
    } else {
        memcpy(e64, band_en, 64u * sizeof(float));
    }

    /* 3-tap smoothing + pre-emphasis (geometric recurrence: 1 pow10f instead of 64) */
    float ep_sum = 0.0f;
    const float tilt = tilt_tab[sr_idx];
    const float pre_step = phon_lc3_pow10f(tilt * (1.0f / 630.0f));
    float pre = 1.0f;
    for (uint8_t b = 0u; b < 64u; ++b) {
        float es;
        if (b == 0u) {
            es = (0.75f * e64[0]) + (0.25f * e64[1]);
        } else if (b == 63u) {
            es = (0.25f * e64[62]) + (0.75f * e64[63]);
        } else {
            es = (0.25f * e64[b - 1u]) + (0.5f * e64[b]) + (0.25f * e64[b + 1u]);
        }
        ep[b] = es * pre;
        ep_sum += ep[b];
        pre *= pre_step;
    }

    /* -40 dB noise floor + 0.5*log2 */
    float nfloor = (ep_sum * (1.0f / 64.0f)) * 1e-4f;
    if (nfloor < 2.3283064e-10f) {
        nfloor = 2.3283064e-10f; /* 2^-32 */
    }
    for (uint8_t b = 0u; b < 64u; ++b) {
        const float v = (ep[b] > nfloor) ? ep[b] : nfloor;
        e64[b] = 0.5f * phon_lc3_log2f(v);
    }

    /* 6-tap band energy grouping (64 -> 16) */
    float e16[16];
    float mean16 = 0.0f;
    for (uint8_t n = 0u; n < 16u; ++n) {
        float acc = 0.0f;
        for (int k = 0; k < 6; ++k) {
            int idx = ((int)n * 4) + k - 1;
            if (idx < 0)  { idx = 0; }
            if (idx > 63) { idx = 63; }
            acc += dec_w[k] * e64[idx];
        }
        e16[n] = acc;
        mean16 += acc;
    }
    mean16 *= (1.0f / 16.0f);

    for (uint8_t n = 0u; n < 16u; ++n) {
        sns_target[n] = 0.85f * (e16[n] - mean16);
    }

    if (f_att != 0u) {
        float sm[16];
        sm[0]  = (sns_target[0] + sns_target[1] + sns_target[2]) * (1.0f / 3.0f);
        sm[1]  = (sns_target[0] + sns_target[1] + sns_target[2] + sns_target[3]) * 0.25f;
        for (uint8_t n = 2u; n <= 13u; ++n) {
            sm[n] = (sns_target[n - 2u] + sns_target[n - 1u] + sns_target[n] +
                     sns_target[n + 1u] + sns_target[n + 2u]) * 0.2f;
        }
        sm[14] = (sns_target[12] + sns_target[13] + sns_target[14] + sns_target[15]) * 0.25f;
        sm[15] = (sns_target[13] + sns_target[14] + sns_target[15]) * (1.0f / 3.0f);
        float sm_mean = 0.0f;
        for (uint8_t n = 0u; n < 16u; ++n) {
            sm_mean += sm[n];
        }
        sm_mean *= (1.0f / 16.0f);
        for (uint8_t n = 0u; n < 16u; ++n) {
            sns_target[n] = 0.5f * (sm[n] - sm_mean);
        }
    }

    /* Stage 1: exhaustive 32x8 split VQ */
    uint8_t best_lf = 0u, best_hf = 0u;
    float best_lf_err = 1e30f, best_hf_err = 1e30f;
    for (uint8_t c = 0u; c < 32u; ++c) {
        float el = 0.0f, eh = 0.0f;
        for (uint8_t i = 0u; i < 8u; ++i) {
            const float dl = sns_target[i] - phon_lc3_sns_lfcb[c][i];
            const float dh = sns_target[8u + i] - phon_lc3_sns_hfcb[c][i];
            el += dl * dl;
            eh += dh * dh;
        }
        if (el < best_lf_err) { best_lf_err = el; best_lf = c; }
        if (eh < best_hf_err) { best_hf_err = eh; best_hf = c; }
    }

    float r1[16];
    for (uint8_t i = 0u; i < 8u; ++i) {
        r1[i]      = sns_target[i]      - phon_lc3_sns_lfcb[best_lf][i];
        r1[8u + i] = sns_target[8u + i] - phon_lc3_sns_hfcb[best_hf][i];
    }

    /* Stage 2: 16-pt DCT-II + PVQ search over 4 shapes */
    phon_lc3_dct16_fwd(r1, sns_rot);

    int16_t y_reg_a[10], y_near[16], y_far[16];
    float xy_ra = 0.0f, yy_ra = 0.0f;
    float xy_n  = 0.0f, yy_n  = 0.0f;
    float xy_f  = 0.0f, yy_f  = 0.0f;

    lc3_pvq_search(sns_rot, 10u, 10u, y_reg_a, &xy_ra, &yy_ra);
    lc3_pvq_search(sns_rot, 16u, 8u,  y_near,  &xy_n,  &yy_n);
    lc3_pvq_search(sns_rot, 16u, 6u,  y_far,   &xy_f,  &yy_f);

    /* Shape 0 set B: N=6, K=1 on sns_rot[10..15] */
    uint8_t best_b = 0u;
    float best_b_abs = -1.0f;
    for (uint8_t i = 0u; i < 6u; ++i) {
        const float av = lc3_fabsf(sns_rot[10u + i]);
        if (av > best_b_abs) {
            best_b_abs = av;
            best_b = i;
        }
    }
    int16_t y_reg_b[6] = { 0, 0, 0, 0, 0, 0 };
    y_reg_b[best_b] = (sns_rot[10u + best_b] < 0.0f) ? -1 : 1;

    const float corr[4] = {
        (xy_ra + best_b_abs) * phon_dsp_rsqrtf_pos(yy_ra + 1.0f),
        xy_ra * phon_dsp_rsqrtf_pos(yy_ra),
        xy_n  * phon_dsp_rsqrtf_pos(yy_n),
        xy_f  * phon_dsp_rsqrtf_pos(yy_f)
    };
    static const uint8_t ngains[4] = { 2u, 4u, 4u, 8u };

    uint8_t best_shape = 0u, best_gain = 0u;
    float best_score = 1e30f;
    for (uint8_t s = 0u; s < 4u; ++s) {
        for (uint8_t g = 0u; g < ngains[s]; ++g) {
            const float gv = phon_lc3_sns_gains[s][g];
            /* MSE - ||t2||^2 = g^2 - 2*g*corr[s] */
            const float score = gv * (gv - (2.0f * corr[s]));
            if (score < best_score) {
                best_score = score;
                best_shape = s;
                best_gain  = g;
            }
        }
    }

    out_p->ind_lf  = best_lf;
    out_p->ind_hf  = best_hf;
    out_p->shape_j = best_shape;
    out_p->gain_i  = best_gain;
    out_p->ls_a    = 0u;
    out_p->idx_a   = 0u;
    out_p->ls_b    = 0u;
    out_p->idx_b   = 0u;

    if (best_shape == PHON_LC3_SNS_SUBMODE_REG) {
        out_p->idx_a = phon_lc3_mpvq_index(y_reg_a, 10u, &out_p->ls_a);
        out_p->idx_b = phon_lc3_mpvq_index(y_reg_b, 6u,  &out_p->ls_b);
    } else if (best_shape == PHON_LC3_SNS_SUBMODE_REG_LF) {
        out_p->idx_a = phon_lc3_mpvq_index(y_reg_a, 10u, &out_p->ls_a);
    } else if (best_shape == PHON_LC3_SNS_SUBMODE_OUT_NEAR) {
        out_p->idx_a = phon_lc3_mpvq_index(y_near, 16u, &out_p->ls_a);
    } else {
        out_p->idx_a = phon_lc3_mpvq_index(y_far, 16u, &out_p->ls_a);
    }
}

/* ---------------- TNS Analysis, Quantization & Filtering (§5.3.9) ---------------- */

static PHON_LC3_NOINLINE uint32_t lc3_tns_encode(float *spec, uint8_t dms_idx, uint8_t p_bw, uint32_t nbits,
                               phon_lc3_enc_scratch_t *sc)
{
    uint8_t num_filters = 0u;
    uint16_t start_f[2] = { 0u, 0u };
    uint16_t stop_f[2]  = { 0u, 0u };
    phon_lc3_tns_bands(dms_idx, p_bw, &num_filters, start_f, stop_f);
    sc->tns_num_filters = num_filters;

    const uint8_t tns_w = phon_lc3_tns_lpc_weighting(nbits, dms_idx);
    uint32_t tns_bits_q11 = 0u;

    for (uint8_t f = 0u; f < 2u; ++f) {
        sc->common.tns_active[f] = 0u;
        sc->common.tns_order[f]  = 0u;
        memset(sc->common.tns_rc[f], 0, sizeof(sc->common.tns_rc[f]));
        memset(sc->common.tns_rc_idx[f], 0, sizeof(sc->common.tns_rc_idx[f]));
    }

    for (uint8_t f = 0u; f < num_filters; ++f) {
        uint16_t sub_start[3], sub_stop[3];
        phon_lc3_tns_subbands(dms_idx, p_bw, f, sub_start, sub_stop);

        float *r  = sc->common.u_work.td_buf;
        float *a  = sc->common.u_work.td_buf + 16u;
        float *an = sc->common.u_work.td_buf + 32u;
        memset(r, 0, 9u * sizeof(float));
        for (uint8_t s = 0u; s < 3u; ++s) {
            float e0 = 0.0f;
            for (uint16_t n = sub_start[s]; n < sub_stop[s]; ++n) {
                e0 += spec[n] * spec[n];
            }
            if (e0 <= 1e-12f) {
                r[0] += 1.0f;
                continue;
            }
            const float inv_e0 = phon_dsp_rcpf_pos(e0);
            r[0] += 1.0f;
            for (uint8_t k = 1u; k <= 8u; ++k) {
                float acc = 0.0f;
                const uint16_t lim = (sub_stop[s] > k) ? (uint16_t)(sub_stop[s] - k) : 0u;
                for (uint16_t n = sub_start[s]; n < lim; ++n) {
                    acc += spec[n] * spec[n + k];
                }
                r[k] += acc * inv_e0;
            }
        }
        for (uint8_t k = 0u; k <= 8u; ++k) {
            r[k] *= phon_lc3_tns_lagw[k];
        }

        /* Order-8 Levinson-Durbin recursion */
        memset(a, 0, 9u * sizeof(float));
        memset(an, 0, 9u * sizeof(float));
        a[0] = 1.0f;
        an[0] = 1.0f;
        float err = r[0];
        if (err <= 1e-12f) {
            continue;
        }
        for (uint8_t k = 1u; k <= 8u; ++k) {
            float acc = 0.0f;
            for (uint8_t i = 0u; i < k; ++i) {
                acc += a[i] * r[k - i];
            }
            float rc = -acc * phon_dsp_rcpf_pos(err);
            if (rc > 0.999f)  { rc = 0.999f; }
            if (rc < -0.999f) { rc = -0.999f; }
            an[0] = 1.0f;
            for (uint8_t i = 1u; i < k; ++i) {
                an[i] = a[i] + (rc * a[k - i]);
            }
            an[k] = rc;
            memcpy(a, an, (size_t)(k + 1u) * sizeof(float));
            err *= (1.0f - (rc * rc));
            if (err <= 1e-12f) {
                break;
            }
        }

        const float pred_gain = (err > 1e-12f) ? (r[0] * phon_dsp_rcpf_pos(err)) : 0.0f;
        if (pred_gain <= 1.5f) {
            continue;
        }

        /* Optional LPC weighting */
        if (tns_w != 0u && pred_gain < 2.0f) {
            const float gamma = 1.0f - ((1.0f - 0.85f) * ((2.0f - pred_gain) * 2.0f));
            float gp = gamma;
            for (uint8_t i = 1u; i <= 8u; ++i) {
                a[i] *= gp;
                gp *= gamma;
            }
        }

        /* Step-down LPC -> reflection coefficients */
        float *rc_f = sc->common.u_work.td_buf + 48u;
        memset(rc_f, 0, 8u * sizeof(float));
        for (int k = 8; k >= 1; --k) {
            const float rk = a[k];
            rc_f[k - 1] = rk;
            const float denom = 1.0f - (rk * rk);
            if (denom <= 1e-9f) {
                break;
            }
            const float inv_d = 1.0f / denom;
            for (int i = 1; i < k; ++i) {
                an[i] = (a[i] - (rk * a[k - i])) * inv_d;
            }
            for (int i = 1; i < k; ++i) {
                a[i] = an[i];
            }
        }

        /* Arcsine uniform quantization (delta = pi / 17) */
        const float inv_delta = 17.0f / PHON_DSP_PI_F;
        int8_t ord = 0;
        for (uint8_t k = 0u; k < 8u; ++k) {
            const int32_t q = lc3_clamp_i32(lc3_nint(lc3_asinf(rc_f[k]) * inv_delta) + 8, 0, 16);
            sc->common.tns_rc_idx[f][k] = (int8_t)(q - 8);
            sc->common.tns_rc[f][k]     = phon_lc3_tns_qpts[q];
            if (q != 8) {
                ord = (int8_t)(k + 1u);
            }
        }

        if (ord > 0) {
            sc->common.tns_active[f] = 1u;
            sc->common.tns_order[f]  = (uint8_t)ord;
            const uint16_t sf_ord = (uint16_t)(phon_lc3_ac_tns_order_cf[tns_w][ord] -
                                               phon_lc3_ac_tns_order_cf[tns_w][ord - 1]);
            tns_bits_q11 += lc3_ac_sym_bits_q11(sf_ord);
            for (int k = 0; k < ord; ++k) {
                const uint8_t q = (uint8_t)(sc->common.tns_rc_idx[f][k] + 8);
                const uint16_t sf_c = (uint16_t)(phon_lc3_ac_tns_coef_cf[k][q + 1u] -
                                                 phon_lc3_ac_tns_coef_cf[k][q]);
                tns_bits_q11 += lc3_ac_sym_bits_q11(sf_c);
            }
        }
    }

    /* All-zero TNS analysis lattice with state carry f=0 -> f=1 (§5.3.9.4) */
    float st[PHON_LC3_TNS_MAX_ORDER];
    memset(st, 0, sizeof(st));
    for (uint8_t f = 0u; f < num_filters; ++f) {
        const uint8_t ord = sc->common.tns_order[f];
        if (ord == 0u) {
            continue;
        }
        const float *rc = sc->common.tns_rc[f];
        for (uint16_t m = start_f[f]; m < stop_f[f]; ++m) {
            float t = spec[m];
            float st_save = t;
            for (uint8_t k = 0u; k < ord; ++k) {
                const float st_next = (rc[k] * t) + st[k];
                t += rc[k] * st[k];
                st[k] = st_save;
                st_save = st_next;
            }
            spec[m] = t;
        }
    }

    /* Total TNS bit consumption including num_filters activation bits (§5.3.9.3 eq. 73) */
    return ((tns_bits_q11 + 2047u) >> 11u) + (uint32_t)num_filters;
}

/* ---------------- Spectral Quantization & Bit Consumption (§5.3.11) ---------------- */

static void lc3_quantize_spec(const float *spec, uint16_t ne, float inv_gg, int32_t *qspec)
{
    for (uint16_t k = 0u; k < ne; ++k) {
        const float v = spec[k] * inv_gg;
        int32_t q;
        if (v >= 0.0f) {
            q = (int32_t)(v + 0.375f);
            if (q > 32767) { q = 32767; }
        } else {
            q = -(int32_t)((-v) + 0.375f);
            if (q < -32767) { q = -32767; }
        }
        qspec[k] = q;
    }
}

static void lc3_count_spec_bits(const int32_t *qspec, uint16_t ne, uint32_t rate_flag,
                                uint8_t mode_flag, int32_t budget_bits,
                                uint16_t *out_lastnz, uint16_t *out_lastnz_trunc,
                                int32_t *out_nbits_spec, int32_t *out_nbits_trunc)
{
    uint16_t lastnz = ne;
    while (lastnz > 2u && qspec[lastnz - 1u] == 0 && qspec[lastnz - 2u] == 0) {
        lastnz = (uint16_t)(lastnz - 2u);
    }

    const uint16_t half_ne = (uint16_t)(ne >> 1u);
    const uint32_t budget_q11 = (budget_bits > 0) ? ((uint32_t)budget_bits << 11u) : 0u;
    uint32_t nbits_q11 = 0u;
    uint32_t nbits_lsb = 0u;
    uint32_t nbits_trunc_q11 = 0u;
    uint16_t lastnz_trunc = 2u;
    uint32_t c_ctx = 0u;

    for (uint16_t n = 0u; n < lastnz; n = (uint16_t)(n + 2u)) {
        const uint32_t t_base = c_ctx + rate_flag + ((n > half_ne) ? 256u : 0u);
        uint32_t a = (uint32_t)((qspec[n] < 0) ? -qspec[n] : qspec[n]);
        uint32_t b = (uint32_t)((qspec[n + 1u] < 0) ? -qspec[n + 1u] : qspec[n + 1u]);
        uint32_t lev = 0u;

        while (a >= 4u || b >= 4u) {
            const uint32_t lc = (lev < 3u) ? lev : 3u;
            const uint8_t pki = phon_lc3_ac_spec_lookup[t_base + (lc * 1024u)];
            const uint16_t sf = (uint16_t)(phon_lc3_ac_spec_cumfreq[pki][17] -
                                           phon_lc3_ac_spec_cumfreq[pki][16]);
            nbits_q11 += lc3_ac_sym_bits_q11(sf);
            if (lev == 0u && mode_flag != 0u) {
                nbits_lsb += 2u;
            } else {
                nbits_q11 += 4096u; /* 2 raw bits */
            }
            a >>= 1u;
            b >>= 1u;
            ++lev;
        }

        const uint32_t lc = (lev < 3u) ? lev : 3u;
        const uint8_t pki = phon_lc3_ac_spec_lookup[t_base + (lc * 1024u)];
        const uint8_t sym = (uint8_t)(a + (4u * b));
        const uint16_t sf = (uint16_t)(phon_lc3_ac_spec_cumfreq[pki][sym + 1u] -
                                       phon_lc3_ac_spec_cumfreq[pki][sym]);
        nbits_q11 += lc3_ac_sym_bits_q11(sf);

        uint32_t a_lsb = (uint32_t)((qspec[n] < 0) ? -qspec[n] : qspec[n]);
        uint32_t b_lsb = (uint32_t)((qspec[n + 1u] < 0) ? -qspec[n + 1u] : qspec[n + 1u]);
        if (lev > 0u && mode_flag != 0u) {
            a_lsb >>= 1u;
            b_lsb >>= 1u;
            if (a_lsb == 0u && qspec[n] != 0) {
                nbits_lsb += 1u;
            }
            if (b_lsb == 0u && qspec[n + 1u] != 0) {
                nbits_lsb += 1u;
            }
        }
        nbits_q11 += (((a_lsb > 0u) ? 1u : 0u) + ((b_lsb > 0u) ? 1u : 0u)) * 2048u;

        if ((qspec[n] != 0 || qspec[n + 1u] != 0) && nbits_q11 <= budget_q11) {
            lastnz_trunc = (uint16_t)(n + 2u);
            nbits_trunc_q11 = nbits_q11;
        }

        const uint32_t t_next = (lc <= 1u)
            ? (1u + ((a + b) * (lc + 1u)))
            : (12u + lc);
        c_ctx = ((c_ctx & 15u) << 4u) + t_next;
    }

    *out_lastnz       = lastnz;
    *out_lastnz_trunc = lastnz_trunc;
    *out_nbits_spec   = (int32_t)(((nbits_q11 + 2047u) >> 11u) + nbits_lsb);
    *out_nbits_trunc  = (int32_t)((nbits_trunc_q11 + 2047u) >> 11u);
}

static int32_t lc3_estimate_gg_ind(const float *spec, uint16_t ne, int32_t gg_off,
                                   int32_t nbits_est, float *e_blk_scratch,
                                   int32_t *out_gg_min, bool *out_zero)
{
    const uint16_t nblk = (uint16_t)(ne >> 2u);
    float *e_blk = e_blk_scratch;
    float max_abs = 0.0f;

    for (uint16_t i = 0u; i < nblk; ++i) {
        const uint16_t k0 = (uint16_t)(i * 4u);
        float sum = 2.3283064e-10f; /* 2^-32 */
        for (uint16_t j = 0u; j < 4u; ++j) {
            const float v = spec[k0 + j];
            const float av = lc3_fabsf(v);
            if (av > max_abs) { max_abs = av; }
            sum += v * v;
        }
        e_blk[i] = 10.0f * phon_lc3_log10f(sum) * 1.4f; /* E[i] * 28 / 20 */
    }

    int32_t gg_min = 0;
    if (max_abs > 0.0f) {
        const float min_f = (28.0f * phon_lc3_log10f(max_abs * (1.0f / (32767.0f - 0.375f)))) - (float)gg_off;
        gg_min = (int32_t)min_f;
        if ((float)gg_min < min_f) { ++gg_min; }
        if (gg_min < 0)   { gg_min = 0; }
        if (gg_min > 255) { gg_min = 255; }
    }
    *out_gg_min = gg_min;

    int32_t fac = 256;
    int32_t gg_ind = 255;
    const float target = (float)nbits_est * 1.4f * 1.4f; /* nbits_est * 1.4 * 28 / 20 */
    bool is_zero = true;

    for (int iter = 0; iter < 8; ++iter) {
        fac >>= 1;
        gg_ind -= fac;
        float tmp = 0.0f;
        is_zero = true;
        const float g_val = (float)(gg_ind + gg_off);
        for (int i = (int)nblk - 1; i >= 0; --i) {
            if (e_blk[i] < g_val) {
                if (!is_zero) {
                    tmp += 2.7f * 1.4f;
                }
            } else {
                if (g_val < (e_blk[i] - (43.0f * 1.4f))) {
                    tmp += (2.0f * e_blk[i]) - (2.0f * g_val) - (36.0f * 1.4f);
                } else {
                    tmp += e_blk[i] - g_val + (7.0f * 1.4f);
                }
                is_zero = false;
            }
        }
        if (tmp > target && !is_zero) {
            gg_ind += fac;
        }
    }

    if (gg_ind < gg_min || is_zero) {
        gg_ind = gg_min;
        *out_zero = true;
    } else {
        *out_zero = false;
    }
    return lc3_clamp_i32(gg_ind, 0, 255);
}

static int32_t lc3_adjust_gg_delta(uint8_t sr_idx, int32_t nbits_spec)
{
    static const float t1[5] = { 80.0f, 230.0f, 380.0f, 530.0f, 680.0f };
    static const float t2[5] = { 500.0f, 1025.0f, 1550.0f, 2075.0f, 2600.0f };
    static const float t3[5] = { 850.0f, 1700.0f, 2550.0f, 3400.0f, 4250.0f };
    const float nb = (float)nbits_spec;
    float d;
    if (nb < t1[sr_idx]) {
        d = (nb + 48.0f) * (1.0f / 16.0f);
    } else if (nb < t2[sr_idx]) {
        const float tmp1 = (t1[sr_idx] * (1.0f / 16.0f)) + 3.0f;
        const float tmp2 = t2[sr_idx] * (1.0f / 48.0f);
        d = (((nb - t1[sr_idx]) * (tmp2 - tmp1)) / (t2[sr_idx] - t1[sr_idx])) + tmp1;
    } else if (nb < t3[sr_idx]) {
        d = nb * (1.0f / 48.0f);
    } else {
        d = t3[sr_idx] * (1.0f / 48.0f);
    }
    return lc3_nint(d);
}

/* ---------------- Noise Level Estimation (§5.3.13) ---------------- */

static uint8_t lc3_estimate_noise_level(const float *spec, const int32_t *qspec,
                                        uint8_t dms_idx, uint8_t p_bw, uint16_t nbytes,
                                        float inv_gg)
{
    const uint16_t bw_stop  = phon_lc3_bw_stop_bin(dms_idx, p_bw);
    const uint16_t nf_start = (dms_idx == 0u) ? 18u : 24u;
    const uint16_t nf_width = (dms_idx == 0u) ? 2u  : 3u;

    uint32_t cnt = 0u;
    float sum_abs = 0.0f;
    uint32_t sum_k = 0u;

    if (nf_start < bw_stop) {
        uint16_t init_hi = (uint16_t)(nf_start + nf_width);
        if (init_hi >= bw_stop) { init_hi = (uint16_t)(bw_stop - 1u); }
        uint32_t nz_cnt = 0u;
        for (uint16_t i = (uint16_t)(nf_start - nf_width); i <= init_hi; ++i) {
            if (qspec[i] != 0) { ++nz_cnt; }
        }
        for (uint16_t k = nf_start; k < bw_stop; ++k) {
            if (nz_cnt == 0u) {
                sum_abs += lc3_fabsf(spec[k]);
                sum_k   += (uint32_t)k;
                ++cnt;
            }
            if (qspec[(uint16_t)(k - nf_width)] != 0) { --nz_cnt; }
            const uint16_t next_hi = (uint16_t)(k + 1u + nf_width);
            if (next_hi < bw_stop && qspec[next_hi] != 0) { ++nz_cnt; }
        }
    }

    if (cnt == 0u) {
        return 7u;
    }

    float l_nf = (sum_abs * inv_gg) / (float)cnt;

    /* Special 10 ms / 20-byte split-half minimum (§5.3.13.3) */
    if (dms_idx == 1u && nbytes == 20u) {
        const uint16_t split_k = (uint16_t)(sum_k / cnt);
        float s_lo = 0.0f, s_hi = 0.0f;
        uint32_t c_lo = 0u, c_hi = 0u;
        for (uint16_t k = nf_start; k < bw_stop; ++k) {
            const uint16_t lo = (uint16_t)(k - nf_width);
            uint16_t hi = (uint16_t)(k + nf_width);
            if (hi >= bw_stop) { hi = (uint16_t)(bw_stop - 1u); }
            bool all_zero = true;
            for (uint16_t i = lo; i <= hi; ++i) {
                if (qspec[i] != 0) {
                    all_zero = false;
                    break;
                }
            }
            if (all_zero) {
                if (k < split_k) { s_lo += lc3_fabsf(spec[k]); ++c_lo; }
                else             { s_hi += lc3_fabsf(spec[k]); ++c_hi; }
            }
        }
        if (c_lo > 0u && c_hi > 0u) {
            const float l0 = (s_lo * inv_gg) / (float)c_lo;
            const float l1 = (s_hi * inv_gg) / (float)c_hi;
            l_nf = (l0 < l1) ? l0 : l1;
        }
    }

    const int32_t nf_ind = lc3_clamp_i32(lc3_nint(8.0f - (16.0f * l_nf)), 0, 7);
    return (uint8_t)nf_ind;
}

/* ---------------- Bitstream Packer (§5.3.14) ---------------- */

static PHON_LC3_NOINLINE int32_t lc3_pack_frame(uint8_t *out, uint16_t nbytes,
                              uint8_t dms_idx, uint8_t sr_idx, uint16_t ne,
                              uint8_t p_bw, uint16_t lastnz_trunc, uint8_t lsb_mode,
                              uint8_t gg_ind, const lc3_sns_params_t *sns, uint8_t nf_ind,
                              uint32_t nbits_res, phon_lc3_enc_scratch_t *sc)
{
    const uint32_t nbits = (uint32_t)nbytes * 8u;
    memset(out, 0, nbytes);

    lc3_side_wr_t wr;
    side_wr_init(&wr, out, nbytes);

    /* 1. Side information */
    const uint8_t nbits_bw = phon_lc3_nbits_bw[sr_idx];
    if (nbits_bw > 0u) {
        side_wr_uint(&wr, p_bw, nbits_bw);
    }
    const uint8_t nbits_lastnz = phon_lc3_nbits_lastnz[dms_idx][sr_idx];
    side_wr_uint(&wr, (uint32_t)((lastnz_trunc >> 1u) - 1u), nbits_lastnz);
    side_wr_bit(&wr, lsb_mode);
    side_wr_uint(&wr, gg_ind, 8u);

    for (uint8_t f = 0u; f < sc->tns_num_filters; ++f) {
        side_wr_bit(&wr, sc->common.tns_active[f]);
    }
    side_wr_bit(&wr, 0u); /* pitch_present = 0 */

    /* 38-bit SNS VQ */
    side_wr_uint(&wr, sns->ind_lf, 5u);
    side_wr_uint(&wr, sns->ind_hf, 5u);
    const uint8_t sub_msb = (uint8_t)(sns->shape_j >> 1u);
    const uint8_t sub_lsb = (uint8_t)(sns->shape_j & 1u);
    side_wr_bit(&wr, sub_msb);
    if (sub_msb == 0u) {
        const uint8_t g_msb = (sub_lsb == 0u) ? sns->gain_i : (uint8_t)(sns->gain_i >> 1u);
        side_wr_uint(&wr, g_msb, 1u);
        side_wr_bit(&wr, sns->ls_a);
        uint32_t joint;
        if (sub_lsb == 0u) {
            joint = ((((2u * sns->idx_b) + sns->ls_b) + 2u) * PHON_LC3_SNS_MPVQ_REG_SZ) + sns->idx_a;
        } else {
            joint = ((uint32_t)(sns->gain_i & 1u) * PHON_LC3_SNS_MPVQ_REG_SZ) + sns->idx_a;
        }
        side_wr_uint(&wr, joint, 25u);
    } else {
        const uint8_t g_msb = (sub_lsb == 0u) ? sns->gain_i : (uint8_t)(sns->gain_i >> 1u);
        side_wr_uint(&wr, g_msb, 2u);
        side_wr_bit(&wr, sns->ls_a);
        uint32_t joint;
        if (sub_lsb == 0u) {
            joint = sns->idx_a;
        } else {
            joint = PHON_LC3_SNS_MPVQ_NEAR_SZ + (uint32_t)(sns->gain_i & 1u) + (2u * sns->idx_a);
        }
        side_wr_uint(&wr, joint, 24u);
    }

    side_wr_uint(&wr, nf_ind, 3u);

    /* 2. Forward Arithmetic Encoding: TNS + Spectral 2-tuples */
    lc3_ac_enc_t ac;
    ac_enc_init(&ac, out, nbytes);

    const uint8_t tns_w = phon_lc3_tns_lpc_weighting(nbits, dms_idx);
    for (uint8_t f = 0u; f < sc->tns_num_filters; ++f) {
        const uint8_t ord = sc->common.tns_order[f];
        if (ord > 0u) {
            ac_enc_sym(&ac, phon_lc3_ac_tns_order_cf[tns_w], (uint8_t)(ord - 1u));
            for (uint8_t k = 0u; k < ord; ++k) {
                const uint8_t q = (uint8_t)(sc->common.tns_rc_idx[f][k] + 8);
                ac_enc_sym(&ac, phon_lc3_ac_tns_coef_cf[k], q);
            }
        }
    }

    const uint32_t rate_flag = phon_lc3_rate_flag(nbits, sr_idx);
    const uint16_t half_ne   = (uint16_t)(ne >> 1u);
    uint32_t c_ctx = 0u;
    uint32_t nlsbs = 0u;

    const int32_t *qspec   = sc->common.u_pcm.qspec;
    uint8_t       *lsb_out = sc->common.u_work.enc_bits.lsb_bits;
    const uint8_t *res_in  = sc->common.u_work.enc_bits.res_bits;

    for (uint16_t k = 0u; k < lastnz_trunc; k = (uint16_t)(k + 2u)) {
        const uint32_t t_base = c_ctx + rate_flag + ((k > half_ne) ? 256u : 0u);
        const int32_t qa = qspec[k];
        const int32_t qb = qspec[k + 1u];
        uint32_t a = (uint32_t)((qa < 0) ? -qa : qa);
        uint32_t b = (uint32_t)((qb < 0) ? -qb : qb);
        uint32_t lev = 0u;
        uint8_t lsb0 = 0u, lsb1 = 0u;

        while (a >= 4u || b >= 4u) {
            const uint32_t lc = (lev < 3u) ? lev : 3u;
            const uint8_t pki = phon_lc3_ac_spec_lookup[t_base + (lc * 1024u)];
            ac_enc_sym(&ac, phon_lc3_ac_spec_cumfreq[pki], 16u);
            if (lsb_mode != 0u && lev == 0u) {
                lsb0 = (uint8_t)(a & 1u);
                lsb1 = (uint8_t)(b & 1u);
            } else {
                side_wr_bit(&wr, a & 1u);
                side_wr_bit(&wr, b & 1u);
            }
            a >>= 1u;
            b >>= 1u;
            ++lev;
        }

        const uint32_t lc = (lev < 3u) ? lev : 3u;
        const uint8_t pki = phon_lc3_ac_spec_lookup[t_base + (lc * 1024u)];
        const uint8_t sym = (uint8_t)(a + (4u * b));
        ac_enc_sym(&ac, phon_lc3_ac_spec_cumfreq[pki], sym);

        uint32_t a_lsb = (uint32_t)((qa < 0) ? -qa : qa);
        uint32_t b_lsb = (uint32_t)((qb < 0) ? -qb : qb);
        if (lsb_mode != 0u && lev > 0u) {
            a_lsb >>= 1u;
            b_lsb >>= 1u;
            lsb_out[nlsbs++] = lsb0;
            if (a_lsb == 0u && qa != 0) {
                lsb_out[nlsbs++] = (qa < 0) ? 1u : 0u;
            }
            lsb_out[nlsbs++] = lsb1;
            if (b_lsb == 0u && qb != 0) {
                lsb_out[nlsbs++] = (qb < 0) ? 1u : 0u;
            }
        }
        if (a_lsb > 0u) {
            side_wr_bit(&wr, (qa < 0) ? 1u : 0u);
        }
        if (b_lsb > 0u) {
            side_wr_bit(&wr, (qb < 0) ? 1u : 0u);
        }

        const uint32_t t_next = (lc <= 1u)
            ? (1u + ((a + b) * (lc + 1u)))
            : (12u + lc);
        c_ctx = ((c_ctx & 15u) << 4u) + t_next;
    }

    const int32_t nbits_ari = ac_enc_bits_used(&ac);
    const int32_t nbits_rem = (int32_t)nbits - ((int32_t)wr.bits_written + nbits_ari);
    if (nbits_rem < 0) {
        return nbits_rem; /* caller retries with tighter truncation */
    }

    if (lsb_mode == 0u) {
        const uint32_t lim = ((uint32_t)nbits_rem < nbits_res) ? (uint32_t)nbits_rem : nbits_res;
        for (uint32_t k = 0u; k < lim; ++k) {
            side_wr_bit(&wr, res_in[k]);
        }
    } else {
        const uint32_t lim = ((uint32_t)nbits_rem < nlsbs) ? (uint32_t)nbits_rem : nlsbs;
        for (uint32_t k = 0u; k < lim; ++k) {
            side_wr_bit(&wr, lsb_out[k]);
        }
    }

    ac_enc_finish(&ac);
    return nbits_rem;
}

/* ---------------- Single-Channel Encode ---------------- */

static PHON_LC3_NOINLINE void lc3_encode_channel(phon_lc3_enc_t *enc, uint8_t ch_idx,
                               const float *in_pcm, phon_lc3_enc_scratch_t *sc,
                               uint8_t *out_frame)
{
    phon_lc3_enc_ch_t *ch = &enc->ch[ch_idx];
    const uint16_t ne     = enc->ne_bins;
    const uint16_t nb     = enc->n_bands;
    const uint16_t nbytes = enc->frame_bytes;
    const uint32_t nbits  = (uint32_t)nbytes * 8u;

    /* 1. Time-domain attack detector (reads u_pcm.pcm_f before MDCT overwrites it) */
    const uint8_t f_att = lc3_detect_attack(ch, enc->dms_idx, enc->sr_idx, nbytes, in_pcm);

    /* 2. Asymmetric MDCT in-place in u_pcm.pcm_f (N bins) -> copy NE bins to spec */
    phon_lc3_mdct_block(in_pcm, enc->dms_idx, enc->sr_idx,
                        ch->mdct_mem, sc->common.u_pcm.pcm_f, &sc->common);
    memcpy(sc->common.spec, sc->common.u_pcm.pcm_f, (size_t)ne * sizeof(float));

    /* 3. Band energies (stored in u_pcm.pcm_f[0..63]) + Bandwidth detection */
    float *band_en = sc->common.u_pcm.pcm_f;
    const uint16_t *offs = phon_lc3_band_offsets[enc->dms_idx][enc->sr_idx];
    for (uint16_t b = 0u; b < nb; ++b) {
        const uint16_t b0 = offs[b];
        uint16_t b1 = offs[b + 1u];
        if (b1 > ne) { b1 = ne; }
        float sum = 0.0f;
        for (uint16_t k = b0; k < b1; ++k) {
            sum += sc->common.spec[k] * sc->common.spec[k];
        }
        const uint16_t bw = (b1 > b0) ? (uint16_t)(b1 - b0) : 1u;
        band_en[b] = sum / (float)bw;
    }

    const uint8_t p_bw = lc3_detect_bandwidth(enc->dms_idx, enc->sr_idx, band_en);

    /* 4. SNS analysis, 2-stage VQ, and in-place inverse shaping */
    lc3_sns_params_t sns;
    lc3_sns_encode(enc->sr_idx, nb, f_att, band_en, sc, &sns);
    phon_lc3_sns_reconstruct_16(sns.ind_lf, sns.ind_hf, sns.shape_j, sns.gain_i,
                                sns.ls_a, sns.idx_a, sns.ls_b, (int32_t)sns.idx_b,
                                sc->common.sns_scf);
    phon_lc3_sns_interpolate_scf(sc->common.sns_scf, nb, true, sc->common.scf);

    for (uint16_t b = 0u; b < nb; ++b) {
        const uint16_t b0 = offs[b];
        uint16_t b1 = offs[b + 1u];
        if (b1 > ne) { b1 = ne; }
        const float g_inv = sc->common.scf[b];
        for (uint16_t k = b0; k < b1; ++k) {
            sc->common.spec[k] *= g_inv;
        }
    }

    /* 5. TNS analysis, quantization, and all-zero filtering */
    const uint32_t nbits_tns = lc3_tns_encode(sc->common.spec, enc->dms_idx, p_bw, nbits, sc);

    /* 6. Spectral bit budget (§5.3.11.2 eq. 100-101) */
    const uint8_t nbits_bw     = phon_lc3_nbits_bw[enc->sr_idx];
    const uint8_t nbits_lastnz = phon_lc3_nbits_lastnz[enc->dms_idx][enc->sr_idx];
    const uint32_t nbits_ari_hdr = (uint32_t)nbits_lastnz +
        ((nbits <= 1280u) ? 3u : ((nbits <= 2560u) ? 4u : 5u));
    const int32_t nbits_budget = (int32_t)nbits -
        (int32_t)(nbits_bw + nbits_tns + 1u + 38u + 8u + 3u + nbits_ari_hdr);

    /* 7. First global gain estimation & quantization (qspec lives in u_pcm.qspec) */
    const int32_t gg_off     = phon_lc3_gg_off(nbits, enc->sr_idx);
    const uint32_t rate_flag = phon_lc3_rate_flag(nbits, enc->sr_idx);
    const uint8_t mode_flag  = phon_lc3_mode_flag(nbits, enc->sr_idx);

    int32_t nbits_est = nbits_budget + lc3_nint(ch->gg_bit_offset);
    if (nbits_est < 16) { nbits_est = 16; }

    int32_t gg_min = 0;
    bool zero_est = false;
    int32_t gg_ind = lc3_estimate_gg_ind(sc->common.spec, ne, gg_off, nbits_est,
                                         sc->common.u_work.td_buf, &gg_min, &zero_est);

    int32_t *qspec = sc->common.u_pcm.qspec;
    float gg     = phon_lc3_pow10f((float)(gg_ind + gg_off) * (1.0f / 28.0f));
    float inv_gg = 1.0f / gg;
    lc3_quantize_spec(sc->common.spec, ne, inv_gg, qspec);

    uint16_t lastnz = 2u, lastnz_trunc = 2u;
    int32_t nbits_spec = 0, nbits_trunc = 0;
    lc3_count_spec_bits(qspec, ne, rate_flag, mode_flag, nbits_budget,
                        &lastnz, &lastnz_trunc, &nbits_spec, &nbits_trunc);

    /* Update smooth bit-offset tracker using pre-requantization stats (§5.3.11.3 eq. 102) */
    if (!zero_est) {
        const float err_b = (float)lc3_clamp_i32(nbits_est - nbits_spec, -40, 40);
        ch->gg_bit_offset = (0.8f * ch->gg_bit_offset) + (0.2f * err_b);
    } else {
        ch->gg_bit_offset = 0.0f;
    }

    /* 8. Global gain adjustment (§5.3.11.7) */
    const int32_t delta  = lc3_adjust_gg_delta(enc->sr_idx, nbits_spec);
    const int32_t delta2 = delta + 2;
    if ((gg_ind < 255 && nbits_spec > nbits_budget) ||
        (gg_ind > 0 && nbits_spec < (nbits_budget - delta2))) {
        if (nbits_spec < (nbits_budget - delta2)) {
            gg_ind -= 1;
        } else if (gg_ind == 254 || nbits_spec < (nbits_budget + delta)) {
            gg_ind += 1;
        } else {
            gg_ind += 2;
        }
        if (gg_ind < gg_min) { gg_ind = gg_min; }
        if (gg_ind > 255)    { gg_ind = 255; }

        gg     = phon_lc3_pow10f((float)(gg_ind + gg_off) * (1.0f / 28.0f));
        inv_gg = 1.0f / gg;
        lc3_quantize_spec(sc->common.spec, ne, inv_gg, qspec);
        lc3_count_spec_bits(qspec, ne, rate_flag, mode_flag, nbits_budget,
                            &lastnz, &lastnz_trunc, &nbits_spec, &nbits_trunc);
    }

    for (uint16_t k = lastnz_trunc; k < ne; ++k) {
        qspec[k] = 0;
    }
    const uint8_t lsb_mode = (mode_flag != 0u && nbits_spec > nbits_budget) ? 1u : 0u;

    /* 9. Residual coding (§5.3.12) */
    uint8_t *res_bits = sc->common.u_work.enc_bits.res_bits;
    uint32_t nbits_res = 0u;
    if (lsb_mode == 0u) {
        const int32_t res_max = (nbits_budget - nbits_trunc) + 4;
        const uint32_t lim = (res_max > 0) ? (uint32_t)res_max : 0u;
        for (uint16_t k = 0u; k < ne && nbits_res < lim; ++k) {
            const int32_t q = qspec[k];
            if (q != 0) {
                res_bits[nbits_res++] = (sc->common.spec[k] >= ((float)q * gg)) ? 1u : 0u;
            }
        }
    }

    /* 10. Noise level estimation (§5.3.13) */
    const uint8_t nf_ind = lc3_estimate_noise_level(sc->common.spec, qspec,
                                                    enc->dms_idx, p_bw, nbytes, inv_gg);

    /* 11. Bitstream packing (with guaranteed zero-overflow guard) */
    while (lc3_pack_frame(out_frame, nbytes, enc->dms_idx, enc->sr_idx, ne,
                          p_bw, lastnz_trunc, lsb_mode, (uint8_t)gg_ind,
                          &sns, nf_ind, nbits_res, sc) < 0) {
        if (lastnz_trunc > 2u) {
            lastnz_trunc = (uint16_t)(lastnz_trunc - 2u);
            qspec[lastnz_trunc]      = 0;
            qspec[lastnz_trunc + 1u] = 0;
        } else {
            qspec[0] = 0;
            qspec[1] = 0;
            (void)lc3_pack_frame(out_frame, nbytes, enc->dms_idx, enc->sr_idx, ne,
                                 p_bw, 2u, 0u, (uint8_t)gg_ind, &sns, nf_ind, 0u, sc);
            break;
        }
    }
}

/* ---------------- Public Encoder API ---------------- */

size_t phon_lc3_enc_state_size(void)
{
    return sizeof(phon_lc3_enc_t);
}

size_t phon_lc3_enc_scratch_size(void)
{
    return sizeof(phon_lc3_enc_scratch_t);
}

int phon_lc3_enc_init(phon_lc3_enc_t *enc, const phon_lc3_cfg_t *cfg)
{
    if (enc == NULL || cfg == NULL) {
        return PHON_LC3_ERR_ARG;
    }

    uint8_t  sr_idx = 0u, dms_idx = 1u;
    uint16_t n = 0u, ne = 0u, z = 0u, nb = 0u, fbytes = 0u;
    const int rc = phon_lc3_resolve_params(cfg, &sr_idx, &dms_idx, &n, &ne, &z, &nb, &fbytes);
    if (rc != PHON_LC3_OK) {
        return rc;
    }

    memset(enc, 0, sizeof(*enc));
    enc->sample_rate_hz = cfg->sample_rate_hz;
    enc->frame_dms      = cfg->frame_dms;
    enc->frame_bytes    = fbytes;
    enc->n_samples      = n;
    enc->ne_bins        = ne;
    enc->z_zeros        = z;
    enc->n_bands        = nb;
    enc->sr_idx         = sr_idx;
    enc->dms_idx        = dms_idx;
    enc->channels       = cfg->channels;
    enc->initialized    = 1u;
    phon_lc3_enc_reset(enc);
    return PHON_LC3_OK;
}

void phon_lc3_enc_reset(phon_lc3_enc_t *enc)
{
    if (enc == NULL) {
        return;
    }
    for (uint8_t c = 0u; c < PHON_LC3_MAX_CHANNELS; ++c) {
        memset(&enc->ch[c], 0, sizeof(enc->ch[c]));
        enc->ch[c].att_pos_prev = -1;
    }
}

int phon_lc3_enc_set_frame_bytes(phon_lc3_enc_t *enc, uint16_t per_ch_bytes)
{
    if (enc == NULL || enc->initialized == 0u) {
        return PHON_LC3_ERR_ARG;
    }
    if (per_ch_bytes < 20u || per_ch_bytes > PHON_LC3_MAX_FRAME_BYTES) {
        return PHON_LC3_ERR_ARG;
    }
    enc->frame_bytes = per_ch_bytes;
    return PHON_LC3_OK;
}

int phon_lc3_enc_frame_i16(phon_lc3_enc_t *enc,
                           phon_lc3_enc_scratch_t *scratch,
                           const int16_t *in_interleaved_pcm,
                           uint8_t *out_bytes,
                           size_t out_cap)
{
    if (enc == NULL || scratch == NULL || in_interleaved_pcm == NULL ||
        out_bytes == NULL || enc->initialized == 0u) {
        return PHON_LC3_ERR_ARG;
    }
    const size_t total_bytes = (size_t)enc->frame_bytes * (size_t)enc->channels;
    if (out_cap < total_bytes) {
        return PHON_LC3_ERR_ARG;
    }

    const uint16_t n  = enc->n_samples;
    const uint8_t  ch = enc->channels;
    float *pcm_f = scratch->common.u_pcm.pcm_f;

    for (uint8_t c = 0u; c < ch; ++c) {
        for (uint16_t i = 0u; i < n; ++i) {
            pcm_f[i] = (float)in_interleaved_pcm[((size_t)i * (size_t)ch) + (size_t)c];
        }
        lc3_encode_channel(enc, c, pcm_f, scratch, out_bytes + ((size_t)c * (size_t)enc->frame_bytes));
    }
    return (int)total_bytes;
}

int phon_lc3_enc_frame_q23(phon_lc3_enc_t *enc,
                           phon_lc3_enc_scratch_t *scratch,
                           const int32_t *in_interleaved_q23,
                           uint8_t *out_bytes,
                           size_t out_cap)
{
    if (enc == NULL || scratch == NULL || in_interleaved_q23 == NULL ||
        out_bytes == NULL || enc->initialized == 0u) {
        return PHON_LC3_ERR_ARG;
    }
    const size_t total_bytes = (size_t)enc->frame_bytes * (size_t)enc->channels;
    if (out_cap < total_bytes) {
        return PHON_LC3_ERR_ARG;
    }

    const uint16_t n  = enc->n_samples;
    const uint8_t  ch = enc->channels;
    float *pcm_f = scratch->common.u_pcm.pcm_f;

    for (uint8_t c = 0u; c < ch; ++c) {
        for (uint16_t i = 0u; i < n; ++i) {
            pcm_f[i] = (float)in_interleaved_q23[((size_t)i * (size_t)ch) + (size_t)c] * (1.0f / 256.0f);
        }
        lc3_encode_channel(enc, c, pcm_f, scratch, out_bytes + ((size_t)c * (size_t)enc->frame_bytes));
    }
    return (int)total_bytes;
}
