/* SPDX-License-Identifier: BSD-3-Clause */
#include "phon/dsp/sbc_codec.h"

#include <string.h>

/*
 * Bluetooth SIG A2DP v1.3 / HFP v1.7 SBC & mSBC Fixed-Point Codec
 *
 * Subband samples S[k] and synthesis FIFO V[i] use Q11 (1.0 == 2048).
 * Synthesis prototype windows D_4, D_8 are stored in Q14.
 * Analysis prototype window C_8 is stored in Q17.
 * Analysis/synthesis cosine matrices A, N are stored in Q15.
 */

static const uint32_t k_sample_rates[4] = { 16000u, 32000u, 44100u, 48000u };

static const int8_t k_offset4[4][4] = {
    { -1,  0,  0,  0 },
    { -2,  0,  0,  1 },
    { -2,  0,  0,  1 },
    { -2,  0,  0,  1 },
};

static const int8_t k_offset8[4][8] = {
    { -2,  0,  0,  0,  0,  0,  0,  1 },
    { -3,  0,  0,  0,  0,  0,  1,  2 },
    { -4,  0,  0,  0,  0,  0,  1,  2 },
    { -4,  0,  0,  0,  0,  0,  1,  2 },
};

/* round(2^32 / ((1 << b) - 1)) for b = 2..16 */
static const uint32_t k_inv_levels_q32[17] = {
    0u, 0u,
    1431655765u, 613566757u, 286331153u, 138547332u,
    68174084u,   33818640u,  16843009u,  8405024u,
    4198404u,    2098177u,   1048832u,   524352u,
    262160u,     131076u,    65537u,
};

static const int16_t k_proto4_d_q14[40] = {
         0,    -35,    -98,   -179,   -251,   -255,   -122,    201,
      -715,  -1339,  -1892,  -2110,  -1696,   -402,   1889,   5089,
     -8886, -12779, -16164, -18470, -19288, -18470, -16164, -12779,
      8886,   5089,   1889,   -402,  -1696,  -2110,  -1892,  -1339,
       715,    201,   -122,   -255,   -251,   -179,    -98,    -35,
};

static const int16_t k_proto8_d_q14[80] = {
         0,    -21,    -45,    -73,   -108,   -149,   -194,   -234,
      -264,   -276,   -261,   -212,   -118,     23,    216,    458,
      -742,  -1052,  -1371,  -1671,  -1921,  -2085,  -2126,  -2008,
     -1696,  -1161,   -383,    644,   1919,   3422,   5122,   6971,
     -8913, -10877, -12789, -14575, -16157, -17467, -18449, -19057,
    -19262, -19057, -18449, -17467, -16157, -14575, -12789, -10877,
      8913,   6971,   5122,   3422,   1919,    644,   -383,  -1161,
     -1696,  -2008,  -2126,  -2085,  -1921,  -1671,  -1371,  -1052,
       742,    458,    216,     23,   -118,   -212,   -261,   -276,
      -264,   -234,   -194,   -149,   -108,    -73,    -45,    -21,
};

static const int16_t k_proto8_c_q17[80] = {
         0,     21,     45,     73,    108,    149,    194,    234,
       264,    276,    261,    212,    118,    -23,   -216,   -458,
       742,   1052,   1371,   1671,   1921,   2085,   2126,   2008,
      1696,   1161,    383,   -644,  -1919,  -3422,  -5122,  -6971,
      8913,  10877,  12789,  14575,  16157,  17467,  18449,  19057,
     19262,  19057,  18449,  17467,  16157,  14575,  12789,  10877,
     -8913,  -6971,  -5122,  -3422,  -1919,   -644,    383,   1161,
      1696,   2008,   2126,   2085,   1921,   1671,   1371,   1052,
      -742,   -458,   -216,    -23,    118,    212,    261,    276,
       264,    234,    194,    149,    108,     73,     45,     21,
};

static const int32_t k_syn_matrix4_q15[8][4] = {
    {  23170, -23170, -23170,  23170 },
    {  12540, -30274,  30274, -12540 },
    {      0,      0,      0,      0 },
    { -12540,  30274, -30274,  12540 },
    { -23170,  23170,  23170, -23170 },
    { -30274, -12540,  12540,  30274 },
    { -32768, -32768, -32768, -32768 },
    { -30274, -12540,  12540,  30274 },
};

static const int32_t k_syn_matrix8_q15[16][8] = {
    {  23170, -23170, -23170,  23170,  23170, -23170, -23170,  23170 },
    {  18205, -32138,   6393,  27246, -27246,  -6393,  32138, -18205 },
    {  12540, -30274,  30274, -12540, -12540,  30274, -30274,  12540 },
    {   6393, -18205,  27246, -32138,  32138, -27246,  18205,  -6393 },
    {      0,      0,      0,      0,      0,      0,      0,      0 },
    {  -6393,  18205, -27246,  32138, -32138,  27246, -18205,   6393 },
    { -12540,  30274, -30274,  12540,  12540, -30274,  30274, -12540 },
    { -18205,  32138,  -6393, -27246,  27246,   6393, -32138,  18205 },
    { -23170,  23170,  23170, -23170, -23170,  23170,  23170, -23170 },
    { -27246,   6393,  32138,  18205, -18205, -32138,  -6393,  27246 },
    { -30274, -12540,  12540,  30274,  30274,  12540, -12540, -30274 },
    { -32138, -27246, -18205,  -6393,   6393,  18205,  27246,  32138 },
    { -32768, -32768, -32768, -32768, -32768, -32768, -32768, -32768 },
    { -32138, -27246, -18205,  -6393,   6393,  18205,  27246,  32138 },
    { -30274, -12540,  12540,  30274,  30274,  12540, -12540, -30274 },
    { -27246,   6393,  32138,  18205, -18205, -32138,  -6393,  27246 },
};

static const int32_t k_ana_matrix8_q15[8][16] = {
    {  23170,  27246,  30274,  32138,  32768,  32138,  30274,  27246,  23170,  18205,  12540,   6393,      0,  -6393, -12540, -18205 },
    { -23170,  -6393,  12540,  27246,  32768,  27246,  12540,  -6393, -23170, -32138, -30274, -18205,      0,  18205,  30274,  32138 },
    { -23170, -32138, -12540,  18205,  32768,  18205, -12540, -32138, -23170,   6393,  30274,  27246,      0, -27246, -30274,  -6393 },
    {  23170, -18205, -30274,   6393,  32768,   6393, -30274, -18205,  23170,  27246, -12540, -32138,      0,  32138,  12540, -27246 },
    {  23170,  18205, -30274,  -6393,  32768,  -6393, -30274,  18205,  23170, -27246, -12540,  32138,      0, -32138,  12540,  27246 },
    { -23170,  32138, -12540, -18205,  32768, -18205, -12540,  32138, -23170,  -6393,  30274, -27246,      0,  27246, -30274,   6393 },
    { -23170,   6393,  12540, -27246,  32768, -27246,  12540,   6393, -23170,  32138, -30274,  18205,      0, -18205,  30274, -32138 },
    {  23170, -27246,  30274, -32138,  32768, -32138,  30274, -27246,  23170, -18205,  12540,  -6393,      0,   6393, -12540,  18205 },
};

static inline uint8_t crc8_step_bits(uint8_t crc, uint8_t byte_val, uint8_t nbits)
{
    for (uint8_t i = 0u; i < nbits; ++i) {
        const uint8_t in_bit = (uint8_t)((byte_val >> (7u - i)) & 1u);
        const uint8_t msb = (uint8_t)((crc >> 7u) & 1u);
        crc = (uint8_t)(crc << 1u);
        if ((in_bit ^ msb) != 0u) {
            crc ^= 0x1Du;
        }
    }
    return crc;
}

uint8_t phon_sbc_crc8(const uint8_t *hdr_b1_b2,
                      const uint8_t *payload,
                      size_t join_and_sf_bits)
{
    if (hdr_b1_b2 == NULL || (join_and_sf_bits > 0u && payload == NULL)) {
        return 0u;
    }
    uint8_t crc = 0x0Fu;
    crc = crc8_step_bits(crc, hdr_b1_b2[0], 8u);
    crc = crc8_step_bits(crc, hdr_b1_b2[1], 8u);

    const size_t full_bytes = join_and_sf_bits >> 3u;
    const uint8_t rem_bits = (uint8_t)(join_and_sf_bits & 7u);
    for (size_t i = 0u; i < full_bytes; ++i) {
        crc = crc8_step_bits(crc, payload[i], 8u);
    }
    if (rem_bits > 0u) {
        crc = crc8_step_bits(crc, payload[full_bytes], rem_bits);
    }
    return crc;
}

static inline uint32_t read_bits(const uint8_t *buf, size_t *bitpos, uint8_t nbits)
{
    uint32_t v = 0u;
    size_t bp = *bitpos;
    for (uint8_t i = 0u; i < nbits; ++i) {
        const uint32_t bit = (uint32_t)((buf[bp >> 3u] >> (7u - (bp & 7u))) & 1u);
        v = (v << 1u) | bit;
        bp++;
    }
    *bitpos = bp;
    return v;
}

static inline void write_bits(uint8_t *buf, size_t *bitpos, uint32_t val, uint8_t nbits)
{
    size_t bp = *bitpos;
    for (uint8_t i = 0u; i < nbits; ++i) {
        const uint32_t bit = (val >> (nbits - 1u - i)) & 1u;
        if (bit != 0u) {
            buf[bp >> 3u] |= (uint8_t)(1u << (7u - (bp & 7u)));
        }
        bp++;
    }
    *bitpos = bp;
}

static inline int16_t clamp_i16(int32_t v)
{
    if (v > 32767)  { return 32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

static void calc_bits_channel(const uint8_t *sf,
                              uint8_t nsb,
                              uint8_t sr_idx,
                              uint8_t alloc,
                              uint8_t bitpool,
                              uint8_t *bits_out)
{
    int16_t bitneed[PHON_SBC_MAX_SUBBANDS];
    const int8_t *off = (nsb == 8u) ? k_offset8[sr_idx] : k_offset4[sr_idx];

    int16_t max_bn = -100;
    for (uint8_t sb = 0u; sb < nsb; ++sb) {
        int16_t bn;
        if (alloc == (uint8_t)PHON_SBC_ALLOC_SNR) {
            bn = (int16_t)sf[sb];
        } else {
            if (sf[sb] == 0u) {
                bn = -5;
            } else {
                const int16_t loudness = (int16_t)sf[sb] - (int16_t)off[sb];
                bn = (loudness > 0) ? (int16_t)(loudness >> 1) : loudness;
            }
        }
        bitneed[sb] = bn;
        if (bn > max_bn) {
            max_bn = bn;
        }
    }

    int16_t bitcount = 0;
    int16_t slicecount = 0;
    int16_t bitslice = (int16_t)(max_bn + 1);
    const int16_t bp = (int16_t)bitpool;

    do {
        bitslice--;
        bitcount = (int16_t)(bitcount + slicecount);
        slicecount = 0;
        for (uint8_t sb = 0u; sb < nsb; ++sb) {
            if ((bitneed[sb] > (bitslice + 1)) && (bitneed[sb] < (bitslice + 16))) {
                slicecount++;
            } else if (bitneed[sb] == (bitslice + 1)) {
                slicecount = (int16_t)(slicecount + 2);
            }
        }
    } while ((bitcount + slicecount) < bp && bitslice > -64);

    if ((bitcount + slicecount) == bp) {
        bitcount = (int16_t)(bitcount + slicecount);
        bitslice--;
    }

    for (uint8_t sb = 0u; sb < nsb; ++sb) {
        if (bitneed[sb] < (bitslice + 2)) {
            bits_out[sb] = 0u;
        } else {
            int16_t b = (int16_t)(bitneed[sb] - bitslice);
            if (b > 16) { b = 16; }
            bits_out[sb] = (uint8_t)b;
        }
    }

    uint8_t sb = 0u;
    while (bitcount < bp && sb < nsb) {
        if (bits_out[sb] >= 2u && bits_out[sb] < 16u) {
            bits_out[sb]++;
            bitcount++;
        } else if (bitneed[sb] == (bitslice + 1) && bp > (bitcount + 1)) {
            bits_out[sb] = 2u;
            bitcount = (int16_t)(bitcount + 2);
        }
        sb++;
    }

    sb = 0u;
    while (bitcount < bp && sb < nsb) {
        if (bits_out[sb] < 16u) {
            bits_out[sb]++;
            bitcount++;
        }
        sb++;
    }
}

static void calc_bits_stereo(const uint8_t sf[PHON_SBC_MAX_CHANNELS][PHON_SBC_MAX_SUBBANDS],
                             uint8_t nsb,
                             uint8_t sr_idx,
                             uint8_t alloc,
                             uint8_t bitpool,
                             uint8_t bits_out[PHON_SBC_MAX_CHANNELS][PHON_SBC_MAX_SUBBANDS])
{
    int16_t bitneed[PHON_SBC_MAX_CHANNELS][PHON_SBC_MAX_SUBBANDS];
    const int8_t *off = (nsb == 8u) ? k_offset8[sr_idx] : k_offset4[sr_idx];

    int16_t max_bn = -100;
    for (uint8_t ch = 0u; ch < 2u; ++ch) {
        for (uint8_t sb = 0u; sb < nsb; ++sb) {
            int16_t bn;
            if (alloc == (uint8_t)PHON_SBC_ALLOC_SNR) {
                bn = (int16_t)sf[ch][sb];
            } else {
                if (sf[ch][sb] == 0u) {
                    bn = -5;
                } else {
                    const int16_t loudness = (int16_t)sf[ch][sb] - (int16_t)off[sb];
                    bn = (loudness > 0) ? (int16_t)(loudness >> 1) : loudness;
                }
            }
            bitneed[ch][sb] = bn;
            if (bn > max_bn) {
                max_bn = bn;
            }
        }
    }

    int16_t bitcount = 0;
    int16_t slicecount = 0;
    int16_t bitslice = (int16_t)(max_bn + 1);
    const int16_t bp = (int16_t)bitpool;

    do {
        bitslice--;
        bitcount = (int16_t)(bitcount + slicecount);
        slicecount = 0;
        for (uint8_t ch = 0u; ch < 2u; ++ch) {
            for (uint8_t sb = 0u; sb < nsb; ++sb) {
                if ((bitneed[ch][sb] > (bitslice + 1)) && (bitneed[ch][sb] < (bitslice + 16))) {
                    slicecount++;
                } else if (bitneed[ch][sb] == (bitslice + 1)) {
                    slicecount = (int16_t)(slicecount + 2);
                }
            }
        }
    } while ((bitcount + slicecount) < bp && bitslice > -64);

    if ((bitcount + slicecount) == bp) {
        bitcount = (int16_t)(bitcount + slicecount);
        bitslice--;
    }

    for (uint8_t ch = 0u; ch < 2u; ++ch) {
        for (uint8_t sb = 0u; sb < nsb; ++sb) {
            if (bitneed[ch][sb] < (bitslice + 2)) {
                bits_out[ch][sb] = 0u;
            } else {
                int16_t b = (int16_t)(bitneed[ch][sb] - bitslice);
                if (b > 16) { b = 16; }
                bits_out[ch][sb] = (uint8_t)b;
            }
        }
    }

    uint8_t sb = 0u;
    uint8_t ch = 0u;
    while (bitcount < bp && sb < nsb) {
        if (bits_out[ch][sb] >= 2u && bits_out[ch][sb] < 16u) {
            bits_out[ch][sb]++;
            bitcount++;
        } else if (bitneed[ch][sb] == (bitslice + 1) && bp > (bitcount + 1)) {
            bits_out[ch][sb] = 2u;
            bitcount = (int16_t)(bitcount + 2);
        }
        if (ch == 1u) {
            ch = 0u;
            sb++;
        } else {
            ch = 1u;
        }
    }

    sb = 0u;
    ch = 0u;
    while (bitcount < bp && sb < nsb) {
        if (bits_out[ch][sb] < 16u) {
            bits_out[ch][sb]++;
            bitcount++;
        }
        if (ch == 1u) {
            ch = 0u;
            sb++;
        } else {
            ch = 1u;
        }
    }
}

static void sbc_synth_4(phon_sbc_dec_t *dec,
                        uint8_t ch,
                        uint8_t blk,
                        int16_t *out_pcm,
                        uint8_t stride)
{
    const int32_t *sb = dec->sb_sample[blk][ch];
    int32_t *fifo = dec->v_fifo[ch];

    const uint8_t slot = (dec->v_slot[ch] == 0u) ? 9u : (uint8_t)(dec->v_slot[ch] - 1u);
    dec->v_slot[ch] = slot;

    int32_t *v_dst = &fifo[(size_t)slot * 8u];
    for (uint8_t i = 0u; i < 8u; ++i) {
        int64_t acc = 0;
        for (uint8_t k = 0u; k < 4u; ++k) {
            acc += (int64_t)sb[k] * (int64_t)k_syn_matrix4_q15[i][k];
        }
        v_dst[i] = (int32_t)((acc + (1LL << 14)) >> 15);
    }

    for (uint8_t m = 0u; m < 4u; ++m) {
        int64_t sum = 0;
        for (uint8_t i = 0u; i < 5u; ++i) {
            const uint8_t s0 = (uint8_t)((slot + 2u * i) % 10u);
            const uint8_t s1 = (uint8_t)((slot + 2u * i + 1u) % 10u);
            const int32_t u0 = fifo[(size_t)s0 * 8u + m];
            const int32_t u1 = fifo[(size_t)s1 * 8u + 4u + m];
            sum += (int64_t)k_proto4_d_q14[8u * i + m] * (int64_t)u0;
            sum += (int64_t)k_proto4_d_q14[8u * i + 4u + m] * (int64_t)u1;
        }
        const int32_t pcm_i = (int32_t)((sum + (1LL << 24)) >> 25);
        out_pcm[(size_t)m * stride] = clamp_i16(pcm_i);
    }
}

static void sbc_synth_8(phon_sbc_dec_t *dec,
                        uint8_t ch,
                        uint8_t blk,
                        int16_t *out_pcm,
                        uint8_t stride)
{
    const int32_t *sb = dec->sb_sample[blk][ch];
    int32_t *fifo = dec->v_fifo[ch];

    const uint8_t slot = (dec->v_slot[ch] == 0u) ? 9u : (uint8_t)(dec->v_slot[ch] - 1u);
    dec->v_slot[ch] = slot;

    int32_t *v_dst = &fifo[(size_t)slot * 16u];
    for (uint8_t i = 0u; i < 16u; ++i) {
        int64_t acc = 0;
        for (uint8_t k = 0u; k < 8u; ++k) {
            acc += (int64_t)sb[k] * (int64_t)k_syn_matrix8_q15[i][k];
        }
        v_dst[i] = (int32_t)((acc + (1LL << 14)) >> 15);
    }

    for (uint8_t m = 0u; m < 8u; ++m) {
        int64_t sum = 0;
        for (uint8_t i = 0u; i < 5u; ++i) {
            const uint8_t s0 = (uint8_t)((slot + 2u * i) % 10u);
            const uint8_t s1 = (uint8_t)((slot + 2u * i + 1u) % 10u);
            const int32_t u0 = fifo[(size_t)s0 * 16u + m];
            const int32_t u1 = fifo[(size_t)s1 * 16u + 8u + m];
            sum += (int64_t)k_proto8_d_q14[16u * i + m] * (int64_t)u0;
            sum += (int64_t)k_proto8_d_q14[16u * i + 8u + m] * (int64_t)u1;
        }
        const int32_t pcm_i = (int32_t)((sum + (1LL << 24)) >> 25);
        out_pcm[(size_t)m * stride] = clamp_i16(pcm_i);
    }
}

int phon_sbc_parse_header(const uint8_t *frame,
                          size_t len,
                          uint8_t msbc_bitpool,
                          phon_sbc_frame_info_t *out_info)
{
    if (frame == NULL || out_info == NULL) {
        return PHON_SBC_ERR_ARG;
    }
    if (len < 4u) {
        return PHON_SBC_ERR_TRUNCATED;
    }

    memset(out_info, 0, sizeof(*out_info));
    const uint8_t sync = frame[0];

    if (sync == PHON_SBC_SYNCWORD) {
        const uint8_t b1 = frame[1];
        const uint8_t bp = frame[2];
        const uint8_t sr_idx = (uint8_t)((b1 >> 6u) & 3u);
        const uint8_t blocks = (uint8_t)(4u * (((b1 >> 4u) & 3u) + 1u));
        const uint8_t mode   = (uint8_t)((b1 >> 2u) & 3u);
        const uint8_t alloc  = (uint8_t)((b1 >> 1u) & 1u);
        const uint8_t nsb    = ((b1 & 1u) != 0u) ? 8u : 4u;
        const uint8_t nch    = (mode == (uint8_t)PHON_SBC_MODE_MONO) ? 1u : 2u;
        const uint8_t joint  = (mode == (uint8_t)PHON_SBC_MODE_JOINT_STEREO) ? 1u : 0u;
        const uint16_t max_bp = (uint16_t)((mode <= (uint8_t)PHON_SBC_MODE_DUAL_CHANNEL)
                                           ? (16u * nsb)
                                           : (32u * nsb));
        if (bp < 2u || bp > 250u || (uint16_t)bp > max_bp) {
            return PHON_SBC_ERR_FORMAT;
        }

        uint16_t flen = (uint16_t)(4u + ((4u * (uint16_t)nsb * (uint16_t)nch) >> 3u));
        if (mode >= (uint8_t)PHON_SBC_MODE_STEREO) {
            flen = (uint16_t)(flen + (((joint ? nsb : 0u) + (uint16_t)blocks * bp + 7u) >> 3u));
        } else {
            flen = (uint16_t)(flen + (((uint16_t)blocks * nch * bp + 7u) >> 3u));
        }

        out_info->is_msbc = 0u;
        out_info->sr_idx = sr_idx;
        out_info->sample_rate_hz = k_sample_rates[sr_idx];
        out_info->blocks = blocks;
        out_info->subbands = nsb;
        out_info->channels = nch;
        out_info->mode = mode;
        out_info->allocation = alloc;
        out_info->bitpool = bp;
        out_info->payload_bytes = flen;
        out_info->frame_bytes = flen;
        out_info->samples_per_channel = (uint16_t)((uint16_t)blocks * (uint16_t)nsb);
        return PHON_SBC_OK;
    }

    if (sync == PHON_MSBC_SYNCWORD) {
        if (frame[1] != 0x00u || frame[2] != 0x00u) {
            return PHON_SBC_ERR_FORMAT;
        }
        const uint8_t bp = (msbc_bitpool == 0u) ? PHON_MSBC_DEFAULT_BITPOOL : msbc_bitpool;
        if (bp < PHON_MSBC_MIN_BITPOOL || bp > PHON_MSBC_MAX_BITPOOL) {
            return PHON_SBC_ERR_FORMAT;
        }
        const uint16_t payload_len = (uint16_t)(8u + (((uint16_t)bp * PHON_MSBC_BLOCKS + 7u) >> 3u));
        const uint16_t wire_len = (bp == PHON_MSBC_DEFAULT_BITPOOL) ? PHON_MSBC_FRAME_BYTES_BP26 : payload_len;

        out_info->is_msbc = 1u;
        out_info->sr_idx = 0u;
        out_info->sample_rate_hz = PHON_MSBC_SAMPLE_RATE_HZ;
        out_info->blocks = PHON_MSBC_BLOCKS;
        out_info->subbands = PHON_MSBC_SUBBANDS;
        out_info->channels = 1u;
        out_info->mode = (uint8_t)PHON_SBC_MODE_MONO;
        out_info->allocation = (uint8_t)PHON_SBC_ALLOC_LOUDNESS;
        out_info->bitpool = bp;
        out_info->payload_bytes = payload_len;
        out_info->frame_bytes = wire_len;
        out_info->samples_per_channel = PHON_MSBC_SAMPLES_PER_FRAME;
        return PHON_SBC_OK;
    }

    return PHON_SBC_ERR_SYNC;
}

int phon_sbc_count_frames(const uint8_t *data, size_t len)
{
    if (data == NULL || len < 4u) {
        return 0;
    }

    phon_sbc_frame_info_t info;
    size_t pos = 0u;
    int count = 0;

    while ((pos + 4u) <= len) {
        if (data[pos] != PHON_SBC_SYNCWORD) {
            break;
        }
        if (phon_sbc_parse_header(data + pos, len - pos, 0u, &info) != PHON_SBC_OK ||
            info.frame_bytes < 4u ||
            (pos + (size_t)info.frame_bytes) > len) {
            break;
        }
        count++;
        pos += (size_t)info.frame_bytes;
    }

    return count;
}

void phon_sbc_dec_init(phon_sbc_dec_t *dec)
{
    if (dec == NULL) {
        return;
    }
    memset(dec, 0, sizeof(*dec));
    dec->msbc_bitpool = PHON_MSBC_DEFAULT_BITPOOL;
    dec->initialized = 1u;
}

void phon_sbc_dec_reset(phon_sbc_dec_t *dec)
{
    if (dec == NULL) {
        return;
    }
    const uint8_t bp = (dec->msbc_bitpool >= PHON_MSBC_MIN_BITPOOL &&
                        dec->msbc_bitpool <= PHON_MSBC_MAX_BITPOOL)
                       ? dec->msbc_bitpool
                       : PHON_MSBC_DEFAULT_BITPOOL;
    memset(dec, 0, sizeof(*dec));
    dec->msbc_bitpool = bp;
    dec->initialized = 1u;
}

int phon_sbc_dec_set_msbc_bitpool(phon_sbc_dec_t *dec, uint8_t bitpool)
{
    if (dec == NULL || bitpool < PHON_MSBC_MIN_BITPOOL || bitpool > PHON_MSBC_MAX_BITPOOL) {
        return PHON_SBC_ERR_ARG;
    }
    dec->msbc_bitpool = bitpool;
    return PHON_SBC_OK;
}

int phon_sbc_dec_frame(phon_sbc_dec_t *dec,
                       const uint8_t *frame,
                       size_t len,
                       int16_t *out_pcm,
                       size_t max_frames_per_ch,
                       phon_sbc_frame_info_t *out_info,
                       size_t *out_consumed)
{
    if (dec == NULL || frame == NULL || out_pcm == NULL) {
        return PHON_SBC_ERR_ARG;
    }
    if (dec->initialized == 0u) {
        phon_sbc_dec_init(dec);
    }

    phon_sbc_frame_info_t info;
    const int hdr_rc = phon_sbc_parse_header(frame, len, dec->msbc_bitpool, &info);
    if (hdr_rc != PHON_SBC_OK) {
        return hdr_rc;
    }

    if (len < info.payload_bytes) {
        return PHON_SBC_ERR_TRUNCATED;
    }

    size_t consumed = info.payload_bytes;
    if (info.is_msbc != 0u && info.bitpool == PHON_MSBC_DEFAULT_BITPOOL) {
        if (len >= PHON_MSBC_FRAME_BYTES_BP26 && frame[57] != PHON_MSBC_SYNCWORD) {
            consumed = PHON_MSBC_FRAME_BYTES_BP26;
        }
        info.frame_bytes = (uint16_t)consumed;
    }

    const uint8_t nsb = info.subbands;
    const uint8_t nch = info.channels;
    const uint8_t joint = (info.mode == (uint8_t)PHON_SBC_MODE_JOINT_STEREO) ? 1u : 0u;
    const size_t crc_bits = (size_t)(joint ? nsb : 0u) + (size_t)(4u * nch * nsb);
    const uint8_t calc_crc = phon_sbc_crc8(&frame[1], &frame[4], crc_bits);
    if (calc_crc != frame[3]) {
        return PHON_SBC_ERR_CRC;
    }

    if (max_frames_per_ch < info.samples_per_channel) {
        return PHON_SBC_ERR_ARG;
    }

    if (dec->last_subbands != nsb) {
        memset(dec->v_fifo, 0, sizeof(dec->v_fifo));
        dec->v_slot[0] = 0u;
        dec->v_slot[1] = 0u;
        dec->last_subbands = nsb;
    }

    size_t bitpos = 32u;
    uint8_t join_flags[PHON_SBC_MAX_SUBBANDS] = { 0 };
    if (joint != 0u) {
        for (uint8_t sb = 0u; sb < nsb; ++sb) {
            join_flags[sb] = (uint8_t)read_bits(frame, &bitpos, 1u);
        }
    }

    uint8_t sf[PHON_SBC_MAX_CHANNELS][PHON_SBC_MAX_SUBBANDS];
    for (uint8_t ch = 0u; ch < nch; ++ch) {
        for (uint8_t sb = 0u; sb < nsb; ++sb) {
            sf[ch][sb] = (uint8_t)read_bits(frame, &bitpos, 4u);
        }
    }

    uint8_t bits[PHON_SBC_MAX_CHANNELS][PHON_SBC_MAX_SUBBANDS];
    if (info.mode <= (uint8_t)PHON_SBC_MODE_DUAL_CHANNEL) {
        for (uint8_t ch = 0u; ch < nch; ++ch) {
            calc_bits_channel(sf[ch], nsb, info.sr_idx, info.allocation, info.bitpool, bits[ch]);
        }
    } else {
        calc_bits_stereo(sf, nsb, info.sr_idx, info.allocation, info.bitpool, bits);
    }

    for (uint8_t blk = 0u; blk < info.blocks; ++blk) {
        for (uint8_t ch = 0u; ch < nch; ++ch) {
            for (uint8_t sb = 0u; sb < nsb; ++sb) {
                const uint8_t b = bits[ch][sb];
                if (b == 0u) {
                    dec->sb_sample[blk][ch][sb] = 0;
                    continue;
                }
                const uint32_t q = read_bits(frame, &bitpos, b);
                const int32_t levels = (int32_t)((1u << b) - 1u);
                const int32_t num = (int32_t)(2u * q + 1u) - levels;
                const uint8_t shift = (uint8_t)(20u - sf[ch][sb]);
                const int64_t prod = (int64_t)num * (int64_t)(uint64_t)k_inv_levels_q32[b];
                const int64_t half = 1LL << (shift - 1u);
                dec->sb_sample[blk][ch][sb] = (int32_t)((prod >= 0) ? ((prod + half) >> shift)
                                                                    : -(((-prod) + half) >> shift));
            }
        }
    }

    if (joint != 0u) {
        for (uint8_t blk = 0u; blk < info.blocks; ++blk) {
            for (uint8_t sb = 0u; sb < (uint8_t)(nsb - 1u); ++sb) {
                if (join_flags[sb] != 0u) {
                    const int32_t m = dec->sb_sample[blk][0][sb];
                    const int32_t s = dec->sb_sample[blk][1][sb];
                    dec->sb_sample[blk][0][sb] = m + s;
                    dec->sb_sample[blk][1][sb] = m - s;
                }
            }
        }
    }

    for (uint8_t blk = 0u; blk < info.blocks; ++blk) {
        int16_t *blk_out = out_pcm + ((size_t)blk * nsb * nch);
        for (uint8_t ch = 0u; ch < nch; ++ch) {
            if (nsb == 4u) {
                sbc_synth_4(dec, ch, blk, blk_out + ch, nch);
            } else {
                sbc_synth_8(dec, ch, blk, blk_out + ch, nch);
            }
        }
    }

    dec->last_info = info;
    if (out_info != NULL) {
        *out_info = info;
    }
    if (out_consumed != NULL) {
        *out_consumed = consumed;
    }
    return PHON_SBC_OK;
}

size_t phon_msbc_enc_frame_len(uint8_t bitpool)
{
    if (bitpool < PHON_MSBC_MIN_BITPOOL || bitpool > PHON_MSBC_MAX_BITPOOL) {
        return 0u;
    }
    if (bitpool == PHON_MSBC_DEFAULT_BITPOOL) {
        return PHON_MSBC_FRAME_BYTES_BP26;
    }
    return (size_t)(((bitpool * PHON_MSBC_BLOCKS + 7u) >> 3u) + 8u);
}

void phon_msbc_enc_init(phon_msbc_enc_t *enc)
{
    if (enc == NULL) {
        return;
    }
    memset(enc, 0, sizeof(*enc));
    enc->bitpool = PHON_MSBC_DEFAULT_BITPOOL;
    enc->initialized = 1u;
}

void phon_msbc_enc_reset(phon_msbc_enc_t *enc)
{
    if (enc == NULL) {
        return;
    }
    const uint8_t bp = (enc->bitpool >= PHON_MSBC_MIN_BITPOOL &&
                        enc->bitpool <= PHON_MSBC_MAX_BITPOOL)
                       ? enc->bitpool
                       : PHON_MSBC_DEFAULT_BITPOOL;
    memset(enc, 0, sizeof(*enc));
    enc->bitpool = bp;
    enc->initialized = 1u;
}

int phon_msbc_enc_set_bitpool(phon_msbc_enc_t *enc, uint8_t bitpool)
{
    if (enc == NULL || bitpool < PHON_MSBC_MIN_BITPOOL || bitpool > PHON_MSBC_MAX_BITPOOL) {
        return PHON_SBC_ERR_ARG;
    }
    enc->bitpool = bitpool;
    return (int)phon_msbc_enc_frame_len(bitpool);
}

static void msbc_analyze_8(phon_msbc_enc_t *enc, uint8_t blk, const int16_t *pcm8)
{
    const uint8_t slot = (enc->x_slot == 0u) ? 9u : (uint8_t)(enc->x_slot - 1u);
    enc->x_slot = slot;

    int16_t *x_dst = &enc->x_fifo[(size_t)slot * 8u];
    for (uint8_t i = 0u; i < 8u; ++i) {
        x_dst[i] = pcm8[7u - i];
    }

    int32_t y[16];
    for (uint8_t i = 0u; i < 16u; ++i) {
        const uint8_t sub_slot = (uint8_t)((slot + (i >> 3u)) % 10u);
        const uint8_t off_in_slot = (uint8_t)(i & 7u);
        int32_t sum = 0;
        for (uint8_t j = 0u; j < 5u; ++j) {
            const uint8_t s_idx = (uint8_t)((sub_slot + 2u * j) % 10u);
            const int32_t x_val = (int32_t)enc->x_fifo[(size_t)s_idx * 8u + off_in_slot];
            sum += (int32_t)k_proto8_c_q17[16u * j + i] * x_val;
        }
        y[i] = sum; /* Q17 */
    }

    int32_t *sb_out = enc->sb_sample[blk];
    for (uint8_t k = 0u; k < 8u; ++k) {
        int64_t acc = 0;
        for (uint8_t i = 0u; i < 16u; ++i) {
            acc += (int64_t)y[i] * (int64_t)k_ana_matrix8_q15[k][i];
        }
        /* Q17 * Q15 = Q32 -> shift right by 21 -> Q11 */
        sb_out[k] = (int32_t)((acc + (1LL << 20)) >> 21);
    }
}

int phon_msbc_enc_encode(phon_msbc_enc_t *enc,
                         const int16_t *pcm_120,
                         uint8_t *out_frame,
                         size_t out_cap,
                         size_t *out_len)
{
    if (enc == NULL || pcm_120 == NULL || out_frame == NULL) {
        return PHON_SBC_ERR_ARG;
    }
    if (enc->initialized == 0u) {
        phon_msbc_enc_init(enc);
    }
    const size_t flen = phon_msbc_enc_frame_len(enc->bitpool);
    if (flen == 0u || out_cap < flen) {
        return PHON_SBC_ERR_ARG;
    }

    for (uint8_t blk = 0u; blk < PHON_MSBC_BLOCKS; ++blk) {
        msbc_analyze_8(enc, blk, pcm_120 + ((size_t)blk * 8u));
    }

    uint8_t sf[PHON_MSBC_SUBBANDS];
    for (uint8_t sb = 0u; sb < PHON_MSBC_SUBBANDS; ++sb) {
        int32_t max_abs = 0;
        for (uint8_t blk = 0u; blk < PHON_MSBC_BLOCKS; ++blk) {
            int32_t v = enc->sb_sample[blk][sb];
            if (v < 0) { v = -v; }
            if (v > max_abs) { max_abs = v; }
        }
        uint8_t s = 0u;
        while (s < 15u && max_abs >= ((int32_t)1 << (s + 12u))) {
            s++;
        }
        sf[sb] = s;
    }

    uint8_t bits[PHON_MSBC_SUBBANDS];
    calc_bits_channel(sf, PHON_MSBC_SUBBANDS, 0u, (uint8_t)PHON_SBC_ALLOC_LOUDNESS, enc->bitpool, bits);

    memset(out_frame, 0, flen);
    out_frame[0] = PHON_MSBC_SYNCWORD;
    out_frame[1] = 0x00u;
    out_frame[2] = 0x00u;

    size_t bitpos = 32u;
    for (uint8_t sb = 0u; sb < PHON_MSBC_SUBBANDS; ++sb) {
        write_bits(out_frame, &bitpos, sf[sb], 4u);
    }
    out_frame[3] = phon_sbc_crc8(&out_frame[1], &out_frame[4], 32u);

    for (uint8_t blk = 0u; blk < PHON_MSBC_BLOCKS; ++blk) {
        for (uint8_t sb = 0u; sb < PHON_MSBC_SUBBANDS; ++sb) {
            const uint8_t b = bits[sb];
            if (b == 0u) {
                continue;
            }
            const int32_t levels = (int32_t)((1u << b) - 1u);
            const uint8_t shift = (uint8_t)(sf[sb] + 13u);
            const int64_t scaled = (int64_t)enc->sb_sample[blk][sb] + (1LL << (sf[sb] + 12u));
            int64_t q = (scaled * (int64_t)levels) >> shift;
            if (q < 0) { q = 0; }
            if (q >= levels) { q = levels - 1; }
            write_bits(out_frame, &bitpos, (uint32_t)q, b);
        }
    }

    if (out_len != NULL) {
        *out_len = flen;
    }
    return PHON_SBC_OK;
}
