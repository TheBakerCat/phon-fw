/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * tests/unit/test_sbc_codec.c — R3c Open C11 SBC & mSBC Codec Verification
 */

#include "phon/dsp/sbc_codec.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const double k_proto4[40] = {
     0.00000000e+00,  5.36548976e-04,  1.49188357e-03,  2.73370904e-03,
     3.83720193e-03,  3.89205149e-03,  1.86581691e-03, -3.06012286e-03,
     1.09137620e-02,  2.04385087e-02,  2.88757392e-02,  3.21939290e-02,
     2.58767811e-02,  6.13245186e-03, -2.88217274e-02, -7.76463494e-02,
     1.35593274e-01,  1.94987841e-01,  2.46636662e-01,  2.81828203e-01,
     2.94315332e-01,  2.81828203e-01,  2.46636662e-01,  1.94987841e-01,
    -1.35593274e-01, -7.76463494e-02, -2.88217274e-02,  6.13245186e-03,
     2.58767811e-02,  3.21939290e-02,  2.88757392e-02,  2.04385087e-02,
    -1.09137620e-02, -3.06012286e-03,  1.86581691e-03,  3.89205149e-03,
     3.83720193e-03,  2.73370904e-03,  1.49188357e-03,  5.36548976e-04,
};

static const double k_proto8[80] = {
     0.00000000e+00,  1.56575398e-04,  3.43256425e-04,  5.54620202e-04,
     8.23919506e-04,  1.13992507e-03,  1.47640169e-03,  1.78371725e-03,
     2.01182542e-03,  2.10371989e-03,  1.99454554e-03,  1.61656283e-03,
     9.02154502e-04, -1.78805361e-04, -1.64973098e-03, -3.49717454e-03,
     5.65949473e-03,  8.02941163e-03,  1.04584443e-02,  1.27472335e-02,
     1.46525263e-02,  1.59045603e-02,  1.62208471e-02,  1.53184106e-02,
     1.29371806e-02,  8.85757540e-03,  2.92408442e-03, -4.91578024e-03,
    -1.46404076e-02, -2.61098752e-02, -3.90751381e-02, -5.31873032e-02,
     6.79989431e-02,  8.29847578e-02,  9.75753918e-02,  1.11196689e-01,
     1.23264548e-01,  1.33264415e-01,  1.40753505e-01,  1.45389847e-01,
     1.46955068e-01,  1.45389847e-01,  1.40753505e-01,  1.33264415e-01,
     1.23264548e-01,  1.11196689e-01,  9.75753918e-02,  8.29847578e-02,
    -6.79989431e-02, -5.31873032e-02, -3.90751381e-02, -2.61098752e-02,
    -1.46404076e-02, -4.91578024e-03,  2.92408442e-03,  8.85757540e-03,
     1.29371806e-02,  1.53184106e-02,  1.62208471e-02,  1.59045603e-02,
     1.46525263e-02,  1.27472335e-02,  1.04584443e-02,  8.02941163e-03,
    -5.65949473e-03, -3.49717454e-03, -1.64973098e-03, -1.78805361e-04,
     9.02154502e-04,  1.61656283e-03,  1.99454554e-03,  2.10371989e-03,
     2.01182542e-03,  1.78371725e-03,  1.47640169e-03,  1.13992507e-03,
     8.23919506e-04,  5.54620202e-04,  3.43256425e-04,  1.56575398e-04,
};

static const int k_ref_off4[4][4] = {
    { -1, 0, 0, 0 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }, { -2, 0, 0, 1 }
};
static const int k_ref_off8[4][8] = {
    { -2, 0, 0, 0, 0, 0, 0, 1 }, { -3, 0, 0, 0, 0, 0, 1, 2 },
    { -4, 0, 0, 0, 0, 0, 1, 2 }, { -4, 0, 0, 0, 0, 0, 1, 2 }
};

static double compute_snr_db(const int16_t *ref, const int16_t *got,
                             size_t n_frames, size_t nch, size_t ch,
                             size_t delay_frames, size_t skip_head)
{
    double sig = 0.0;
    double err = 0.0;
    for (size_t i = skip_head; i + delay_frames < n_frames; ++i) {
        const double r = (double)ref[i * nch + ch];
        const double g = (double)got[(i + delay_frames) * nch + ch];
        const double d = r - g;
        sig += r * r;
        err += d * d;
    }
    if (err < 1e-12) {
        err = 1e-12;
    }
    return 10.0 * log10(sig / err);
}

static void ref_put_bits(uint8_t *buf, size_t *bp, uint32_t v, int n)
{
    for (int i = n - 1; i >= 0; --i) {
        if ((v >> i) & 1u) {
            buf[*bp >> 3] |= (uint8_t)(1u << (7u - (*bp & 7u)));
        }
        (*bp)++;
    }
}

static void ref_calc_bits_ch(const uint8_t *sf, int nsb, int sr_idx, int alloc, int bp, uint8_t *bits)
{
    int bn[8];
    const int *off = (nsb == 8) ? k_ref_off8[sr_idx] : k_ref_off4[sr_idx];
    int max_bn = -100;
    for (int sb = 0; sb < nsb; ++sb) {
        if (alloc == 1) {
            bn[sb] = sf[sb];
        } else if (sf[sb] == 0) {
            bn[sb] = -5;
        } else {
            int l = (int)sf[sb] - off[sb];
            bn[sb] = (l > 0) ? (l >> 1) : l;
        }
        if (bn[sb] > max_bn) max_bn = bn[sb];
    }
    int bitcount = 0, slicecount = 0, bitslice = max_bn + 1;
    do {
        bitslice--;
        bitcount += slicecount;
        slicecount = 0;
        for (int sb = 0; sb < nsb; ++sb) {
            if (bn[sb] > bitslice + 1 && bn[sb] < bitslice + 16) slicecount++;
            else if (bn[sb] == bitslice + 1) slicecount += 2;
        }
    } while (bitcount + slicecount < bp);
    if (bitcount + slicecount == bp) {
        bitcount += slicecount;
        bitslice--;
    }
    for (int sb = 0; sb < nsb; ++sb) {
        if (bn[sb] < bitslice + 2) bits[sb] = 0;
        else {
            int b = bn[sb] - bitslice;
            bits[sb] = (uint8_t)(b > 16 ? 16 : b);
        }
    }
    for (int sb = 0; bitcount < bp && sb < nsb; ++sb) {
        if (bits[sb] >= 2 && bits[sb] < 16) { bits[sb]++; bitcount++; }
        else if (bn[sb] == bitslice + 1 && bp > bitcount + 1) { bits[sb] = 2; bitcount += 2; }
    }
    for (int sb = 0; bitcount < bp && sb < nsb; ++sb) {
        if (bits[sb] < 16) { bits[sb]++; bitcount++; }
    }
}

static void ref_calc_bits_st(const uint8_t sf[2][8], int nsb, int sr_idx, int alloc, int bp, uint8_t bits[2][8])
{
    int bn[2][8];
    const int *off = (nsb == 8) ? k_ref_off8[sr_idx] : k_ref_off4[sr_idx];
    int max_bn = -100;
    for (int ch = 0; ch < 2; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            if (alloc == 1) bn[ch][sb] = sf[ch][sb];
            else if (sf[ch][sb] == 0) bn[ch][sb] = -5;
            else {
                int l = (int)sf[ch][sb] - off[sb];
                bn[ch][sb] = (l > 0) ? (l >> 1) : l;
            }
            if (bn[ch][sb] > max_bn) max_bn = bn[ch][sb];
        }
    }
    int bitcount = 0, slicecount = 0, bitslice = max_bn + 1;
    do {
        bitslice--;
        bitcount += slicecount;
        slicecount = 0;
        for (int ch = 0; ch < 2; ++ch) {
            for (int sb = 0; sb < nsb; ++sb) {
                if (bn[ch][sb] > bitslice + 1 && bn[ch][sb] < bitslice + 16) slicecount++;
                else if (bn[ch][sb] == bitslice + 1) slicecount += 2;
            }
        }
    } while (bitcount + slicecount < bp);
    if (bitcount + slicecount == bp) {
        bitcount += slicecount;
        bitslice--;
    }
    for (int ch = 0; ch < 2; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            if (bn[ch][sb] < bitslice + 2) bits[ch][sb] = 0;
            else {
                int b = bn[ch][sb] - bitslice;
                bits[ch][sb] = (uint8_t)(b > 16 ? 16 : b);
            }
        }
    }
    int sb = 0, ch = 0;
    while (bitcount < bp && sb < nsb) {
        if (bits[ch][sb] >= 2 && bits[ch][sb] < 16) { bits[ch][sb]++; bitcount++; }
        else if (bn[ch][sb] == bitslice + 1 && bp > bitcount + 1) { bits[ch][sb] = 2; bitcount += 2; }
        if (ch == 1) { ch = 0; sb++; } else ch = 1;
    }
    sb = 0; ch = 0;
    while (bitcount < bp && sb < nsb) {
        if (bits[ch][sb] < 16) { bits[ch][sb]++; bitcount++; }
        if (ch == 1) { ch = 0; sb++; } else ch = 1;
    }
}

typedef struct {
    double X[2][80];
} ref_sbc_enc_t;

static size_t ref_sbc_encode_frame(ref_sbc_enc_t *enc,
                                   const int16_t *pcm,
                                   int sr_idx, int blocks, int mode, int alloc, int nsb, int bp,
                                   uint8_t *out)
{
    const int nch = (mode == PHON_SBC_MODE_MONO) ? 1 : 2;
    const int joint = (mode == PHON_SBC_MODE_JOINT_STEREO) ? 1 : 0;
    const double *proto = (nsb == 8) ? k_proto8 : k_proto4;
    static double sb_s[16][2][8];

    for (int blk = 0; blk < blocks; ++blk) {
        for (int ch = 0; ch < nch; ++ch) {
            for (int i = 10 * nsb - 1; i >= nsb; --i) {
                enc->X[ch][i] = enc->X[ch][i - nsb];
            }
            for (int i = 0; i < nsb; ++i) {
                enc->X[ch][i] = (double)pcm[(blk * nsb + (nsb - 1 - i)) * nch + ch];
            }
            double y[16] = { 0 };
            for (int i = 0; i < 2 * nsb; ++i) {
                for (int j = 0; j < 5; ++j) {
                    y[i] += proto[i + 2 * nsb * j] * enc->X[ch][i + 2 * nsb * j];
                }
            }
            for (int k = 0; k < nsb; ++k) {
                double s = 0.0;
                for (int i = 0; i < 2 * nsb; ++i) {
                    s += cos((k + 0.5) * (i - nsb / 2) * M_PI / nsb) * y[i];
                }
                sb_s[blk][ch][k] = s;
            }
        }
    }

    uint8_t join[8] = { 0 };
    uint8_t sf[2][8] = { { 0 } };
    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            double mx = 0.0;
            for (int blk = 0; blk < blocks; ++blk) {
                double v = fabs(sb_s[blk][ch][sb]);
                if (v > mx) mx = v;
            }
            uint8_t s = 0;
            while (s < 15 && mx >= (double)(1 << (s + 1))) s++;
            sf[ch][sb] = s;
        }
    }

    if (joint) {
        for (int sb = 0; sb < nsb - 1; ++sb) {
            double mx_m = 0.0, mx_s = 0.0;
            for (int blk = 0; blk < blocks; ++blk) {
                double m = 0.5 * (sb_s[blk][0][sb] + sb_s[blk][1][sb]);
                double s = 0.5 * (sb_s[blk][0][sb] - sb_s[blk][1][sb]);
                if (fabs(m) > mx_m) mx_m = fabs(m);
                if (fabs(s) > mx_s) mx_s = fabs(s);
            }
            uint8_t sf_m = 0, sf_s = 0;
            while (sf_m < 15 && mx_m >= (double)(1 << (sf_m + 1))) sf_m++;
            while (sf_s < 15 && mx_s >= (double)(1 << (sf_s + 1))) sf_s++;
            if ((sf[0][sb] + sf[1][sb]) > (sf_m + sf_s)) {
                join[sb] = 1;
                sf[0][sb] = sf_m;
                sf[1][sb] = sf_s;
                for (int blk = 0; blk < blocks; ++blk) {
                    double m = 0.5 * (sb_s[blk][0][sb] + sb_s[blk][1][sb]);
                    double s = 0.5 * (sb_s[blk][0][sb] - sb_s[blk][1][sb]);
                    sb_s[blk][0][sb] = m;
                    sb_s[blk][1][sb] = s;
                }
            }
        }
    }

    uint8_t bits[2][8] = { { 0 } };
    if (mode <= PHON_SBC_MODE_DUAL_CHANNEL) {
        for (int ch = 0; ch < nch; ++ch) {
            ref_calc_bits_ch(sf[ch], nsb, sr_idx, alloc, bp, bits[ch]);
        }
    } else {
        ref_calc_bits_st(sf, nsb, sr_idx, alloc, bp, bits);
    }

    const int blk_idx = (blocks / 4) - 1;
    const size_t flen = (size_t)(4 + ((4 * nsb * nch) >> 3) +
        (mode >= PHON_SBC_MODE_STEREO
         ? (((joint ? nsb : 0) + blocks * bp + 7) >> 3)
         : ((blocks * nch * bp + 7) >> 3)));
    memset(out, 0, flen);
    out[0] = PHON_SBC_SYNCWORD;
    out[1] = (uint8_t)((sr_idx << 6) | (blk_idx << 4) | (mode << 2) | (alloc << 1) | (nsb == 8 ? 1 : 0));
    out[2] = (uint8_t)bp;

    size_t bitpos = 32;
    if (joint) {
        for (int sb = 0; sb < nsb; ++sb) ref_put_bits(out, &bitpos, join[sb], 1);
    }
    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) ref_put_bits(out, &bitpos, sf[ch][sb], 4);
    }
    out[3] = phon_sbc_crc8(&out[1], &out[4], (size_t)((joint ? nsb : 0) + 4 * nch * nsb));

    for (int blk = 0; blk < blocks; ++blk) {
        for (int ch = 0; ch < nch; ++ch) {
            for (int sb = 0; sb < nsb; ++sb) {
                int b = bits[ch][sb];
                if (b == 0) continue;
                int levels = (1 << b) - 1;
                double scale = (double)(1 << (sf[ch][sb] + 1));
                int q = (int)floor((sb_s[blk][ch][sb] / scale + 1.0) * (double)levels * 0.5);
                if (q < 0) q = 0;
                if (q >= levels) q = levels - 1;
                ref_put_bits(out, &bitpos, (uint32_t)q, b);
            }
        }
    }
    return flen;
}

static void test_crc8_and_error_cases(void)
{
    const uint8_t b1_b2[2] = { 0x00u, 0x00u };
    const uint8_t sf_zero[4] = { 0u, 0u, 0u, 0u };
    assert(phon_sbc_crc8(b1_b2, sf_zero, 32u) == 0xC5u);

    static phon_msbc_enc_t enc;
    static phon_sbc_dec_t dec;
    phon_msbc_enc_init(&enc);
    assert(phon_msbc_enc_frame_len(26u) == 58u);
    assert(phon_msbc_enc_frame_len(21u) == 48u);
    assert(phon_msbc_enc_frame_len(7u) == 0u);
    assert(phon_msbc_enc_frame_len(97u) == 0u);
    assert(phon_msbc_enc_set_bitpool(&enc, 7u) == PHON_SBC_ERR_ARG);
    assert(phon_msbc_enc_set_bitpool(&enc, 97u) == PHON_SBC_ERR_ARG);
    assert(phon_msbc_enc_set_bitpool(&enc, 21u) == 48);

    int16_t pcm_in[120];
    for (int i = 0; i < 120; ++i) {
        pcm_in[i] = (int16_t)(10000.0 * sin(2.0 * M_PI * 1000.0 * (double)i / 16000.0));
    }
    uint8_t frame[PHON_MSBC_MAX_FRAME_BYTES];
    size_t flen = 0u;
    phon_msbc_enc_set_bitpool(&enc, 26u);
    assert(phon_msbc_enc_encode(&enc, pcm_in, frame, sizeof(frame), &flen) == PHON_SBC_OK);
    assert(flen == 58u);
    assert(frame[0] == 0xADu && frame[1] == 0x00u && frame[2] == 0x00u);
    assert(frame[57] == 0x00u);

    static int16_t pcm_out[128];
    phon_sbc_frame_info_t info;
    size_t consumed = 0u;

    phon_sbc_dec_init(&dec);
    /* Truncated */
    assert(phon_sbc_dec_frame(&dec, frame, 56u, pcm_out, 128u, &info, &consumed) == PHON_SBC_ERR_TRUNCATED);
    /* Bad sync */
    uint8_t bad[58];
    memcpy(bad, frame, 58u);
    bad[0] = 0xAAu;
    assert(phon_sbc_dec_frame(&dec, bad, 58u, pcm_out, 128u, &info, &consumed) == PHON_SBC_ERR_SYNC);
    /* Bad reserved bytes */
    memcpy(bad, frame, 58u);
    bad[1] = 0x01u;
    assert(phon_sbc_dec_frame(&dec, bad, 58u, pcm_out, 128u, &info, &consumed) == PHON_SBC_ERR_FORMAT);
    /* Bad CRC */
    memcpy(bad, frame, 58u);
    bad[3] ^= 0x01u;
    assert(phon_sbc_dec_frame(&dec, bad, 58u, pcm_out, 128u, &info, &consumed) == PHON_SBC_ERR_CRC);
    /* Valid 57-byte packed mSBC frame & 58-byte padded mSBC frame */
    assert(phon_sbc_dec_frame(&dec, frame, 57u, pcm_out, 128u, &info, &consumed) == PHON_SBC_OK);
    assert(consumed == 57u && info.is_msbc == 1u && info.samples_per_channel == 120u);
    assert(phon_sbc_dec_frame(&dec, frame, 58u, pcm_out, 128u, &info, &consumed) == PHON_SBC_OK);
    assert(consumed == 58u);

    /* Packed 57-byte stream (next byte is 0xAD) consumes 57 bytes */
    uint8_t packed2[114];
    memcpy(packed2, frame, 57u);
    memcpy(packed2 + 57u, frame, 57u);
    assert(phon_sbc_dec_frame(&dec, packed2, sizeof(packed2), pcm_out, 128u, &info, &consumed) == PHON_SBC_OK);
    assert(consumed == 57u);
}

static void test_msbc_roundtrip(uint8_t bitpool, double min_snr_db)
{
    enum { N_FRAMES = 20, TOTAL_SAMPLES = N_FRAMES * 120 };
    static int16_t src[TOTAL_SAMPLES];
    static int16_t dst[TOTAL_SAMPLES];
    static uint8_t bs[N_FRAMES * PHON_MSBC_MAX_FRAME_BYTES];
    static phon_msbc_enc_t enc;
    static phon_sbc_dec_t dec;

    for (int i = 0; i < TOTAL_SAMPLES; ++i) {
        src[i] = (int16_t)llround(14000.0 * sin(2.0 * M_PI * 1000.0 * (double)i / 16000.0) +
                                  4000.0 * cos(2.0 * M_PI * 2300.0 * (double)i / 16000.0));
    }

    phon_msbc_enc_init(&enc);
    phon_sbc_dec_init(&dec);
    assert(phon_msbc_enc_set_bitpool(&enc, bitpool) > 0);
    assert(phon_sbc_dec_set_msbc_bitpool(&dec, bitpool) == PHON_SBC_OK);

    size_t bs_len = 0u;
    for (int f = 0; f < N_FRAMES; ++f) {
        size_t flen = 0u;
        assert(phon_msbc_enc_encode(&enc, &src[f * 120], bs + bs_len,
                                    sizeof(bs) - bs_len, &flen) == PHON_SBC_OK);
        assert(flen == phon_msbc_enc_frame_len(bitpool));
        bs_len += flen;
    }

    size_t pos = 0u;
    for (int f = 0; f < N_FRAMES; ++f) {
        phon_sbc_frame_info_t info;
        size_t consumed = 0u;
        assert(phon_sbc_dec_frame(&dec, bs + pos, bs_len - pos,
                                  &dst[f * 120], 120u, &info, &consumed) == PHON_SBC_OK);
        assert(info.is_msbc == 1u && info.bitpool == bitpool);
        assert(info.sample_rate_hz == 16000u && info.samples_per_channel == 120u);
        pos += consumed;
    }
    assert(pos == bs_len);

    const double snr = compute_snr_db(src, dst, TOTAL_SAMPLES, 1u, 0u, 73u, 160u);
    printf("  mSBC round-trip bp=%u (%zu B/frame): SNR=%.2f dB\n",
           (unsigned)bitpool, phon_msbc_enc_frame_len(bitpool), snr);
    assert(snr >= min_snr_db);
}

static void test_sbc_case(const char *label,
                          int sr_idx, int blocks, int mode, int alloc, int nsb, int bp,
                          double min_snr_db)
{
    const int nch = (mode == PHON_SBC_MODE_MONO) ? 1 : 2;
    const int spf = blocks * nsb;
    const int n_frames = 24;
    const size_t total_frames = (size_t)(n_frames * spf);
    static const uint32_t rates[4] = { 16000u, 32000u, 44100u, 48000u };
    const double sr = (double)rates[sr_idx];

    static int16_t src[24 * 128 * 2];
    static int16_t dst[24 * 128 * 2];
    static ref_sbc_enc_t ref_enc;
    static phon_sbc_dec_t dec;
    static uint8_t frame[512];
    for (size_t i = 0; i < total_frames; ++i) {
        const double l = 15000.0 * sin(2.0 * M_PI * 997.0 * (double)i / sr);
        src[i * (size_t)nch + 0u] = (int16_t)llround(l);
        if (nch == 2) {
            const double r = (mode == PHON_SBC_MODE_JOINT_STEREO)
                             ? (14000.0 * sin(2.0 * M_PI * 997.0 * (double)i / sr + 0.15))
                             : (13000.0 * cos(2.0 * M_PI * 1777.0 * (double)i / sr));
            src[i * 2u + 1u] = (int16_t)llround(r);
        }
    }

    memset(&ref_enc, 0, sizeof(ref_enc));
    phon_sbc_dec_init(&dec);

    for (int f = 0; f < n_frames; ++f) {
        const size_t flen = ref_sbc_encode_frame(&ref_enc, &src[(size_t)f * (size_t)spf * (size_t)nch],
                                                 sr_idx, blocks, mode, alloc, nsb, bp, frame);
        phon_sbc_frame_info_t info;
        size_t consumed = 0u;
        assert(phon_sbc_dec_frame(&dec, frame, flen, &dst[(size_t)f * (size_t)spf * (size_t)nch],
                                  (size_t)spf, &info, &consumed) == PHON_SBC_OK);
        assert(consumed == flen);
        assert(info.is_msbc == 0u);
        assert(info.sample_rate_hz == rates[sr_idx]);
        assert(info.blocks == (uint8_t)blocks);
        assert(info.subbands == (uint8_t)nsb);
        assert(info.channels == (uint8_t)nch);
        assert(info.mode == (uint8_t)mode);
        assert(info.allocation == (uint8_t)alloc);
        assert(info.bitpool == (uint8_t)bp);
    }

    const size_t delay = (size_t)(9 * nsb + 1);
    for (int ch = 0; ch < nch; ++ch) {
        const double snr = compute_snr_db(src, dst, total_frames, (size_t)nch, (size_t)ch, delay, 160u);
        printf("  SBC %-22s ch%d: SNR=%.2f dB\n", label, ch, snr);
        assert(snr >= min_snr_db);
    }
}

static size_t make_sbc_header_frame(uint8_t *dst,
                                    int sr_idx, int blocks, int mode, int alloc, int nsb, int bp)
{
    const int nch = (mode == PHON_SBC_MODE_MONO) ? 1 : 2;
    const int joint = (mode == PHON_SBC_MODE_JOINT_STEREO) ? 1 : 0;
    const int blk_idx = (blocks / 4) - 1;
    const size_t flen = (size_t)(4 + ((4 * nsb * nch) >> 3) +
        (mode >= PHON_SBC_MODE_STEREO
         ? (((joint ? nsb : 0) + blocks * bp + 7) >> 3)
         : ((blocks * nch * bp + 7) >> 3)));
    memset(dst, 0x5A, flen);
    dst[0] = PHON_SBC_SYNCWORD;
    dst[1] = (uint8_t)((sr_idx << 6) | (blk_idx << 4) | (mode << 2) | (alloc << 1) | (nsb == 8 ? 1 : 0));
    dst[2] = (uint8_t)bp;
    dst[3] = 0u;
    return flen;
}

static void test_count_frames(void)
{
    assert(phon_sbc_count_frames(NULL, 16u) == 0);
    uint8_t empty[4] = { PHON_SBC_SYNCWORD, 0x9Du, 53u, 0u };
    assert(phon_sbc_count_frames(empty, 0u) == 0);
    assert(phon_sbc_count_frames(empty, 3u) == 0);

    static uint8_t pkt[1024];
    /* Single frame across all 4 channel modes + 4/8 subbands + 4/8/12/16 blocks */
    const int modes[4] = {
        PHON_SBC_MODE_MONO, PHON_SBC_MODE_DUAL_CHANNEL,
        PHON_SBC_MODE_STEREO, PHON_SBC_MODE_JOINT_STEREO
    };
    const int blks[4] = { 4, 8, 12, 16 };
    for (int m = 0; m < 4; ++m) {
        const int nsb = (m == 0) ? 4 : 8;
        const int bp = (m == 0) ? 16 : 36;
        const size_t flen = make_sbc_header_frame(pkt, 3, blks[m], modes[m], PHON_SBC_ALLOC_LOUDNESS, nsb, bp);
        assert(phon_sbc_count_frames(pkt, flen) == 1);
        /* Truncated single frame -> 0 */
        assert(phon_sbc_count_frames(pkt, flen - 1u) == 0);
    }

    /* Multi-frame A2DP payload (5 frames, including varying bitpool) */
    size_t off = 0u;
    for (int i = 0; i < 5; ++i) {
        const int bp = (i == 2) ? 45 : 53;
        off += make_sbc_header_frame(pkt + off, 3, 16, PHON_SBC_MODE_JOINT_STEREO,
                                     PHON_SBC_ALLOC_LOUDNESS, 8, bp);
    }
    assert(phon_sbc_count_frames(pkt, off) == 5);
    /* Trailing truncated 6th frame still returns 5 complete frames */
    const size_t f6 = make_sbc_header_frame(pkt + off, 3, 16, PHON_SBC_MODE_JOINT_STEREO,
                                            PHON_SBC_ALLOC_LOUDNESS, 8, 53);
    assert(phon_sbc_count_frames(pkt, off + f6 - 1u) == 5);
    assert(phon_sbc_count_frames(pkt, off + f6) == 6);

    /* Corrupt syncword rejection */
    uint8_t bad[128];
    const size_t b_len = make_sbc_header_frame(bad, 3, 16, PHON_SBC_MODE_JOINT_STEREO,
                                               PHON_SBC_ALLOC_LOUDNESS, 8, 53);
    bad[0] = 0xAAu;
    assert(phon_sbc_count_frames(bad, b_len) == 0);

    /* 0-bitpool & over-max bitpool rejection */
    make_sbc_header_frame(bad, 3, 16, PHON_SBC_MODE_JOINT_STEREO,
                          PHON_SBC_ALLOC_LOUDNESS, 8, 53);
    bad[2] = 0u;
    assert(phon_sbc_count_frames(bad, b_len) == 0);
    bad[2] = 1u;
    assert(phon_sbc_count_frames(bad, b_len) == 0);
}

int main(void)
{
    printf("=== R3c Open C11 SBC/mSBC Codec Unit Tests ===\n");
    test_crc8_and_error_cases();
    test_count_frames();
    test_msbc_roundtrip(26u, 35.0);
    test_msbc_roundtrip(21u, 35.0);
    test_msbc_roundtrip(8u,  20.0);
    test_msbc_roundtrip(96u, 55.0);

    test_sbc_case("MONO 16k 4sb 8blk SNR",       0,  8, PHON_SBC_MODE_MONO,         PHON_SBC_ALLOC_SNR,      4, 32, 40.0);
    test_sbc_case("DUAL 32k 8sb 12blk LOUD",     1, 12, PHON_SBC_MODE_DUAL_CHANNEL, PHON_SBC_ALLOC_LOUDNESS, 8, 36, 40.0);
    test_sbc_case("STEREO 48k 8sb 16blk LOUD",   3, 16, PHON_SBC_MODE_STEREO,       PHON_SBC_ALLOC_LOUDNESS, 8, 53, 40.0);
    test_sbc_case("JOINT 44.1k 8sb 16blk LOUD",  2, 16, PHON_SBC_MODE_JOINT_STEREO, PHON_SBC_ALLOC_LOUDNESS, 8, 53, 40.0);
    test_sbc_case("JOINT 48k 4sb 4blk SNR",      3,  4, PHON_SBC_MODE_JOINT_STEREO, PHON_SBC_ALLOC_SNR,      4, 32, 38.0);

    printf("ALL SBC/mSBC UNIT TESTS PASSED\n");
    return 0;
}
