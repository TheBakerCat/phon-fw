/*
 * tests/unit/test_lc3_dec.c — R3b Open C11 LC3 Decoder Verification & 50k Fuzzer
 */

#include "phon/dsp/lc3_dec.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern const uint16_t phon_lc3_n_samples[2][5];
extern const uint16_t phon_lc3_ne_bins[2][5];
extern const uint16_t phon_lc3_z_zeros[2][5];
extern const uint16_t phon_lc3_ac_spec_cumfreq[16][17];

/* ---------------- Test Reference Backward + Forward AC Encoder ---------------- */

typedef struct {
    uint8_t *buf;
    uint16_t len;
    uint16_t bp_side;
    uint8_t  bit_pos;
    uint8_t  overflow;
    uint32_t low;
    uint32_t range;
    uint16_t bp;
    uint8_t  carry;
    uint8_t  cache;
    int32_t  cached_len;
} test_lc3_enc_bs_t;

static void enc_bs_init(test_lc3_enc_bs_t *bs, uint8_t *buf, uint16_t len)
{
    memset(buf, 0, len);
    bs->buf = buf;
    bs->len = len;
    bs->bp_side = (uint16_t)(len - 1u);
    bs->bit_pos = 0u;
    bs->overflow = 0u;
    bs->low = 0u;
    bs->range = 0x00FFFFFFu;
    bs->bp = 0u;
    bs->carry = 0u;
    bs->cache = 0u;
    bs->cached_len = -1;
}

static void enc_write_bit_back(test_lc3_enc_bs_t *bs, uint8_t b)
{
    if (bs->bp_side >= bs->len) { bs->overflow = 1u; return; }
    if (b & 1u) {
        bs->buf[bs->bp_side] |= (uint8_t)(1u << bs->bit_pos);
    }
    if (bs->bit_pos == 7u) {
        bs->bit_pos = 0u;
        if (bs->bp_side == 0u) { bs->bp_side = bs->len; }
        else { --bs->bp_side; }
    } else {
        ++bs->bit_pos;
    }
}

static void enc_write_bits_back(test_lc3_enc_bs_t *bs, uint32_t v, uint8_t nbits)
{
    for (uint8_t i = 0u; i < nbits; ++i) {
        enc_write_bit_back(bs, (uint8_t)((v >> i) & 1u));
    }
}

static void enc_ac_shift(test_lc3_enc_bs_t *bs)
{
    const uint8_t ov = (bs->low > 0x00FFFFFFu) ? 1u : 0u;
    if (bs->low < 0x00FF0000u || ov) {
        if (bs->cached_len >= 0) {
            if (bs->bp < bs->len) { bs->buf[bs->bp++] = (uint8_t)(bs->cache + ov); }
            while (bs->cached_len > 0) {
                if (bs->bp < bs->len) { bs->buf[bs->bp++] = (uint8_t)(0xFFu + ov); }
                --bs->cached_len;
            }
        }
        bs->cache = (uint8_t)((bs->low >> 16u) & 0xFFu);
        bs->cached_len = 0;
    } else {
        ++bs->cached_len;
    }
    bs->low = (bs->low << 8u) & 0x00FFFFFFu;
}

static void enc_ac_sym(test_lc3_enc_bs_t *bs, const uint16_t *cum_freq, uint16_t sym, uint16_t nsym)
{
    const uint32_t tmp = bs->range >> 14u;
    bs->low += cum_freq[sym] * tmp;
    if ((sym + 1u) < nsym) {
        bs->range = (uint32_t)(cum_freq[sym + 1u] - cum_freq[sym]) * tmp;
    } else {
        bs->range -= cum_freq[sym] * tmp;
    }
    while (bs->range < 0x00010000u) {
        bs->range <<= 8u;
        enc_ac_shift(bs);
    }
}

static void enc_ac_uni(test_lc3_enc_bs_t *bs, uint32_t val, uint8_t nbits)
{
    static const uint16_t k_bin_cum[3] = { 0u, 8192u, 16384u };
    for (uint8_t i = 0u; i < nbits; ++i) {
        enc_ac_sym(bs, k_bin_cum, (uint16_t)((val >> i) & 1u), 2u);
    }
}

static void enc_ac_finish(test_lc3_enc_bs_t *bs)
{
    for (int i = 0; i < 4; ++i) { enc_ac_shift(bs); }
}

static int encode_test_frame(uint8_t sr_idx, uint8_t dms_idx, uint16_t nbytes,
                             const int32_t *qspec, uint16_t lastnz, uint8_t gg_ind,
                             uint8_t *out_bytes)
{
    test_lc3_enc_bs_t bs;
    enc_bs_init(&bs, out_bytes, nbytes);

    static const uint8_t k_bw_bits[5] = { 0u, 1u, 2u, 2u, 3u };
    const uint16_t ne = phon_lc3_ne_bins[dms_idx][sr_idx];
    uint8_t lastnz_bits = 1u;
    uint16_t half_ne = (uint16_t)(ne / 2u);
    while ((1u << lastnz_bits) < (half_ne > 1u ? half_ne : 2u) && lastnz_bits < 10u) {
        ++lastnz_bits;
    }
    if (lastnz < 2u) { lastnz = 2u; }
    if (lastnz > ne) { lastnz = ne; }

    /* Write side info in exact backward order matching lc3_decode_channel() */
    if (k_bw_bits[sr_idx] > 0u) {
        enc_write_bits_back(&bs, sr_idx, k_bw_bits[sr_idx]);
    }
    enc_write_bits_back(&bs, (uint32_t)((lastnz / 2u) - 1u), lastnz_bits);
    enc_write_bit_back(&bs, 0u);          /* lsb_mode = 0 */
    enc_write_bits_back(&bs, gg_ind, 8u); /* global gain */
    const uint8_t num_tns = (sr_idx >= 2u) ? 2u : 1u;
    for (uint8_t f = 0u; f < num_tns; ++f) {
        enc_write_bit_back(&bs, 0u);      /* tns_weight */
    }
    enc_write_bit_back(&bs, 0u);          /* ltpf_flag = 0 */
    /* SNS idx: use lf_idx=16 (flat zeros), hf_idx=16 (flat zeros), gain=0 -> 1.0x gain! */
    const uint32_t flat_sns = (16u) | (16u << 5u);
    enc_write_bits_back(&bs, flat_sns, 32u);
    enc_write_bits_back(&bs, 7u, 3u);     /* nf_ind = 7 -> small noise (0.0625) */

    /* Forward arithmetic stream: TNS orders = 0 */
    static const uint16_t k_tns_ord_cum[10] = {
        0u, 7000u, 9000u, 10800u, 12400u, 13700u, 14700u, 15400u, 15900u, 16384u
    };
    for (uint8_t f = 0u; f < num_tns; ++f) {
        enc_ac_sym(&bs, k_tns_ord_cum, 0u, 9u);
    }

    uint8_t ctx = (uint8_t)((nbytes >= 120u) ? 10u : ((nbytes >= 60u) ? 5u : 1u));
    for (uint16_t k = 0u; k < lastnz; k += 2u) {
        for (uint16_t sub = 0u; sub < 2u && (k + sub) < ne; ++sub) {
            const int32_t v = qspec[k + sub];
            const int32_t av = (v < 0) ? -v : v;
            const uint16_t model_idx = (uint16_t)(ctx & 0x0Fu);
            const uint16_t sym = (av >= 15) ? 15u : (uint16_t)av;
            enc_ac_sym(&bs, phon_lc3_ac_spec_cumfreq[model_idx], sym, 16u);
            if (av >= 15) {
                int32_t rem = av - 15;
                if (rem >= 15) {
                    enc_ac_uni(&bs, 15u, 4u);
                    enc_ac_uni(&bs, (uint32_t)(rem - 15), 6u);
                } else {
                    enc_ac_uni(&bs, (uint32_t)rem, 4u);
                }
            }
            if (av > 0) {
                enc_write_bit_back(&bs, (v < 0) ? 1u : 0u);
                ctx = (uint8_t)((av > 8) ? 14 : (av + 2));
            } else {
                ctx = (uint8_t)(ctx > 0u ? (ctx - 1u) : 0u);
            }
        }
    }
    enc_ac_finish(&bs);
    return (bs.overflow || bs.bp > bs.bp_side) ? -1 : 0;
}

/* ---------------- Tests ---------------- */

static void test_imdct_tdac_all_sizes(void)
{
    static const uint16_t k_n[9] = { 60u, 80u, 120u, 160u, 180u, 240u, 320u, 360u, 480u };
    static const uint16_t k_z[9] = { 14u, 30u,  28u,  60u,  42u,  90u, 120u,  84u, 180u };

    phon_lc3_scratch_t sc;
    for (size_t idx = 0u; idx < 9u; ++idx) {
        const uint16_t n = k_n[idx];
        const uint16_t z = k_z[idx];
        float stream[PHON_LC3_MAX_SAMPLES * 6u];
        for (size_t i = 0u; i < (size_t)n * 6u; ++i) {
            stream[i] = 0.5f * sinf(2.0f * 3.14159265f * 7.0f * (float)i / (float)n)
                      + 0.25f * cosf(2.0f * 3.14159265f * 13.0f * (float)i / (float)n);
        }

        float ola[PHON_LC3_MAX_OLA];
        memset(ola, 0, sizeof(ola));

        double max_err = 0.0;
        for (size_t blk = 0u; blk < 4u; ++blk) {
            float spec[PHON_LC3_MAX_SAMPLES];
            float out[PHON_LC3_MAX_SAMPLES];
            phon_lc3_mdct_forward_ref(&stream[blk * n], n, z, spec);
            phon_lc3_imdct_block(spec, n, z, ola, out, &sc);
            if (blk >= 1u) {
                /* Frame blk output matches stream[blk * n .. blk * n + n - 1] cleanly */
                for (uint16_t i = 0u; i < n; ++i) {
                    const double err = fabs((double)out[i] - (double)stream[blk * n + i]);
                    if (err > max_err) { max_err = err; }
                }
            }
        }
        assert(max_err < 1.0e-4);
    }
    printf("  [PASS] IMDCT+MDCT TDAC reconstruction exact (<1e-4) across all 9 block sizes\n");
}

static void test_codec_configs_and_sine_roundtrip(void)
{
    static const uint32_t k_srs[6] = { 8000u, 16000u, 24000u, 32000u, 44100u, 48000u };
    static const uint16_t k_dms[2] = { 75u, 100u };

    phon_lc3_dec_t dec;
    phon_lc3_scratch_t sc;

    for (size_t si = 0u; si < 6u; ++si) {
        for (size_t di = 0u; di < 2u; ++di) {
            for (uint8_t ch = 1u; ch <= 2u; ++ch) {
                phon_lc3_cfg_t cfg = {
                    .sample_rate_hz = k_srs[si],
                    .frame_dms      = k_dms[di],
                    .frame_bytes    = 120u,
                    .channels       = ch,
                    .fade_in_ms     = 10u,
                };
                assert(phon_lc3_dec_init(&dec, &cfg) == PHON_LC3_OK);

                const uint8_t sr_idx = (si >= 4u) ? 4u : (uint8_t)si;
                const uint16_t n = dec.n_samples;
                float pcm_in[PHON_LC3_MAX_SAMPLES * 4u];
                for (size_t i = 0u; i < (size_t)n * 4u; ++i) {
                    pcm_in[i] = 0.25f * sinf(2.0f * 3.14159265f * 4.0f * (float)i / (float)n);
                }

                uint8_t pkt[2u * PHON_LC3_MAX_FRAME_BYTES];
                int16_t pcm_i16[PHON_LC3_MAX_SAMPLES * 2u];
                int32_t pcm_q23[PHON_LC3_MAX_SAMPLES * 2u];

                for (size_t blk = 0u; blk < 3u; ++blk) {
                    float spec[PHON_LC3_MAX_SAMPLES];
                    int32_t qspec[PHON_LC3_MAX_CODED_BINS];
                    phon_lc3_mdct_forward_ref(&pcm_in[blk * n], n, dec.z_zeros, spec);

                    /* Use gg_ind = 180 -> gg = 1.0 (quant step = 1.0 at scf = 1.0) */
                    memset(qspec, 0, sizeof(qspec));
                    uint16_t lastnz = 2u;
                    for (uint16_t k = 0u; k < dec.ne_bins; ++k) {
                        const int32_t q = (int32_t)lroundf(spec[k] * 4.0f);
                        qspec[k] = q;
                        if (q != 0 && (uint16_t)(k + 2u) > lastnz) {
                            lastnz = (uint16_t)((k + 2u) & ~1u);
                        }
                    }
                    /* gg_ind = 180 - round(log2(4)/0.118640) = 180 - 17 = 163 -> 0.246x scale */
                    for (uint8_t c = 0u; c < ch; ++c) {
                        assert(encode_test_frame(sr_idx, (uint8_t)di, 120u,
                                                 qspec, lastnz, 163u, &pkt[c * 120u]) == 0);
                    }
                    assert(phon_lc3_dec_frame_i16(&dec, &sc, pkt, (size_t)ch * 120u, pcm_i16) == PHON_LC3_OK);
                    assert(phon_lc3_dec_frame_q23(&dec, &sc, pkt, (size_t)ch * 120u, pcm_q23) == PHON_LC3_OK);
                }

                /* Verify non-trivial reconstructed sine energy after convergence */
                double rms = 0.0;
                for (uint16_t i = 0u; i < n; ++i) {
                    const double s = (double)pcm_i16[i * ch] / 32768.0;
                    rms += s * s;
                }
                rms = sqrt(rms / (double)n);
                assert(rms > 0.02 && rms < 0.60);
            }
        }
    }

    /* Invalid configurations must be cleanly rejected */
    phon_lc3_cfg_t bad = { .sample_rate_hz = 11025u, .frame_dms = 100u, .frame_bytes = 80u, .channels = 1u };
    assert(phon_lc3_dec_init(&dec, &bad) == PHON_LC3_ERR_UNSUPPORTED);
    bad.sample_rate_hz = 48000u;
    bad.frame_dms = 50u;
    assert(phon_lc3_dec_init(&dec, &bad) == PHON_LC3_ERR_UNSUPPORTED);

    printf("  [PASS] All 24 sample-rate/duration/channel configs & bitstream round-trip passed\n");
}

static void test_bfi_plc_and_recovery(void)
{
    phon_lc3_dec_t dec;
    phon_lc3_scratch_t sc;
    phon_lc3_cfg_t cfg = {
        .sample_rate_hz = 48000u,
        .frame_dms      = 100u,
        .frame_bytes    = 120u,
        .channels       = 2u,
        .fade_in_ms     = 10u,
    };
    assert(phon_lc3_dec_init(&dec, &cfg) == PHON_LC3_OK);

    int32_t qspec[PHON_LC3_MAX_CODED_BINS];
    memset(qspec, 0, sizeof(qspec));
    qspec[20] = 64;
    qspec[21] = -32;
    uint8_t pkt[240];
    assert(encode_test_frame(4u, 1u, 120u, qspec, 24u, 175u, &pkt[0]) == 0);
    assert(encode_test_frame(4u, 1u, 120u, qspec, 24u, 175u, &pkt[120]) == 0);

    int16_t pcm[960];
    assert(phon_lc3_dec_frame_i16(&dec, &sc, pkt, 240u, pcm) == PHON_LC3_OK);
    assert(phon_lc3_dec_frame_i16(&dec, &sc, pkt, 240u, pcm) == PHON_LC3_OK);

    float prev_att = 1.0f;
    for (int f = 0; f < 10; ++f) {
        assert(phon_lc3_dec_frame_i16(&dec, &sc, NULL, 0u, pcm) == PHON_LC3_BFI_CONCEALED);
        assert(dec.ch[0].plc_att < prev_att);
        prev_att = dec.ch[0].plc_att;
    }

    assert(phon_lc3_dec_frame_i16(&dec, &sc, pkt, 240u, pcm) == PHON_LC3_OK);
    assert(dec.ch[0].plc_loss_count == 0u);
    printf("  [PASS] BFI PLC decay & post-loss recovery ramp passed\n");
}

static void test_fuzz_50000_frames(void)
{
    phon_lc3_dec_t dec;
    phon_lc3_scratch_t sc;
    uint32_t rng = 0xCAFEBABEu;
    uint8_t fuzz_buf[2u * PHON_LC3_MAX_FRAME_BYTES];
    int16_t pcm16[PHON_LC3_MAX_SAMPLES * 2u];
    int32_t pcm24[PHON_LC3_MAX_SAMPLES * 2u];

    static const uint32_t k_srs[6] = { 8000u, 16000u, 24000u, 32000u, 44100u, 48000u };
    for (uint32_t iter = 0u; iter < 50000u; ++iter) {
        if ((iter % 1000u) == 0u) {
            rng = (rng * 1664525u) + 1013904223u;
            const uint32_t sr = k_srs[(rng >> 3u) % 6u];
            const uint16_t dms = ((rng >> 7u) & 1u) ? 100u : 75u;
            const uint8_t ch = ((rng >> 9u) & 1u) ? 2u : 1u;
            const uint16_t fbytes = (uint16_t)(20u + ((rng >> 12u) % 280u));
            phon_lc3_cfg_t cfg = {
                .sample_rate_hz = sr,
                .frame_dms      = dms,
                .frame_bytes    = fbytes,
                .channels       = ch,
                .fade_in_ms     = 10u,
            };
            assert(phon_lc3_dec_init(&dec, &cfg) == PHON_LC3_OK);
        }

        rng = (rng * 1664525u) + 1013904223u;
        const size_t nbytes = ((rng & 0x1Fu) == 0u) ? 0u
                            : ((rng & 0x1Fu) == 1u) ? 15u
                            : ((size_t)dec.frame_bytes * dec.channels);
        for (size_t j = 0u; j < nbytes; j += 4u) {
            rng = (rng * 1664525u) + 1013904223u;
            fuzz_buf[j] = (uint8_t)(rng & 0xFFu);
            if (j + 1u < nbytes) { fuzz_buf[j + 1u] = (uint8_t)((rng >> 8u) & 0xFFu); }
            if (j + 2u < nbytes) { fuzz_buf[j + 2u] = (uint8_t)((rng >> 16u) & 0xFFu); }
            if (j + 3u < nbytes) { fuzz_buf[j + 3u] = (uint8_t)((rng >> 24u) & 0xFFu); }
        }

        if ((iter & 1u) == 0u) {
            const int rc = phon_lc3_dec_frame_i16(&dec, &sc,
                                                 nbytes ? fuzz_buf : NULL, nbytes, pcm16);
            assert(rc == PHON_LC3_OK || rc == PHON_LC3_BFI_CONCEALED);
        } else {
            const int rc = phon_lc3_dec_frame_q23(&dec, &sc,
                                                 nbytes ? fuzz_buf : NULL, nbytes, pcm24);
            assert(rc == PHON_LC3_OK || rc == PHON_LC3_BFI_CONCEALED);
        }
    }
    printf("  [PASS] 50,000-frame ASan+UBSan fuzzer completed cleanly\n");
}

int main(void)
{
    printf("=== R3b Open LC3 Decoder Tests ===\n");
    assert(phon_lc3_dec_state_size() == sizeof(phon_lc3_dec_t));
    assert(phon_lc3_dec_scratch_size() == sizeof(phon_lc3_scratch_t));
    test_imdct_tdac_all_sizes();
    test_codec_configs_and_sine_roundtrip();
    test_bfi_plc_and_recovery();
    test_fuzz_50000_frames();
    return 0;
}
