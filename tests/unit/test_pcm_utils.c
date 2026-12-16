/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * tests/unit/test_pcm_utils.c
 *
 * Exhaustive host unit tests (ASan + UBSan) for dsp/src/pcm_utils.c.
 */

#include "phon/dsp/pcm_utils.h"
#include "phon/dsp/bt_timestamp.h"

#include <assert.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void test_splicing_i16(void)
{
    /* NULL & zero-length safety */
    phon_pcm_dual_to_single_i16(NULL, NULL, 0u);
    phon_pcm_single_to_dual_i16(NULL, NULL, 0u);
    int16_t dummy[4] = {1, 2, 3, 4};
    phon_pcm_dual_to_single_i16(dummy, NULL, 2u);
    phon_pcm_dual_to_single_i16(NULL, dummy, 2u);
    phon_pcm_dual_to_single_i16(dummy, dummy, 0u);
    phon_pcm_single_to_dual_i16(dummy, NULL, 2u);
    phon_pcm_single_to_dual_i16(NULL, dummy, 2u);
    phon_pcm_single_to_dual_i16(dummy, dummy, 0u);
    assert(dummy[0] == 1 && dummy[1] == 2 && dummy[2] == 3 && dummy[3] == 4);

    /* Out-of-place dual -> single */
    const int16_t stereo_in[] = {
        100, 200,
        -100, -200,
        INT16_MAX, INT16_MAX,
        INT16_MIN, INT16_MIN,
        INT16_MAX, INT16_MIN,
        -1, 0,
        1, 0,
    };
    int16_t mono_out[7] = {0};
    phon_pcm_dual_to_single_i16(mono_out, stereo_in, 7u);
    assert(mono_out[0] == 150);
    assert(mono_out[1] == -150);
    assert(mono_out[2] == INT16_MAX);
    assert(mono_out[3] == INT16_MIN);
    assert(mono_out[4] == -1); /* (32767 + -32768) >> 1 = -1 */
    assert(mono_out[5] == -1); /* (-1 + 0) >> 1 = -1 */
    assert(mono_out[6] == 0);  /* (1 + 0) >> 1 = 0 */

    /* In-place dual -> single (out == in) */
    int16_t inplace[14];
    memcpy(inplace, stereo_in, sizeof(stereo_in));
    phon_pcm_dual_to_single_i16(inplace, inplace, 7u);
    assert(memcmp(inplace, mono_out, sizeof(mono_out)) == 0);

    /* Out-of-place single -> dual */
    int16_t stereo_out[14] = {0};
    phon_pcm_single_to_dual_i16(stereo_out, mono_out, 7u);
    for (size_t i = 0u; i < 7u; ++i) {
        assert(stereo_out[2u * i] == mono_out[i]);
        assert(stereo_out[2u * i + 1u] == mono_out[i]);
    }

    /* In-place single -> dual (out == in) */
    memcpy(inplace, mono_out, sizeof(mono_out));
    phon_pcm_single_to_dual_i16(inplace, inplace, 7u);
    assert(memcmp(inplace, stereo_out, sizeof(stereo_out)) == 0);
}

static void test_splicing_i32(void)
{
    phon_pcm_dual_to_single_i32(NULL, NULL, 0u);
    phon_pcm_single_to_dual_i32(NULL, NULL, 0u);

    const int32_t stereo_in[] = {
        100000, 300000,
        -100000, -300000,
        PHON_PCM_Q23_MAX_VAL, PHON_PCM_Q23_MAX_VAL,
        PHON_PCM_Q23_MIN_VAL, PHON_PCM_Q23_MIN_VAL,
        INT32_MAX, INT32_MAX,
        INT32_MIN, INT32_MIN,
        -1, 0,
    };
    int32_t mono_out[7] = {0};
    phon_pcm_dual_to_single_i32(mono_out, stereo_in, 7u);
    assert(mono_out[0] == 200000);
    assert(mono_out[1] == -200000);
    assert(mono_out[2] == PHON_PCM_Q23_MAX_VAL);
    assert(mono_out[3] == PHON_PCM_Q23_MIN_VAL);
    assert(mono_out[4] == INT32_MAX);
    assert(mono_out[5] == INT32_MIN);
    assert(mono_out[6] == -1);

    /* In-place dual -> single */
    int32_t inplace[14];
    memcpy(inplace, stereo_in, sizeof(stereo_in));
    phon_pcm_dual_to_single_i32(inplace, inplace, 7u);
    assert(memcmp(inplace, mono_out, sizeof(mono_out)) == 0);

    /* Out-of-place single -> dual */
    int32_t stereo_out[14] = {0};
    phon_pcm_single_to_dual_i32(stereo_out, mono_out, 7u);
    for (size_t i = 0u; i < 7u; ++i) {
        assert(stereo_out[2u * i] == mono_out[i]);
        assert(stereo_out[2u * i + 1u] == mono_out[i]);
    }

    /* In-place single -> dual */
    memcpy(inplace, mono_out, sizeof(mono_out));
    phon_pcm_single_to_dual_i32(inplace, inplace, 7u);
    assert(memcmp(inplace, stereo_out, sizeof(stereo_out)) == 0);
}

static void test_silence_and_noise_check(void)
{
    assert(!phon_pcm_silence_check(NULL, 16u, false));
    assert(!phon_pcm_silence_check(NULL, 16u, true));
    assert(!phon_pcm_noise_check(NULL, 16u, false, 10));
    assert(!phon_pcm_noise_check(NULL, 16u, true, 10));

    /* 16-bit silence + trailing odd byte ignored */
    uint8_t buf16[13] = {0};
    buf16[12] = 0x7Fu;
    assert(!phon_pcm_silence_check(buf16, 0u, false));
    assert(!phon_pcm_silence_check(buf16, sizeof(buf16), false));
    buf16[10] = 1u; /* 6th int16_t sample non-zero */
    assert(phon_pcm_silence_check(buf16, sizeof(buf16), false));

    /* 16-bit noise threshold: strictly > thr or < -thr */
    int16_t s16[] = {0, 10, -10, 0};
    assert(!phon_pcm_noise_check(s16, sizeof(s16), false, 10));
    s16[1] = 11;
    assert(phon_pcm_noise_check(s16, sizeof(s16), false, 10));
    s16[1] = 0;
    s16[2] = -11;
    assert(phon_pcm_noise_check(s16, sizeof(s16), false, 10));

    /* Unaligned buffer check (UBSan clean) */
    uint8_t unaligned[9] = {0};
    assert(!phon_pcm_silence_check(unaligned + 1, 8u, true));
    unaligned[5] = 1u;
    assert(phon_pcm_silence_check(unaligned + 1, 8u, true));

    /* 32-bit silence + trailing <4 bytes ignored */
    uint8_t buf32[15] = {0};
    buf32[14] = 0xFFu;
    assert(!phon_pcm_silence_check(buf32, sizeof(buf32), true));
    buf32[8] = 1u;
    assert(phon_pcm_silence_check(buf32, sizeof(buf32), true));

    /* 32-bit noise threshold scales by << 8 */
    int32_t s32[] = {0, 10 * 256, -(10 * 256), 0};
    assert(!phon_pcm_noise_check(s32, sizeof(s32), true, 10));
    s32[1] = 10 * 256 + 1;
    assert(phon_pcm_noise_check(s32, sizeof(s32), true, 10));
    s32[1] = 0;
    s32[2] = -(10 * 256) - 1;
    assert(phon_pcm_noise_check(s32, sizeof(s32), true, 10));
}

static void test_conversions_and_saturation(void)
{
    /* NULL & 0-length safety */
    phon_pcm_i16_to_i32_q23(NULL, NULL, 0u);
    phon_pcm_i32_q23_to_i16_round(NULL, NULL, 0u);
    phon_pcm_i16_to_i32_signext(NULL, NULL, 0u);
    phon_pcm_i32_to_i16_sat(NULL, NULL, 0u);
    phon_pcm_24p_to_i16(NULL, NULL, 0u);
    phon_pcm_24p_to_i32(NULL, NULL, 0u);
    phon_pcm_saturate_q23(NULL, 0u);

    /* Q15 -> Q23 */
    const int16_t in16[] = {0, 1, -1, 12345, -12345, INT16_MAX, INT16_MIN};
    int32_t out32[7] = {0};
    phon_pcm_i16_to_i32_q23(in16, out32, 7u);
    assert(out32[0] == 0);
    assert(out32[1] == 256);
    assert(out32[2] == -256);
    assert(out32[3] == 12345 * 256);
    assert(out32[4] == -12345 * 256);
    assert(out32[5] == 32767 * 256);
    assert(out32[6] == -32768 * 256);

    /* Round-trip Q23 -> Q15 */
    int16_t rt16[7] = {0};
    phon_pcm_i32_q23_to_i16_round(out32, rt16, 7u);
    assert(memcmp(rt16, in16, sizeof(in16)) == 0);

    /* Rounding ties and saturation for Q23 -> Q15 */
    const int32_t round_in[] = {
        127, 128, 255, 256,
        -128, -129, -256, -257,
        0x7FFF80, INT32_MAX,
        -0x800080, -0x800081, INT32_MIN,
    };
    int16_t round_out[13] = {0};
    phon_pcm_i32_q23_to_i16_round(round_in, round_out, 13u);
    assert(round_out[0] == 0);         /* (127 + 128) >> 8 = 0 */
    assert(round_out[1] == 1);         /* (128 + 128) >> 8 = 1 */
    assert(round_out[2] == 1);         /* (255 + 128) >> 8 = 1 */
    assert(round_out[3] == 1);         /* (256 + 128) >> 8 = 1 */
    assert(round_out[4] == 0);         /* (-128 + 128) >> 8 = 0 */
    assert(round_out[5] == -1);        /* (-129 + 128) >> 8 = -1 */
    assert(round_out[6] == -1);        /* (-256 + 128) >> 8 = -1 */
    assert(round_out[7] == -1);        /* (-257 + 128) >> 8 = -1 */
    assert(round_out[8] == INT16_MAX); /* (0x7FFF80 + 128) >> 8 = 0x8000 -> sat 32767 */
    assert(round_out[9] == INT16_MAX);
    assert(round_out[10] == INT16_MIN); /* (-0x800080 + 128) >> 8 = -32768 */
    assert(round_out[11] == INT16_MIN);
    assert(round_out[12] == INT16_MIN);

    /* Sign-extend 16 -> 32 and saturate 32 -> 16 */
    phon_pcm_i16_to_i32_signext(in16, out32, 7u);
    assert(out32[0] == 0 && out32[1] == 1 && out32[2] == -1);
    assert(out32[5] == 32767 && out32[6] == -32768);

    const int32_t sat_in[] = {0, 32767, 32768, INT32_MAX, -32768, -32769, INT32_MIN};
    int16_t sat_out[7] = {0};
    phon_pcm_i32_to_i16_sat(sat_in, sat_out, 7u);
    assert(sat_out[0] == 0);
    assert(sat_out[1] == 32767);
    assert(sat_out[2] == 32767);
    assert(sat_out[3] == 32767);
    assert(sat_out[4] == -32768);
    assert(sat_out[5] == -32768);
    assert(sat_out[6] == -32768);

    /* 3-byte LE packed 24-bit -> 16-bit & 32-bit (5 samples tests both 4-block + tail) */
    const uint8_t p24[5u * 3u] = {
        0xFFu, 0xFFu, 0x7Fu, /* +8388607 -> i16: +32767 */
        0x00u, 0x00u, 0x80u, /* -8388608 -> i16: -32768 */
        0xFFu, 0xFFu, 0xFFu, /* -1       -> i16: -1 */
        0xFFu, 0x00u, 0x00u, /* +255     -> i16: 0 */
        0x34u, 0x12u, 0xABu, /* 0xFFAB1234 (-5565900) -> i16: (int16_t)0xAB12 (-21742) */
    };
    int16_t p24_i16[5] = {0};
    int32_t p24_i32[5] = {0};
    phon_pcm_24p_to_i16(p24, p24_i16, 5u);
    assert(p24_i16[0] == 32767);
    assert(p24_i16[1] == -32768);
    assert(p24_i16[2] == -1);
    assert(p24_i16[3] == 0);
    assert(p24_i16[4] == (int16_t)0xAB12u);

    phon_pcm_24p_to_i32(p24, p24_i32, 5u);
    assert(p24_i32[0] == 8388607);
    assert(p24_i32[1] == -8388608);
    assert(p24_i32[2] == -1);
    assert(p24_i32[3] == 255);
    assert(p24_i32[4] == (int32_t)0xFFAB1234u);

    /* Q23 in-place saturation */
    int32_t q23_buf[] = {
        0,
        PHON_PCM_Q23_MAX_VAL,
        PHON_PCM_Q23_MAX_VAL + 1,
        INT32_MAX,
        PHON_PCM_Q23_MIN_VAL,
        PHON_PCM_Q23_MIN_VAL - 1,
        INT32_MIN,
    };
    phon_pcm_saturate_q23(q23_buf, 7u);
    assert(q23_buf[0] == 0);
    assert(q23_buf[1] == PHON_PCM_Q23_MAX_VAL);
    assert(q23_buf[2] == PHON_PCM_Q23_MAX_VAL);
    assert(q23_buf[3] == PHON_PCM_Q23_MAX_VAL);
    assert(q23_buf[4] == PHON_PCM_Q23_MIN_VAL);
    assert(q23_buf[5] == PHON_PCM_Q23_MIN_VAL);
    assert(q23_buf[6] == PHON_PCM_Q23_MIN_VAL);

    /* In-place container test (shared union buffer) */
    union {
        int16_t s16[8];
        int32_t s32[4];
        uint8_t u8[16];
    } shared;
    memcpy(shared.s16, in16, 4u * sizeof(int16_t));
    phon_pcm_i16_to_i32_q23(shared.s16, shared.s32, 4u);
    assert(shared.s32[0] == 0 && shared.s32[1] == 256 && shared.s32[2] == -256 && shared.s32[3] == 12345 * 256);
    phon_pcm_i32_q23_to_i16_round(shared.s32, shared.s16, 4u);
    assert(memcmp(shared.s16, in16, 4u * sizeof(int16_t)) == 0);
}

static void test_wave9a_peak_rms_fade_udiv_demux(void)
{
    /* Peak & mean-square power */
    const int16_t s16[] = {0, -32768, 16384, -100};
    assert(phon_pcm_peak_i16(s16, 4u) == 32768);
    assert(phon_pcm_peak_i16(NULL, 4u) == 0);
    const float ms16 = phon_pcm_mean_square_i16(s16, 4u);
    assert(ms16 > 3.35e8f && ms16 < 3.36e8f);

    const int32_t s32[] = {0, INT32_MIN, 1000, -500};
    assert(phon_pcm_peak_i32(s32, 4u) == INT32_MAX);
    const int32_t s32_q23[] = {0, -8388608, 4000000, 0};
    assert(phon_pcm_peak_i32(s32_q23, 4u) == 8388608);
    const float ms32 = phon_pcm_mean_square_i32(s32_q23, 4u);
    assert(ms32 > 2.15e13f && ms32 < 2.16e13f);

    /* Q14 fade-in / fade-out (16-bit stereo, 4 frames) */
    int16_t f16[8] = {10000, -10000, 10000, -10000, 10000, -10000, 10000, -10000};
    int32_t g = phon_pcm_fade_in_i16(0, 4096, f16, sizeof(f16), 2u);
    assert(g == PHON_PCM_FADE_GAIN_MAX);
    assert(f16[0] == 2500 && f16[1] == -2500);
    assert(f16[6] == 10000 && f16[7] == -10000);

    int16_t fo16[8] = {10000, -10000, 10000, -10000, 10000, -10000, 10000, -10000};
    g = phon_pcm_fade_out_i16(PHON_PCM_FADE_GAIN_MAX, 4096, fo16, sizeof(fo16), 2u);
    assert(g == 0);
    assert(fo16[0] == 7500 && fo16[6] == 0 && fo16[7] == 0);
    /* value == 0 zeroes entire buffer */
    fo16[0] = 12345;
    assert(phon_pcm_fade_out_i16(0, 4096, fo16, sizeof(fo16), 2u) == 0 && fo16[0] == 0);

    /* Q14 crossfade 16-bit & 32-bit */
    int16_t xin16[4] = {10000, 10000, 10000, 10000};
    int16_t xout16[4] = {10000, 10000, 10000, 10000};
    int16_t xdst16[4] = {0};
    phon_pcm_crossfade_i16(xin16, xout16, xdst16, sizeof(xdst16), 1u);
    for (int i = 0; i < 4; ++i) {
        assert(xdst16[i] == 10000);
    }

    int32_t xin32[4] = {4000000, 4000000, 4000000, 4000000};
    int32_t xout32[4] = {4000000, 4000000, 4000000, 4000000};
    int32_t xdst32[4] = {0};
    phon_pcm_crossfade_i32(xin32, xout32, xdst32, sizeof(xdst32), 1u);
    for (int i = 0; i < 4; ++i) {
        assert(xdst32[i] == 4000000);
    }

    /* Float fade-out / fade-in / xfade */
    int32_t flt32[4] = {100000, -100000, 100000, -100000};
    float gv = phon_pcm_fade_out_f32(flt32, 0.5f, 1.0f, 2, 2, true);
    assert(gv == 0.0f && flt32[0] == 50000 && flt32[1] == -50000 && flt32[2] == 0 && flt32[3] == 0);
    int16_t flt16[4] = {1000, -1000, 1000, -1000};
    gv = phon_pcm_fade_in_f32(flt16, 0.5f, 0.0f, 2, 2, false);
    assert(gv == 1.0f && flt16[0] == 500 && flt16[2] == 1000);

    float fv_in = 0.0f, fv_out = 1.0f;
    int16_t fa[2] = {2000, 2000}, fb[2] = {2000, 2000}, fc[2] = {0};
    phon_pcm_xfade_f32(&fv_in, &fv_out, 0.5f, fa, fb, fc, sizeof(fc), 1u, false);
    assert(fv_in == 1.0f && fv_out == 0.0f && fc[0] == 2000 && fc[1] == 2000);

    /* Unsigned division ceil / half-up round */
    assert(phon_udiv64_u32_ceil(0u, 7u) == 0u);
    assert(phon_udiv64_u32_ceil(7u, 7u) == 1u);
    assert(phon_udiv64_u32_ceil(8u, 7u) == 2u);
    assert(phon_udiv64_u32_ceil(100u, 0u) == 0u);
    assert(phon_udiv64_u32_round(10u, 4u) == 3u); /* 2.5 -> 3 half-up */
    assert(phon_udiv64_u32_round(9u, 4u) == 2u);  /* 2.25 -> 2 */
    assert(phon_udiv64_u32_round(0x100000005ULL, 2u) == 0x80000003ULL);
    assert(phon_udiv32_round(5u, 2u) == 3u);
    assert(phon_udiv32_round(4u, 2u) == 2u);

    /* Container magic probe */
    const uint8_t flac_hdr[4] = {'f', 'L', 'a', 'C'};
    const uint8_t wav_hdr[4]  = {'R', 'I', 'F', 'F'};
    const uint8_t m4a_hdr[8]  = {0, 0, 0, 0x20, 'f', 't', 'y', 'p'};
    const uint8_t ogg_hdr[4]  = {'O', 'g', 'g', 'S'};
    const uint8_t amr_hdr[6]  = {'#', '!', 'A', 'M', 'R', '\n'};
    const uint8_t ape_hdr[4]  = {'M', 'A', 'C', ' '};
    const uint8_t dts_hdr[8]  = {'D', 'T', 'S', 'H', 'D', 'H', 'D', 'R'};
    const uint8_t wma_hdr[8]  = {0x30u, 0x26u, 0xB2u, 0x75u, 0x8Eu, 0x66u, 0xCFu, 0x11u};
    const uint8_t unk_hdr[4]  = {0xFFu, 0xFBu, 0x90u, 0x00u};
    assert(phon_demux_probe_magic(flac_hdr, sizeof(flac_hdr)) == PHON_DEMUX_FMT_FLAC);
    assert(phon_demux_probe_magic(wav_hdr, sizeof(wav_hdr)) == PHON_DEMUX_FMT_WAV);
    assert(phon_demux_probe_magic(m4a_hdr, sizeof(m4a_hdr)) == PHON_DEMUX_FMT_M4A);
    assert(phon_demux_probe_magic(ogg_hdr, sizeof(ogg_hdr)) == PHON_DEMUX_FMT_OGG);
    assert(phon_demux_probe_magic(amr_hdr, sizeof(amr_hdr)) == PHON_DEMUX_FMT_AMR);
    assert(phon_demux_probe_magic(ape_hdr, sizeof(ape_hdr)) == PHON_DEMUX_FMT_APE);
    assert(phon_demux_probe_magic(dts_hdr, sizeof(dts_hdr)) == PHON_DEMUX_FMT_DTS);
    assert(phon_demux_probe_magic(wma_hdr, sizeof(wma_hdr)) == PHON_DEMUX_FMT_WMA);
    assert(phon_demux_probe_magic(unk_hdr, sizeof(unk_hdr)) == PHON_DEMUX_FMT_UNKNOWN);
    assert(phon_demux_probe_magic(NULL, 12u) == PHON_DEMUX_FMT_UNKNOWN);
}

static void test_wave9b_mix_accum_and_bt_timestamp(void)
{
    /* Saturating 16-bit & 24-bit Q23 mix accumulation */
    int16_t m16[4] = {20000, -20000, 1000, -1000};
    const int16_t a16[4] = {20000, -20000, -500, 1500};
    phon_pcm_mix_accum_i16(m16, a16, 4u);
    assert(m16[0] == INT16_MAX && m16[1] == INT16_MIN && m16[2] == 500 && m16[3] == 500);

    int32_t m24[4] = {6000000, -6000000, 100000, -100000};
    const int32_t a24[4] = {5000000, -5000000, -40000, 140000};
    phon_pcm_mix_accum_q23(m24, a24, 4u);
    assert(m24[0] == PHON_PCM_Q23_MAX_VAL && m24[1] == PHON_PCM_Q23_MIN_VAL &&
           m24[2] == 60000 && m24[3] == 40000);

    /* A2DP timestamp steady progression (48 kHz, factor=32, 1 second = 32,000,000 ticks) */
    phon_a2dp_ts_t ts;
    phon_a2dp_ts_init(&ts, 48000, 100u, 32u);
    const uint32_t t0 = phon_a2dp_ts_update(&ts, 1u, 0u);
    assert(t0 == 100u * 625u * 32u);
    const uint32_t t_half = phon_a2dp_ts_update(&ts, 2u, 24000u);
    assert(t_half - t0 == 16000000u);
    const uint32_t t_one = phon_a2dp_ts_update(&ts, 3u, 48000u);
    assert(t_one - t0 == 32000000u);
    assert(phon_a2dp_ts_sample_rate(&ts) == 48000);

    /* A2DP delay-sync convergence (2 consistent positive distance windows of 20 samples) */
    for (int w = 0; w < 2; ++w) {
        for (int i = 0; i < 20; ++i) {
            phon_a2dp_ts_delay_offset_update(&ts, 20);
        }
    }
    assert(ts.delay_sync == 1u && ts.delay_offset == 20);
    /* Advance past 1s -> enters state 2 then state 3 with positive sr offset */
    (void)phon_a2dp_ts_update(&ts, 4u, 48000u);
    assert(ts.delay_sync == 2u);
    const uint32_t t_sync_start = phon_a2dp_ts_update(&ts, 5u, 96000u);
    assert(ts.delay_sync == 3u && ts.sample_rate_offset > 0 && t_sync_start > t_one);
    assert(phon_a2dp_ts_sample_rate(&ts) == 48000 + ts.sample_rate_offset);
    /* Advance past sync_to_dts -> returns cleanly to state 0 with prev_sample_rate_offset saved */
    const uint32_t t_sync_end = phon_a2dp_ts_update(&ts, 6u, ts.sync_to_dts + 128u);
    assert(ts.delay_sync == 0u && ts.sample_rate_offset == 0 && ts.prev_sample_rate_offset > 0);
    assert(t_sync_end > t_sync_start);

    /* eSCO timestamp calculation */
    phon_esco_ts_t esco;
    phon_esco_ts_init(&esco, 12u, 15u, 32u);
    assert(phon_esco_ts_update(&esco, 100u) == 32u * (100u * 625u + 15u * 1000u));
}

int main(void)
{
    test_splicing_i16();
    test_splicing_i32();
    test_silence_and_noise_check();
    test_conversions_and_saturation();
    test_wave9a_peak_rms_fade_udiv_demux();
    test_wave9b_mix_accum_and_bt_timestamp();
    puts("test_pcm_utils: all assertions passed");
    return 0;
}
