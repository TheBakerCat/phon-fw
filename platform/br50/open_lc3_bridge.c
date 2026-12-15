/*
 * platform/br50/open_lc3_bridge.c
 *
 * R3b Independent Open C11 LC3 Decoder & Encoder Bridge
 * (replaces closed lib_lc3_codec.a + lib_jl_codec_common.a).
 *
 * Implements the exact JieLi LC3_CODEC_OPS ABI expected by:
 *   - media.a(lc3_dec.c.o) via get_lc3_dec_ops()
 *   - platform/br50/lea_mic.c via get_lc3_enc_ops()
 *
 * Supports 8 / 16 / 24 / 32 / 44.1 / 48 kHz, 7.5 ms & 10 ms, 1 & 2 ch,
 * 16-bit PCM (if_s24 == 0) & 24-bit Q23 (if_s24 != 0), dynamic bitrate/frame
 * length reconfiguration, L / R / LR_MEAN channel mixing, partial output mode,
 * and BFI PLC. Dynamically sizes I/O buffers from LC3_CODEC_INFO to minimize
 * BR50 RAM0 vmalloc pressure during simultaneous LE Audio playback + mic uplink.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/dsp/lc3_dec.h"
#include "phon/dsp/lc3_enc.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "codec/lc3_codec_api.h"

#define PHON_LC3_BRIDGE_MAX_IN   (PHON_LC3_MAX_FRAME_BYTES * PHON_LC3_MAX_CHANNELS)
#define PHON_LC3_BRIDGE_MAX_OUT  (PHON_LC3_MAX_SAMPLES * PHON_LC3_MAX_CHANNELS * 4u)

static void open_lc3_io_caps(const LC3_CODEC_INFO *info, u32 *out_pcm_cap, u32 *out_pkt_cap)
{
    if (info == NULL) {
        *out_pcm_cap = PHON_LC3_BRIDGE_MAX_OUT;
        *out_pkt_cap = PHON_LC3_BRIDGE_MAX_IN;
        return;
    }
    const u32 nch = (info->nch >= 2u) ? 2u : 1u;
    const u32 dms = (info->fr_dms == 75u) ? 75u : 100u;
    u32 sr = info->sr;
    if (sr == 44100u || sr == 0u || sr > 48000u) {
        sr = 48000u;
    }
    u32 n_smp = (sr * dms) / 10000u;
    if (n_smp == 0u || n_smp > PHON_LC3_MAX_SAMPLES) {
        n_smp = PHON_LC3_MAX_SAMPLES;
    }
    const u32 sample_bytes = (info->if_s24 == 0u) ? 2u : 4u;
    u32 pcm_cap = n_smp * nch * sample_bytes;
    pcm_cap = (pcm_cap + 3u) & ~3u;
    *out_pcm_cap = pcm_cap;
    *out_pkt_cap = PHON_LC3_MAX_FRAME_BYTES * nch;
}

/* ---------------- Open LC3 Decoder Bridge (get_lc3_dec_ops) ---------------- */

typedef struct {
    phon_lc3_dec_t        dec;
    LC3_CODEC_IO         io;
    LC3_CODEC_INFO       info;
    LC3_DEC_CH_OPUT_PARA ch_para;
    uint32_t             decode_mode;
    uint32_t             total_frame_bytes;
    uint32_t             out_cap;
    uint32_t             rx_cap;
    uint16_t             out_pos;
    uint16_t             out_len;
    uint32_t             tail[]; /* [0 .. out_cap-1]: out_buf, [out_cap .. +rx_cap]: rx_buf */
} phon_sdk_lc3_ctx_t;

static inline uint8_t *dec_out_buf(phon_sdk_lc3_ctx_t *ctx)
{
    return (uint8_t *)ctx->tail;
}

static inline uint8_t *dec_rx_buf(phon_sdk_lc3_ctx_t *ctx)
{
    return ((uint8_t *)ctx->tail) + ctx->out_cap;
}

static u32 open_lc3_need_dcbuf_size(void *para)
{
    u32 pcm_cap = 0u, pkt_cap = 0u;
    open_lc3_io_caps((const LC3_CODEC_INFO *)para, &pcm_cap, &pkt_cap);
    return (u32)sizeof(phon_sdk_lc3_ctx_t) + pcm_cap + pkt_cap;
}

static u32 open_lc3_need_stbuf_size(void *para)
{
    (void)para;
    /* lc3_decoder_run() asserts zalloc(need_stbuf_size) != NULL, so return exact scratch size. */
    return (u32)phon_lc3_dec_scratch_size();
}

static u32 open_lc3_open(void *work_buf, const LC3_CODEC_IO *audioIO, void *para)
{
    if (work_buf == NULL || audioIO == NULL || para == NULL) {
        return 1u;
    }
    phon_sdk_lc3_ctx_t *ctx = (phon_sdk_lc3_ctx_t *)work_buf;
    const LC3_CODEC_INFO *info = (const LC3_CODEC_INFO *)para;
    u32 pcm_cap = 0u, pkt_cap = 0u;
    open_lc3_io_caps(info, &pcm_cap, &pkt_cap);
    memset(ctx, 0, sizeof(*ctx) + pcm_cap + pkt_cap);
    ctx->io      = *audioIO;
    ctx->info    = *info;
    ctx->out_cap = pcm_cap;
    ctx->rx_cap  = pkt_cap;
    ctx->ch_para.mode = LC3_NORMAL_CH;
    ctx->ch_para.pL = 8192;
    ctx->ch_para.pR = 8192;

    const uint16_t nch = (info->nch >= 2u) ? 2u : 1u;
    const uint16_t dms = (info->fr_dms == 75u) ? 75u : 100u;
    uint32_t total_br = info->br;
    if (total_br == 0u) {
        total_br = 96000u * nch;
    }
    uint32_t fbytes = (total_br * dms) / 80000u;
    if (fbytes < (uint32_t)(20u * nch)) {
        fbytes = (uint32_t)(20u * nch);
    }
    if (fbytes > pkt_cap) {
        fbytes = pkt_cap;
    }
    ctx->total_frame_bytes = fbytes;

    phon_lc3_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = info->sr;
    cfg.frame_dms      = dms;
    cfg.frame_bytes    = (uint16_t)(fbytes / nch);
    cfg.bitrate_bps    = total_br;
    cfg.channels       = (uint8_t)nch;
    cfg.fade_in_ms     = 10u;

    if (phon_lc3_dec_init(&ctx->dec, &cfg) != PHON_LC3_OK) {
        return 1u;
    }
    return 0u;
}

static u32 open_lc3_flush_output(phon_sdk_lc3_ctx_t *ctx)
{
    if (ctx->io.output_data == NULL || ctx->out_pos >= ctx->out_len) {
        ctx->out_pos = 0u;
        ctx->out_len = 0u;
        return 0u;
    }
    uint8_t *out_buf = dec_out_buf(ctx);
    while (ctx->out_pos < ctx->out_len) {
        const u16 rem = (u16)(ctx->out_len - ctx->out_pos);
        const u16 wrote = ctx->io.output_data(ctx->io.priv, out_buf + ctx->out_pos, rem);
        if (wrote == 0u) {
            return (ctx->decode_mode != 0u) ? 0u : 1u;
        }
        ctx->out_pos = (u16)(ctx->out_pos + ((wrote <= rem) ? wrote : rem));
    }
    ctx->out_pos = 0u;
    ctx->out_len = 0u;
    return 0u;
}

static u32 open_lc3_run(void *work_buf, void *scratch)
{
    if (work_buf == NULL || scratch == NULL) {
        return 1u;
    }
    phon_sdk_lc3_ctx_t *ctx = (phon_sdk_lc3_ctx_t *)work_buf;
    if (ctx->out_pos < ctx->out_len) {
        (void)open_lc3_flush_output(ctx);
        if (ctx->out_pos < ctx->out_len) {
            return 0u;
        }
    }
    if (ctx->io.input_data == NULL) {
        return LC3_ERROR_NO_DATA;
    }

    uint8_t *rx_buf  = dec_rx_buf(ctx);
    uint8_t *out_buf = dec_out_buf(ctx);
    const u16 need = (u16)ctx->total_frame_bytes;
    const u16 got = ctx->io.input_data(ctx->io.priv, rx_buf, need);
    if (got == 0u) {
        return LC3_ERROR_NO_DATA;
    }

    const uint8_t *frame_ptr = (got == need) ? rx_buf : NULL;
    const size_t   frame_len = (got == need) ? (size_t)got : 0u;
    const uint16_t n = ctx->dec.n_samples;
    const uint8_t  nch = ctx->dec.channels;
    const uint32_t out_mode = ctx->ch_para.mode;

    if (ctx->info.if_s24 == 0u) {
        int16_t *pcm16 = (int16_t *)(void *)out_buf;
        if (phon_lc3_dec_frame_i16(&ctx->dec, (phon_lc3_scratch_t *)scratch,
                                   frame_ptr, frame_len, pcm16) < 0) {
            return LC3_ERROR_FRLEN_MISMATCH;
        }
        if (nch == 2u && out_mode != LC3_NORMAL_CH) {
            for (uint16_t i = 0u; i < n; ++i) {
                const int32_t l = pcm16[(2u * i)];
                const int32_t r = pcm16[(2u * i) + 1u];
                int32_t m = l;
                if (out_mode == LC3_R_OUT) {
                    m = r;
                } else if (out_mode == LC3_LR_MEAN) {
                    m = ((l * (int32_t)ctx->ch_para.pL) + (r * (int32_t)ctx->ch_para.pR)) >> 14;
                }
                if (m > 32767)  { m = 32767; }
                if (m < -32768) { m = -32768; }
                pcm16[i] = (int16_t)m;
            }
            ctx->out_len = (uint16_t)(n * sizeof(int16_t));
        } else {
            ctx->out_len = (uint16_t)(n * nch * sizeof(int16_t));
        }
    } else {
        int32_t *pcm24 = (int32_t *)(void *)out_buf;
        if (phon_lc3_dec_frame_q23(&ctx->dec, (phon_lc3_scratch_t *)scratch,
                                   frame_ptr, frame_len, pcm24) < 0) {
            return LC3_ERROR_FRLEN_MISMATCH;
        }
        if (nch == 2u && out_mode != LC3_NORMAL_CH) {
            for (uint16_t i = 0u; i < n; ++i) {
                const int64_t l = pcm24[(2u * i)];
                const int64_t r = pcm24[(2u * i) + 1u];
                int64_t m = l;
                if (out_mode == LC3_R_OUT) {
                    m = r;
                } else if (out_mode == LC3_LR_MEAN) {
                    m = ((l * (int64_t)ctx->ch_para.pL) + (r * (int64_t)ctx->ch_para.pR)) >> 14;
                }
                if (m > 8388607)  { m = 8388607; }
                if (m < -8388608) { m = -8388608; }
                pcm24[i] = (int32_t)m;
            }
            ctx->out_len = (uint16_t)(n * sizeof(int32_t));
        } else {
            ctx->out_len = (uint16_t)(n * nch * sizeof(int32_t));
        }
    }

    ctx->out_pos = 0u;
    (void)open_lc3_flush_output(ctx);
    const bool is_bfi_pkt = (got == 2u && rx_buf[0] == 0x02u && rx_buf[1] == 0x00u);
    return (got != need && !is_bfi_pkt) ? LC3_ERROR_FRLEN_MISMATCH : 0u;
}

static u32 open_lc3_codec_config(void *work_buf, u32 cmd, void *parm)
{
    if (work_buf == NULL) {
        return 1u;
    }
    phon_sdk_lc3_ctx_t *ctx = (phon_sdk_lc3_ctx_t *)work_buf;
    switch (cmd) {
    case SET_NEW_BITRATE:
        if (parm != NULL) {
            const AUDIO_SET_BITRATE *sb = (const AUDIO_SET_BITRATE *)parm;
            const u32 nch = (ctx->dec.channels >= 2u) ? 2u : 1u;
            const u32 dms = (ctx->dec.frame_dms == 75u) ? 75u : 100u;
            u32 len = (sb->br * dms) / 80000u;
            if (len < (20u * nch)) { len = 20u * nch; }
            if (len > ctx->rx_cap) { len = ctx->rx_cap; }
            ctx->info.br = sb->br;
            ctx->total_frame_bytes = len;
            (void)phon_lc3_dec_set_frame_bytes(&ctx->dec, (uint16_t)(len / nch));
        }
        return 0u;
    case GET_EDFRAME_LEN:
        return ctx->total_frame_bytes;
    case SET_EDFRAME_LEN:
        if (parm != NULL) {
            u32 len = *(const u32 *)parm;
            const u32 nch = (ctx->dec.channels >= 2u) ? 2u : 1u;
            if (len >= (20u * nch) && len <= ctx->rx_cap) {
                ctx->total_frame_bytes = len;
                (void)phon_lc3_dec_set_frame_bytes(&ctx->dec, (uint16_t)(len / nch));
            }
        }
        return 0u;
    case SET_DECODE_MODE:
        if (parm != NULL) {
            ctx->decode_mode = *(const u32 *)parm;
        }
        return 0u;
    case SET_DEC_CH_MODE:
        if (parm != NULL) {
            ctx->ch_para = *(const LC3_DEC_CH_OPUT_PARA *)parm;
        }
        return 0u;
    case SET_FADE_IN_TMS:
        if (parm != NULL) {
            const AUDIO_DECODE_VADD *v = (const AUDIO_DECODE_VADD *)parm;
            ctx->dec.fade_in_ms = (v->fi_tms > 0) ? (uint32_t)v->fi_tms : 10u;
        } else {
            ctx->dec.fade_in_ms = 10u;
        }
        return 0u;
    default:
        return 0u;
    }
}

static LC3_CODEC_OPS phon_open_lc3_dec_ops = {
    .open            = open_lc3_open,
    .run             = open_lc3_run,
    .need_dcbuf_size = open_lc3_need_dcbuf_size,
    .need_stbuf_size = open_lc3_need_stbuf_size,
    .codec_config    = open_lc3_codec_config,
};

LC3_CODEC_OPS *get_lc3_dec_ops(void)
{
    return &phon_open_lc3_dec_ops;
}

/* ---------------- Open LC3 Encoder Bridge (get_lc3_enc_ops) ---------------- */

typedef struct {
    phon_lc3_enc_t enc;
    LC3_CODEC_IO   io;
    LC3_CODEC_INFO info;
    uint32_t       total_frame_bytes;
    uint32_t       pcm_cap;
    uint32_t       tx_cap;
    uint32_t       tail[]; /* [0 .. pcm_cap-1]: pcm_buf, [pcm_cap .. +tx_cap]: tx_buf */
} phon_sdk_lc3_enc_ctx_t;

static inline uint8_t *enc_pcm_buf(phon_sdk_lc3_enc_ctx_t *ctx)
{
    return (uint8_t *)ctx->tail;
}

static inline uint8_t *enc_tx_buf(phon_sdk_lc3_enc_ctx_t *ctx)
{
    return ((uint8_t *)ctx->tail) + ctx->pcm_cap;
}

static u32 open_lc3_enc_need_dcbuf_size(void *para)
{
    u32 pcm_cap = 0u, pkt_cap = 0u;
    open_lc3_io_caps((const LC3_CODEC_INFO *)para, &pcm_cap, &pkt_cap);
    return (u32)sizeof(phon_sdk_lc3_enc_ctx_t) + pcm_cap + pkt_cap;
}

static u32 open_lc3_enc_need_stbuf_size(void *para)
{
    (void)para;
    return (u32)phon_lc3_enc_scratch_size();
}

static u32 open_lc3_enc_open(void *work_buf, const LC3_CODEC_IO *audioIO, void *para)
{
    if (work_buf == NULL || audioIO == NULL || para == NULL) {
        return 1u;
    }
    phon_sdk_lc3_enc_ctx_t *ctx = (phon_sdk_lc3_enc_ctx_t *)work_buf;
    const LC3_CODEC_INFO *info = (const LC3_CODEC_INFO *)para;
    u32 pcm_cap = 0u, pkt_cap = 0u;
    open_lc3_io_caps(info, &pcm_cap, &pkt_cap);
    memset(ctx, 0, sizeof(*ctx) + pcm_cap + pkt_cap);
    ctx->io      = *audioIO;
    ctx->info    = *info;
    ctx->pcm_cap = pcm_cap;
    ctx->tx_cap  = pkt_cap;

    const uint16_t nch = (info->nch >= 2u) ? 2u : 1u;
    const uint16_t dms = (info->fr_dms == 75u) ? 75u : 100u;
    uint32_t total_br = info->br;
    if (total_br == 0u) {
        total_br = 32000u * nch;
    }
    uint32_t fbytes = (total_br * dms) / 80000u;
    if (fbytes < (uint32_t)(20u * nch)) {
        fbytes = (uint32_t)(20u * nch);
    }
    if (fbytes > pkt_cap) {
        fbytes = pkt_cap;
    }
    ctx->total_frame_bytes = fbytes;

    phon_lc3_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = info->sr;
    cfg.frame_dms      = dms;
    cfg.frame_bytes    = (uint16_t)(fbytes / nch);
    cfg.bitrate_bps    = total_br;
    cfg.channels       = (uint8_t)nch;

    if (phon_lc3_enc_init(&ctx->enc, &cfg) != PHON_LC3_OK) {
        return 1u;
    }
    return 0u;
}

static u32 open_lc3_enc_run(void *work_buf, void *scratch)
{
    if (work_buf == NULL || scratch == NULL) {
        return 1u;
    }
    phon_sdk_lc3_enc_ctx_t *ctx = (phon_sdk_lc3_enc_ctx_t *)work_buf;
    if (ctx->io.input_data == NULL || ctx->io.output_data == NULL) {
        return LC3_ERROR_NO_DATA;
    }

    uint8_t *pcm_buf = enc_pcm_buf(ctx);
    uint8_t *tx_buf  = enc_tx_buf(ctx);
    const uint16_t n   = ctx->enc.n_samples;
    const uint8_t  nch = ctx->enc.channels;
    const u16 sample_bytes = (ctx->info.if_s24 == 0u) ? (u16)sizeof(int16_t) : (u16)sizeof(int32_t);
    const u16 need_pcm = (u16)((uint32_t)n * (uint32_t)nch * (uint32_t)sample_bytes);
    if (need_pcm > ctx->pcm_cap) {
        return LC3_ERROR_FRLEN_MISMATCH;
    }
    const u16 got_pcm = ctx->io.input_data(ctx->io.priv, pcm_buf, need_pcm);
    if (got_pcm < need_pcm) {
        return LC3_ERROR_NO_DATA;
    }

    int encoded = 0;
    if (ctx->info.if_s24 == 0u) {
        encoded = phon_lc3_enc_frame_i16(&ctx->enc, (phon_lc3_enc_scratch_t *)scratch,
                                         (const int16_t *)(const void *)pcm_buf,
                                         tx_buf, ctx->tx_cap);
    } else {
        encoded = phon_lc3_enc_frame_q23(&ctx->enc, (phon_lc3_enc_scratch_t *)scratch,
                                         (const int32_t *)(const void *)pcm_buf,
                                         tx_buf, ctx->tx_cap);
    }
    if (encoded <= 0) {
        return LC3_ERROR_FRLEN_MISMATCH;
    }

    (void)ctx->io.output_data(ctx->io.priv, tx_buf, (u16)encoded);
    return 0u;
}

static u32 open_lc3_enc_codec_config(void *work_buf, u32 cmd, void *parm)
{
    if (work_buf == NULL) {
        return 1u;
    }
    phon_sdk_lc3_enc_ctx_t *ctx = (phon_sdk_lc3_enc_ctx_t *)work_buf;
    switch (cmd) {
    case SET_NEW_BITRATE:
        if (parm != NULL) {
            const AUDIO_SET_BITRATE *sb = (const AUDIO_SET_BITRATE *)parm;
            const u32 nch = (ctx->enc.channels >= 2u) ? 2u : 1u;
            const u32 dms = (ctx->enc.frame_dms == 75u) ? 75u : 100u;
            u32 len = (sb->br * dms) / 80000u;
            if (len < (20u * nch)) { len = 20u * nch; }
            if (len > ctx->tx_cap) { len = ctx->tx_cap; }
            ctx->info.br = sb->br;
            ctx->total_frame_bytes = len;
            (void)phon_lc3_enc_set_frame_bytes(&ctx->enc, (uint16_t)(len / nch));
        }
        return 0u;
    case GET_EDFRAME_LEN:
        return ctx->total_frame_bytes;
    case SET_EDFRAME_LEN:
        if (parm != NULL) {
            u32 len = *(const u32 *)parm;
            const u32 nch = (ctx->enc.channels >= 2u) ? 2u : 1u;
            if (len >= (20u * nch) && len <= ctx->tx_cap) {
                ctx->total_frame_bytes = len;
                (void)phon_lc3_enc_set_frame_bytes(&ctx->enc, (uint16_t)(len / nch));
            }
        }
        return 0u;
    default:
        return 0u;
    }
}

static LC3_CODEC_OPS phon_open_lc3_enc_ops = {
    .open            = open_lc3_enc_open,
    .run             = open_lc3_enc_run,
    .need_dcbuf_size = open_lc3_enc_need_dcbuf_size,
    .need_stbuf_size = open_lc3_enc_need_stbuf_size,
    .codec_config    = open_lc3_enc_codec_config,
};

LC3_CODEC_OPS *get_lc3_enc_ops(void)
{
    return &phon_open_lc3_enc_ops;
}
