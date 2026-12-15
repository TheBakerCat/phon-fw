/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_sbc_msbc_bridge.c
 *
 * R3c Independent Open C11 SBC & mSBC Codec Bridge (replaces closed lib_sbc_msbc.a).
 *
 * Exports the exact JieLi SDK ABIs expected by media.a(sbc_dec_sw.c.o,
 * msbc_dec.c.o, msbc_enc.c.o):
 *   - BT_ESCO_CODEC_E *get_msbc_enc_ops(void)
 *   - BT_ESCO_CODEC_D *get_msbc_dec_ops(void)
 *   - audio_decoder_ops *get_sbc_dec_ops(void)
 */

#include "phon/dsp/sbc_codec.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "codec/audio_decode_common_api.h"
#include "codec/msbc_codec.h"
#include "codec/sbc_codec.h"

/* ---------------- mSBC Encoder (BT_ESCO_CODEC_E) ---------------- */

static u32 open_msbc_enc_need_buf(void)
{
    return (u32)sizeof(phon_msbc_enc_t);
}

static u32 open_msbc_enc_init(void *ptr)
{
    if (ptr == NULL) {
        return 1u;
    }
    phon_msbc_enc_init((phon_msbc_enc_t *)ptr);
    return 0u;
}

static u32 open_msbc_enc_set_bitpool(void *ptr, u8 bitpool)
{
    if (ptr == NULL) {
        return 0u;
    }
    phon_msbc_enc_t *enc = (phon_msbc_enc_t *)ptr;
    const int flen = phon_msbc_enc_set_bitpool(enc, bitpool);
    return (flen > 0) ? (u32)flen : 0u;
}

static u32 open_msbc_enc_encode(void *ptr, s16 *indata, u8 *outdata, s16 len)
{
    if (ptr == NULL || indata == NULL || outdata == NULL) {
        return 1u;
    }
    if (len < (s16)(PHON_MSBC_SAMPLES_PER_FRAME * sizeof(int16_t))) {
        return 1u;
    }
    phon_msbc_enc_t *enc = (phon_msbc_enc_t *)ptr;
    const size_t cap = phon_msbc_enc_frame_len(enc->bitpool);
    size_t out_len = 0u;
    if (phon_msbc_enc_encode(enc, (const int16_t *)indata, outdata, cap, &out_len) != PHON_SBC_OK) {
        return 1u;
    }
    return 0u;
}

static BT_ESCO_CODEC_E g_open_msbc_enc_ops = {
    .need_buf    = open_msbc_enc_need_buf,
    .init        = open_msbc_enc_init,
    .encode      = open_msbc_enc_encode,
    .set_bitpool = open_msbc_enc_set_bitpool,
};

BT_ESCO_CODEC_E *get_msbc_enc_ops(void)
{
    return &g_open_msbc_enc_ops;
}

/* ---------------- mSBC Decoder (BT_ESCO_CODEC_D) ---------------- */

static u32 open_msbc_dec_need_buf(void)
{
    return (u32)sizeof(phon_sbc_dec_t);
}

static u32 open_msbc_dec_init(void *ptr)
{
    if (ptr == NULL) {
        return 1u;
    }
    phon_sbc_dec_init((phon_sbc_dec_t *)ptr);
    return 0u;
}

static u32 open_msbc_dec_set_bitpool(void *ptr, u8 bitpool)
{
    if (ptr == NULL) {
        return 0u;
    }
    phon_sbc_dec_t *dec = (phon_sbc_dec_t *)ptr;
    if (phon_sbc_dec_set_msbc_bitpool(dec, bitpool) != PHON_SBC_OK) {
        return 0u;
    }
    return (u32)phon_msbc_enc_frame_len(dec->msbc_bitpool);
}

static u32 open_msbc_dec_decode(void *ptr, u8 *indata, s16 *outdata, s16 len)
{
    if (outdata == NULL) {
        return 1u;
    }
    if (ptr == NULL || indata == NULL || len <= 0) {
        memset(outdata, 0, PHON_MSBC_SAMPLES_PER_FRAME * sizeof(int16_t));
        return 0u;
    }
    phon_sbc_dec_t *dec = (phon_sbc_dec_t *)ptr;
    phon_sbc_frame_info_t info;
    size_t consumed = 0u;
    const int rc = phon_sbc_dec_frame(dec,
                                      (const uint8_t *)indata,
                                      (size_t)len,
                                      (int16_t *)outdata,
                                      PHON_MSBC_SAMPLES_PER_FRAME,
                                      &info,
                                      &consumed);
    if (rc != PHON_SBC_OK || info.is_msbc == 0u) {
        memset(outdata, 0, PHON_MSBC_SAMPLES_PER_FRAME * sizeof(int16_t));
    }
    return 0u;
}

static BT_ESCO_CODEC_D g_open_msbc_dec_ops = {
    .need_buf    = open_msbc_dec_need_buf,
    .init        = open_msbc_dec_init,
    .decode      = open_msbc_dec_decode,
    .set_bitpool = open_msbc_dec_set_bitpool,
};

BT_ESCO_CODEC_D *get_msbc_dec_ops(void)
{
    return &g_open_msbc_dec_ops;
}

/* ---------------- SBC Decoder (audio_decoder_ops) ---------------- */

#define PHON_SBC_RX_BUF_BYTES 1024u

typedef struct {
    phon_sbc_dec_t dec;
    IF_DECODER_IO  io;
    deccfg_inf     dci;
    dec_inf_t      inf;
    uint32_t       file_pos;
    uint32_t       decoded_samples;
    uint32_t       decode_mode;
    uint32_t       ch_out_mode; /* SBC_DEC_OPUT_LR/L/R/MIX */
    uint32_t       special_och; /* 0 = 1ch for L/R/MIX, !=0 = 2ch duplicated */
    int16_t        mix_l;
    int16_t        mix_r;
    const uint8_t *pkt_ptr;
    uint16_t       pkt_pos;
    uint16_t       pkt_len;
    uint16_t       rx_pos;
    uint16_t       rx_len;
    uint16_t       out_pos;
    uint16_t       out_len;
    uint8_t        rx_buf[PHON_SBC_RX_BUF_BYTES];
    int16_t        raw_pcm[PHON_SBC_MAX_SAMPLES * PHON_SBC_MAX_CHANNELS];
    int32_t        pcm_buf[PHON_SBC_MAX_SAMPLES * PHON_SBC_MAX_CHANNELS];
} phon_sdk_sbc_ctx_t;

static u32 open_sbc_need_dcbuf_size(void *dci)
{
    (void)dci;
    return (u32)sizeof(phon_sdk_sbc_ctx_t);
}

static u32 open_sbc_need_skbuf_size(void *dci)
{
    (void)dci;
    return 0u;
}

static u32 open_sbc_open(void *work_buf,
                         void *stk_buf,
                         const struct if_decoder_io *decoder_io,
                         u8 *bk_point_ptr,
                         void *dci)
{
    (void)stk_buf;
    (void)bk_point_ptr;
    if (work_buf == NULL || decoder_io == NULL) {
        return 4u;
    }
    phon_sdk_sbc_ctx_t *ctx = (phon_sdk_sbc_ctx_t *)work_buf;
    memset(ctx, 0, sizeof(*ctx));
    phon_sbc_dec_init(&ctx->dec);

    ctx->io = *decoder_io;
    if (dci != NULL) {
        ctx->dci = *(const deccfg_inf *)dci;
    } else {
        ctx->dci.bitwidth = 16u;
        ctx->dci.channels = 2u;
        ctx->dci.sr = 48000u;
    }
    if (ctx->dci.bitwidth != 16u && ctx->dci.bitwidth != 24u) {
        ctx->dci.bitwidth = 16u;
    }
    ctx->inf.sr = (ctx->dci.sr > 0u) ? ctx->dci.sr : 48000u;
    ctx->inf.nch = (ctx->dci.channels == 1u) ? 1u : 2u;
    ctx->ch_out_mode = SBC_DEC_OPUT_LR;
    ctx->mix_l = 8192;
    ctx->mix_r = 8192;
    return 0u;
}

static u32 open_sbc_format_check(void *work_buf, void *stk_buf)
{
    (void)work_buf;
    (void)stk_buf;
    return (u32)FORMAT_OK;
}

static void open_sbc_flush_output(phon_sdk_sbc_ctx_t *ctx)
{
    if (ctx->io.output == NULL || ctx->out_pos >= ctx->out_len) {
        ctx->out_pos = 0u;
        ctx->out_len = 0u;
        return;
    }
    const uint8_t *base = (const uint8_t *)ctx->pcm_buf;
    while (ctx->out_pos < ctx->out_len) {
        const int rem = (int)(ctx->out_len - ctx->out_pos);
        const int wrote = ctx->io.output(ctx->io.priv, (void *)(base + ctx->out_pos), rem);
        if (wrote <= 0) {
            return;
        }
        const int step = (wrote > rem) ? rem : wrote;
        ctx->out_pos = (uint16_t)(ctx->out_pos + (uint16_t)step);
    }
    ctx->out_pos = 0u;
    ctx->out_len = 0u;
}

static u32 open_sbc_effective_out_chs(const phon_sdk_sbc_ctx_t *ctx)
{
    if (ctx->ch_out_mode == SBC_DEC_OPUT_LR) {
        return 2u;
    }
    return (ctx->special_och != 0u) ? 2u : 1u;
}

static void open_sbc_format_pcm(phon_sdk_sbc_ctx_t *ctx,
                                const int16_t *src16,
                                const phon_sbc_frame_info_t *info)
{
    const uint32_t frames = info->samples_per_channel;
    const uint32_t src_chs = info->channels;
    const uint32_t out_chs = open_sbc_effective_out_chs(ctx);

    int16_t *dst16 = (int16_t *)ctx->pcm_buf;
    for (uint32_t i = 0u; i < frames; ++i) {
        const int32_t l = src16[i * src_chs];
        const int32_t r = (src_chs == 2u) ? src16[i * 2u + 1u] : l;
        if (out_chs == 2u) {
            if (ctx->ch_out_mode == SBC_DEC_OPUT_LR) {
                dst16[2u * i]      = (int16_t)l;
                dst16[2u * i + 1u] = (int16_t)r;
            } else {
                int32_t m = l;
                if (ctx->ch_out_mode == SBC_DEC_OPUT_R) {
                    m = r;
                } else if (ctx->ch_out_mode == SBC_DEC_OPUT_MIX) {
                    m = ((l * (int32_t)ctx->mix_l) + (r * (int32_t)ctx->mix_r)) >> 14;
                    if (m > 32767)  { m = 32767; }
                    if (m < -32768) { m = -32768; }
                }
                dst16[2u * i]      = (int16_t)m;
                dst16[2u * i + 1u] = (int16_t)m;
            }
        } else {
            int32_t m = l;
            if (ctx->ch_out_mode == SBC_DEC_OPUT_R) {
                m = r;
            } else if (ctx->ch_out_mode == SBC_DEC_OPUT_MIX) {
                m = ((l * (int32_t)ctx->mix_l) + (r * (int32_t)ctx->mix_r)) >> 14;
                if (m > 32767)  { m = 32767; }
                if (m < -32768) { m = -32768; }
            }
            dst16[i] = (int16_t)m;
        }
    }

    const uint32_t total_samples = frames * out_chs;
    if (ctx->dci.bitwidth == 24u) {
        for (int32_t i = (int32_t)total_samples - 1; i >= 0; --i) {
            ctx->pcm_buf[i] = ((int32_t)dst16[i]) << 8;
        }
        ctx->out_len = (uint16_t)(total_samples * sizeof(int32_t));
    } else {
        ctx->out_len = (uint16_t)(total_samples * sizeof(int16_t));
    }
    ctx->out_pos = 0u;
    ctx->inf.sr  = info->sample_rate_hz;
    ctx->inf.nch = out_chs;
    ctx->inf.br  = ((uint32_t)info->frame_bytes * 8u * (info->sample_rate_hz / 100u)) /
                   ((uint32_t)frames * 10u);
    ctx->decoded_samples += frames;
}

static u32 open_sbc_run(void *work_buf, u32 type, void *stk_buf)
{
    (void)type;
    (void)stk_buf;
    if (work_buf == NULL) {
        return (u32)ERR_READ_NO_DATA;
    }
    phon_sdk_sbc_ctx_t *ctx = (phon_sdk_sbc_ctx_t *)work_buf;

    if (ctx->out_pos < ctx->out_len) {
        open_sbc_flush_output(ctx);
        if (ctx->out_pos < ctx->out_len) {
            return (u32)NO_ERR;
        }
        if (ctx->io.input_fr != NULL && ctx->pkt_ptr != NULL && ctx->pkt_pos >= ctx->pkt_len) {
            ctx->pkt_ptr = NULL;
            ctx->pkt_pos = 0u;
            ctx->pkt_len = 0u;
            return (u32)ERR_NEED_NEW_PACKET;
        }
    }

    phon_sbc_frame_info_t info;
    size_t consumed = 0u;

    if (ctx->io.input_fr != NULL) {
        if (ctx->pkt_ptr == NULL || ctx->pkt_pos >= ctx->pkt_len) {
            void *buf = NULL;
            const int rlen = ctx->io.input_fr(ctx->io.priv, &buf);
            if (rlen <= 0 || buf == NULL) {
                ctx->pkt_ptr = NULL;
                ctx->pkt_pos = 0u;
                ctx->pkt_len = 0u;
                return (u32)ERR_READ_NO_DATA;
            }
            ctx->pkt_ptr = (const uint8_t *)buf;
            ctx->pkt_pos = 0u;
            ctx->pkt_len = (uint16_t)rlen;
        }

        while (ctx->pkt_pos < ctx->pkt_len) {
            const uint8_t b = ctx->pkt_ptr[ctx->pkt_pos];
            if (b != PHON_SBC_SYNCWORD && b != PHON_MSBC_SYNCWORD) {
                ctx->pkt_pos++;
                continue;
            }
            const int rc = phon_sbc_dec_frame(&ctx->dec,
                                              ctx->pkt_ptr + ctx->pkt_pos,
                                              (size_t)(ctx->pkt_len - ctx->pkt_pos),
                                              ctx->raw_pcm,
                                              PHON_SBC_MAX_SAMPLES,
                                              &info,
                                              &consumed);
            if (rc == PHON_SBC_OK) {
                ctx->pkt_pos = (uint16_t)(ctx->pkt_pos + (uint16_t)consumed);
                open_sbc_format_pcm(ctx, ctx->raw_pcm, &info);
                open_sbc_flush_output(ctx);
                if (ctx->out_pos >= ctx->out_len && ctx->pkt_pos >= ctx->pkt_len) {
                    ctx->pkt_ptr = NULL;
                    ctx->pkt_pos = 0u;
                    ctx->pkt_len = 0u;
                    return (u32)ERR_NEED_NEW_PACKET;
                }
                return (u32)NO_ERR;
            }
            if (rc == PHON_SBC_ERR_TRUNCATED) {
                break;
            }
            ctx->pkt_pos++;
        }

        ctx->pkt_ptr = NULL;
        ctx->pkt_pos = 0u;
        ctx->pkt_len = 0u;
        return (u32)ERR_NEED_NEW_PACKET;
    }

    if (ctx->io.input == NULL) {
        return (u32)ERR_READ_NO_DATA;
    }

    for (int refills = 0; refills < 2; ++refills) {
        while (ctx->rx_pos < ctx->rx_len) {
            const uint8_t b = ctx->rx_buf[ctx->rx_pos];
            if (b != PHON_SBC_SYNCWORD && b != PHON_MSBC_SYNCWORD) {
                ctx->rx_pos++;
                continue;
            }
            const int rc = phon_sbc_dec_frame(&ctx->dec,
                                              ctx->rx_buf + ctx->rx_pos,
                                              (size_t)(ctx->rx_len - ctx->rx_pos),
                                              ctx->raw_pcm,
                                              PHON_SBC_MAX_SAMPLES,
                                              &info,
                                              &consumed);
            if (rc == PHON_SBC_OK) {
                ctx->rx_pos = (uint16_t)(ctx->rx_pos + (uint16_t)consumed);
                open_sbc_format_pcm(ctx, ctx->raw_pcm, &info);
                open_sbc_flush_output(ctx);
                return (u32)NO_ERR;
            }
            if (rc == PHON_SBC_ERR_TRUNCATED) {
                break;
            }
            ctx->rx_pos++;
        }

        const size_t rem = (ctx->rx_len > ctx->rx_pos) ? (size_t)(ctx->rx_len - ctx->rx_pos) : 0u;
        if (rem > 0u && rem < PHON_SBC_RX_BUF_BYTES) {
            memmove(ctx->rx_buf, ctx->rx_buf + ctx->rx_pos, rem);
            ctx->rx_pos = 0u;
            ctx->rx_len = (uint16_t)rem;
        } else {
            ctx->rx_pos = 0u;
            ctx->rx_len = 0u;
        }
        const int max_read = (int)(PHON_SBC_RX_BUF_BYTES - ctx->rx_len);
        const int got = ctx->io.input(ctx->io.priv, ctx->file_pos,
                                      ctx->rx_buf + ctx->rx_len, max_read, 0u);
        if (got <= 0) {
            return (u32)ERR_READ_NO_DATA;
        }
        ctx->file_pos += (uint32_t)got;
        ctx->rx_len = (uint16_t)(ctx->rx_len + (uint16_t)got);
    }

    return (u32)ERR_READ_NO_DATA;
}

static dec_inf_t *open_sbc_get_dec_inf(void *work_buf)
{
    if (work_buf == NULL) {
        return NULL;
    }
    return &((phon_sdk_sbc_ctx_t *)work_buf)->inf;
}

static u32 open_sbc_get_playtime(void *work_buf)
{
    if (work_buf == NULL) {
        return 0u;
    }
    const phon_sdk_sbc_ctx_t *ctx = (const phon_sdk_sbc_ctx_t *)work_buf;
    const uint32_t sr = (ctx->inf.sr > 0u) ? ctx->inf.sr : 48000u;
    return ctx->decoded_samples / sr;
}

static u32 open_sbc_dec_config(void *work_buf, u32 cmd, void *parm)
{
    if (work_buf == NULL) {
        return 0u;
    }
    phon_sdk_sbc_ctx_t *ctx = (phon_sdk_sbc_ctx_t *)work_buf;
    switch (cmd) {
    case SET_DECODE_MODE:
        if (parm != NULL) {
            ctx->decode_mode = *(const u32 *)parm;
        }
        return 0u;
    case SET_DEC_CH_MODE:
        if (parm != NULL) {
            const SBC_DEC_CH_OPUT_PARA *p = (const SBC_DEC_CH_OPUT_PARA *)parm;
            ctx->ch_out_mode = (p->mode <= SBC_DEC_OPUT_MIX) ? p->mode : SBC_DEC_OPUT_L;
            ctx->mix_l = p->pL;
            ctx->mix_r = p->pR;
            ctx->inf.nch = open_sbc_effective_out_chs(ctx);
        }
        return 0u;
    case 0x82u:
        if (parm != NULL) {
            const u32 bw = *(const u32 *)parm;
            if (bw == 16u || bw == 24u) {
                ctx->dci.bitwidth = bw;
            }
        }
        return 0u;
    case SET_SPECIAL_OCH:
        if (parm != NULL) {
            const AUDIO_DECODE_PARA *p = (const AUDIO_DECODE_PARA *)parm;
            ctx->special_och = p->mode;
            ctx->inf.nch = open_sbc_effective_out_chs(ctx);
        }
        return 0u;
    default:
        return 0u;
    }
}

static audio_decoder_ops g_open_sbc_dec_ops = {
    .name            = "SBC",
    .open            = open_sbc_open,
    .format_check    = open_sbc_format_check,
    .run             = open_sbc_run,
    .get_dec_inf     = open_sbc_get_dec_inf,
    .get_playtime    = open_sbc_get_playtime,
    .get_bp_inf      = NULL,
    .need_dcbuf_size = open_sbc_need_dcbuf_size,
    .need_skbuf_size = open_sbc_need_skbuf_size,
    .need_bpbuf_size = NULL,
    .set_step        = NULL,
    .set_err_info    = NULL,
    .dec_config      = open_sbc_dec_config,
};

audio_decoder_ops *get_sbc_dec_ops(void)
{
    return &g_open_sbc_dec_ops;
}
