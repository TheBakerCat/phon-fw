/*
 * platform/br50/open_ldac_bridge.c
 *
 * R3 Independent Open C11 LDAC Decoder Bridge (replaces closed lib_ldac_dec.a
 * and patched phon_ldac_tst_lean.o without any 600-second demo restriction).
 *
 * Implements the exact JieLi audio_decoder_ops ABI expected by media.a(ldac_dec.c.o)
 * via get_ldac_ops():
 *   - open / run / get_dec_inf / get_playtime / need_dcbuf_size / need_skbuf_size / dec_config
 *   - Supports 44.1 / 48 / 88.2 / 96 kHz, 330 / 660 / 990 kbps, Mono / Dual / Stereo
 *   - Supports 24-bit Q23 (int32_t) and 16-bit (int16_t) output bitwidths & L/R/mix channel modes
 */

#include "phon/dsp/ldac_dec.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "a2dp_player.h"
#include "codec/audio_decode_common_api.h"

extern unsigned long audio_jiffies_usec(void);
extern u32 clk_get(const char *name);

#define PHON_LDAC_RX_BUF_BYTES    2560u /* >= MAX_TAIL_CARRY + max A2DP RTP payload (~1024 B) */
#define PHON_LDAC_MAX_TAIL_CARRY  1024u
#define PHON_LDAC_ERR_NEED_DATA   0x48u

static struct {
    uint32_t ok_frames;
    uint32_t dec_fail;
    uint32_t lock_drop;
    uint32_t resync_bytes;
    uint32_t tail_carry;
    uint32_t need_data;
    uint32_t out_partial;
    uint32_t max_dec_us;
    uint32_t last_clk_mhz;
    uint16_t max_pkt;
    uint32_t last_sr;
    uint8_t  last_ch;
    uint16_t last_plen;
    uint16_t last_in_bytes;
} g_ldac_diag;

typedef struct {
    u32 sr;
    u16 ch_cfg;     /* raw chconfig_id: 0/4=mono, 1=dual, 2=stereo */
    u16 lock_sr_ch;
    u32 frlen;
} phon_ldac_cfg84_t;

typedef struct {
    phon_ldac_dec_t  dec;
    IF_DECODER_IO   io;
    deccfg_inf      dci;
    dec_inf_t       inf;
    uint32_t        file_pos;
    uint32_t        decoded_samples;
    uint32_t        decode_mode;
    uint32_t        ch_out_mode; /* 0=stereo, 1=L, 2=R, 3=mix */
    uint32_t        lock_sr;
    uint8_t         lock_ch_mode;
    uint8_t         lock_en;
    int16_t         mix_l;
    int16_t         mix_r;
    uint16_t        rx_pos;
    uint16_t        rx_len;
    uint16_t        out_pos;
    uint16_t        out_len;
    uint8_t         ver_info[4]; /* ver=200 (0x00c8), rsv=0, limit=0 -> skip A2DP hdr cleanly */
    uint8_t         rx_buf[PHON_LDAC_RX_BUF_BYTES];
    int32_t         pcm_buf[PHON_LDAC_MAX_SAMPLES * 2u];
} phon_sdk_ldac_ctx_t;

static inline int16_t q23_to_i16(int32_t v)
{
    int32_t s = (v + 0x80) >> 8;
    if (s > 32767)  { s = 32767; }
    if (s < -32768) { s = -32768; }
    return (int16_t)s;
}

static u32 open_ldac_need_dcbuf_size(void *dci)
{
    (void)dci;
    return (u32)sizeof(phon_sdk_ldac_ctx_t);
}

static u32 open_ldac_need_skbuf_size(void *dci)
{
    (void)dci;
    return 0u;
}

static u32 open_ldac_open(void *work_buf, void *stk_buf,
                          const struct if_decoder_io *decoder_io,
                          u8 *bk_point_ptr, void *dci)
{
    (void)stk_buf;
    (void)bk_point_ptr;
    if (work_buf == NULL || decoder_io == NULL || dci == NULL) {
        return 4u;
    }
    phon_sdk_ldac_ctx_t *ctx = (phon_sdk_ldac_ctx_t *)work_buf;
    memset(ctx, 0, sizeof(*ctx));
    memset(&g_ldac_diag, 0, sizeof(g_ldac_diag));
    phon_ldac_dec_init(&ctx->dec);

    ctx->io  = *decoder_io;
    ctx->dci = *(const deccfg_inf *)dci;
    if (ctx->dci.bitwidth != 16u && ctx->dci.bitwidth != 24u) {
        return 4u;
    }
    ctx->inf.sr  = (ctx->dci.sr > 0u) ? ctx->dci.sr : 48000u;
    ctx->inf.nch = (ctx->dci.channels == 1u) ? 1u : 2u;
    ctx->mix_l   = 0x2000;
    ctx->mix_r   = 0x2000;
    /* Version 200 (0x00c8) tells media.a(ldac_dec.c.o) to strip the 1-byte A2DP LDAC header */
    ctx->ver_info[0] = 0xC8u;
    ctx->ver_info[1] = 0x00u;
    ctx->ver_info[2] = 0x00u;
    ctx->ver_info[3] = 0x00u;
    return 0u;
}

static u32 open_ldac_flush_output(phon_sdk_ldac_ctx_t *ctx)
{
    if (ctx->out_pos >= ctx->out_len) {
        return 0u;
    }
    const uint8_t *base = (const uint8_t *)ctx->pcm_buf;
    const int rem = (int)(ctx->out_len - ctx->out_pos);
    const int written = ctx->io.output(ctx->io.priv, (void *)(base + ctx->out_pos), rem);
    if (written > 0) {
        const int step = (written > rem) ? rem : written;
        ctx->out_pos = (uint16_t)(ctx->out_pos + (uint16_t)step);
    }
    return (ctx->out_pos < ctx->out_len) ? 0u : 1u;
}

static bool open_ldac_check_partial(const phon_sdk_ldac_ctx_t *ctx, const uint8_t *p, size_t avail)
{
    if (avail == 0u || avail >= PHON_LDAC_MAX_TAIL_CARRY) {
        return false;
    }
    if (avail < 3u) {
        return true;
    }
    if (p[0] != PHON_LDAC_SYNCWORD) {
        return false;
    }
    const uint32_t r = (p[1] >> 5) & 7u;
    const uint32_t ch = (p[1] >> 3) & 3u;
    const uint16_t plen = (uint16_t)(((((uint16_t)(p[1] & 7u)) << 6) | (p[2] >> 2)) + 1u);
    const uint16_t min_plen = (ch == (uint32_t)PHON_LDAC_CH_MONO) ? 11u : 22u;
    if (r >= 4u || ch >= 3u || plen < min_plen) {
        return false;
    }
    if (ctx->lock_en != 0u) {
        static const uint32_t k_ldac_rates[4] = { 44100u, 48000u, 88200u, 96000u };
        if ((ctx->lock_sr != 0u && k_ldac_rates[r] != ctx->lock_sr) || ch != ctx->lock_ch_mode) {
            return false;
        }
    }
    return ((size_t)plen + 3u) > avail;
}

static u32 open_ldac_run(void *work_buf, u32 type, void *stk_buf)
{
    (void)type;
    (void)stk_buf;
    if (work_buf == NULL) {
        return PHON_LDAC_ERR_NEED_DATA;
    }
    phon_sdk_ldac_ctx_t *ctx = (phon_sdk_ldac_ctx_t *)work_buf;

    /* 1. Drain any pending PCM output left from a partial downstream write */
    if (ctx->out_pos < ctx->out_len) {
        (void)open_ldac_flush_output(ctx);
        return 0u;
    }

    phon_ldac_header_t hdr;
    int n_samples = 0;
    size_t frame_bytes = 0u;

    /* 2. Decode or refill (up to 2 refills to reassemble frames split across A2DP packets) */
    for (int refills = 0; refills < 2; ++refills) {
        bool need_refill = (ctx->rx_pos >= ctx->rx_len);
        while (!need_refill && ctx->rx_pos < ctx->rx_len) {
            const size_t avail = (size_t)(ctx->rx_len - ctx->rx_pos);
            if (avail < 3u) {
                need_refill = open_ldac_check_partial(ctx, ctx->rx_buf + ctx->rx_pos, avail);
                break;
            }
            if (ctx->rx_buf[ctx->rx_pos] != PHON_LDAC_SYNCWORD) {
                g_ldac_diag.resync_bytes++;
                ctx->rx_pos++;
                continue;
            }
            if (open_ldac_check_partial(ctx, ctx->rx_buf + ctx->rx_pos, avail)) {
                need_refill = true;
                break;
            }
            if (phon_ldac_parse_header(ctx->rx_buf + ctx->rx_pos, avail, &hdr) != 0) {
                g_ldac_diag.resync_bytes++;
                ctx->rx_pos++;
                continue;
            }
            if (ctx->lock_en != 0u &&
                ((ctx->lock_sr != 0u && hdr.sample_rate_hz != ctx->lock_sr) ||
                 (uint8_t)hdr.ch_mode != ctx->lock_ch_mode)) {
                g_ldac_diag.lock_drop++;
                ctx->rx_pos++;
                continue;
            }
            frame_bytes = (size_t)hdr.payload_bytes + 3u;
            const unsigned long t0 = audio_jiffies_usec();
            n_samples = phon_ldac_dec_frame(&ctx->dec,
                                           ctx->rx_buf + ctx->rx_pos,
                                           frame_bytes,
                                           ctx->pcm_buf,
                                           PHON_LDAC_MAX_SAMPLES,
                                           &hdr);
            const uint32_t dt = (uint32_t)(audio_jiffies_usec() - t0);
            if (dt < 1000000u && dt > g_ldac_diag.max_dec_us) {
                g_ldac_diag.max_dec_us = dt;
            }
            g_ldac_diag.last_clk_mhz = clk_get("sys") / 1000000u;
            if (n_samples > 0) {
                ctx->rx_pos = (uint16_t)(ctx->rx_pos + (uint16_t)frame_bytes);
                g_ldac_diag.ok_frames++;
                g_ldac_diag.last_sr = hdr.sample_rate_hz;
                g_ldac_diag.last_ch = (uint8_t)hdr.ch_mode;
                g_ldac_diag.last_plen = hdr.payload_bytes;
                break;
            }
            /* Corrupt or false-sync candidate: advance 1 byte and continue resyncing */
            g_ldac_diag.dec_fail++;
            ctx->rx_pos++;
        }
        if (n_samples > 0) {
            break;
        }
        const size_t rem = (ctx->rx_len > ctx->rx_pos) ? (size_t)(ctx->rx_len - ctx->rx_pos) : 0u;
        if (rem > 0u && rem < PHON_LDAC_MAX_TAIL_CARRY) {
            memmove(ctx->rx_buf, ctx->rx_buf + ctx->rx_pos, rem);
            ctx->rx_pos = 0u;
            ctx->rx_len = (uint16_t)rem;
            g_ldac_diag.tail_carry++;
        } else {
            ctx->rx_pos = 0u;
            ctx->rx_len = 0u;
        }
        const int max_read = (int)(PHON_LDAC_RX_BUF_BYTES - ctx->rx_len);
        const int got = ctx->io.input(ctx->io.priv, ctx->file_pos,
                                      ctx->rx_buf + ctx->rx_len, max_read, 0u);
        if (got <= 0) {
            g_ldac_diag.need_data++;
            return PHON_LDAC_ERR_NEED_DATA;
        }
        ctx->file_pos += (uint32_t)got;
        g_ldac_diag.last_in_bytes = (uint16_t)got;
        if ((uint16_t)got > g_ldac_diag.max_pkt) {
            g_ldac_diag.max_pkt = (uint16_t)got;
        }
        const size_t total = (size_t)ctx->rx_len + (size_t)got;
        ctx->rx_len = (total > PHON_LDAC_RX_BUF_BYTES) ? (uint16_t)PHON_LDAC_RX_BUF_BYTES : (uint16_t)total;
    }
    if (n_samples <= 0) {
        return PHON_LDAC_ERR_NEED_DATA;
    }

    const uint32_t frames = (uint32_t)n_samples;
    const uint32_t src_chs = (hdr.ch_mode == PHON_LDAC_CH_MONO) ? 1u : 2u;
    uint32_t out_chs = (ctx->ch_out_mode == 0u) ? 2u : 1u;

    /* 4. Apply output channel routing (matching stock ldac_dec channel modes 0..3) */
    if (src_chs == 1u && out_chs == 2u) {
        /* Mono stream -> stereo output: duplicate mono to L & R in-place from back */
        for (int32_t i = (int32_t)frames - 1; i >= 0; i--) {
            const int32_t s = ctx->pcm_buf[i];
            ctx->pcm_buf[(2 * i) + 0] = s;
            ctx->pcm_buf[(2 * i) + 1] = s;
        }
    } else if (src_chs == 1u && out_chs == 1u && ctx->ch_out_mode == 3u) {
        for (uint32_t i = 0u; i < frames; i++) {
            const int64_t m = ((int64_t)ctx->pcm_buf[i] * (int64_t)ctx->mix_l) >> 14;
            ctx->pcm_buf[i] = (m > 8388607) ? 8388607 : ((m < -8388608) ? -8388608 : (int32_t)m);
        }
    } else if (src_chs == 2u && out_chs == 1u) {
        for (uint32_t i = 0u; i < frames; i++) {
            const int32_t l = ctx->pcm_buf[(2u * i) + 0u];
            const int32_t r = ctx->pcm_buf[(2u * i) + 1u];
            if (ctx->ch_out_mode == 1u) {
                ctx->pcm_buf[i] = l;
            } else if (ctx->ch_out_mode == 2u) {
                ctx->pcm_buf[i] = r;
            } else {
                const int64_t mix = (((int64_t)l * (int64_t)ctx->mix_l) +
                                     ((int64_t)r * (int64_t)ctx->mix_r)) >> 14;
                ctx->pcm_buf[i] = (mix > 8388607) ? 8388607
                                                  : ((mix < -8388608) ? -8388608 : (int32_t)mix);
            }
        }
    }

    const uint32_t total_out_samples = frames * out_chs;
    uint16_t out_bytes = 0u;
    if (ctx->dci.bitwidth == 16u) {
        int16_t *dst16 = (int16_t *)ctx->pcm_buf;
        for (uint32_t i = 0u; i < total_out_samples; i++) {
            dst16[i] = q23_to_i16(ctx->pcm_buf[i]);
        }
        out_bytes = (uint16_t)(total_out_samples * 2u);
    } else {
        out_bytes = (uint16_t)(total_out_samples * 4u);
    }

    ctx->inf.sr  = hdr.sample_rate_hz;
    ctx->inf.nch = out_chs;
    const u32 br_div = (frames == 128u) ? 160u : 320u;
    ctx->inf.br  = ((u32)hdr.payload_bytes * (hdr.sample_rate_hz / 100u)) / br_div;
    ctx->decoded_samples += frames;

    ctx->out_pos = 0u;
    ctx->out_len = out_bytes;
    if (open_ldac_flush_output(ctx) == 0u) {
        g_ldac_diag.out_partial++;
    }
    return 0u;
}

static dec_inf_t *open_ldac_get_dec_inf(void *work_buf)
{
    if (work_buf == NULL) {
        return NULL;
    }
    return &((phon_sdk_ldac_ctx_t *)work_buf)->inf;
}

static u32 open_ldac_get_playtime(void *work_buf)
{
    if (work_buf == NULL) {
        return 0u;
    }
    phon_sdk_ldac_ctx_t *ctx = (phon_sdk_ldac_ctx_t *)work_buf;
    const uint32_t sr = (ctx->dec.last_sample_rate_hz > 0u) ? ctx->dec.last_sample_rate_hz : 48000u;
    return ctx->decoded_samples / sr;
}

static u32 open_ldac_dec_config(void *work_buf, u32 cmd, void *parm)
{
    if (work_buf == NULL) {
        return 0u;
    }
    phon_sdk_ldac_ctx_t *ctx = (phon_sdk_ldac_ctx_t *)work_buf;

    switch (cmd) {
    case 0x80u: /* SET_DECODE_MODE */
        if (parm != NULL) {
            ctx->decode_mode = *(const u32 *)parm;
        }
        return 0u;
    case 0x81u: /* CMD_SET_DECODE_CH */
        if (parm != NULL) {
            const u32 *p32 = (const u32 *)parm;
            const int16_t *p16 = (const int16_t *)parm;
            u32 mode = p32[0];
            if (mode >= 4u) {
                mode = 1u;
            }
            ctx->ch_out_mode = mode;
            ctx->inf.nch = (mode == 0u) ? 2u : 1u;
            ctx->mix_l = p16[2];
            ctx->mix_r = p16[3];
        }
        return 0u;
    case 0x84u: /* Initial stream info lock (ver>=200 passes raw chconfig_id: 0=mono, 1=dual, 2=stereo) */
        if (parm != NULL) {
            const phon_ldac_cfg84_t *cfg = (const phon_ldac_cfg84_t *)parm;
            if (cfg->lock_sr_ch != 0u &&
                (cfg->sr == 44100u || cfg->sr == 48000u || cfg->sr == 88200u || cfg->sr == 96000u)) {
                ctx->lock_sr = cfg->sr;
                if (cfg->ch_cfg == 0u || cfg->ch_cfg == 4u) {
                    ctx->lock_ch_mode = (uint8_t)PHON_LDAC_CH_MONO;
                    ctx->lock_en = 1u;
                } else if (cfg->ch_cfg == 1u) {
                    ctx->lock_ch_mode = (uint8_t)PHON_LDAC_CH_DUAL;
                    ctx->lock_en = 1u;
                } else if (cfg->ch_cfg == 2u) {
                    ctx->lock_ch_mode = (uint8_t)PHON_LDAC_CH_STEREO;
                    ctx->lock_en = 1u;
                } else {
                    ctx->lock_en = 0u;
                }
            } else {
                ctx->lock_en = 0u;
            }
        }
        return 0u;
    case 0x82u: /* SET_FFT_WRAP (optional HW FFT hook; open C11 decoder uses +fprev1 FPU) */
    case 0x85u: /* Output channel config */
    case 0x90u: /* CMD_SET_CONTINUE_BK */
        return 0u;
    case 0x86u: /* Decoder reset / fadeout flush */
        phon_ldac_dec_reset(&ctx->dec);
        ctx->rx_pos = ctx->rx_len = 0u;
        ctx->out_pos = ctx->out_len = 0u;
        return 0u;
    case 0x91u: /* Query decoder version/info pointer (ver=200 >= 0xc8) */
        return (u32)(uintptr_t)ctx->ver_info;
    default:
        return 0u;
    }
}

static audio_decoder_ops g_open_ldac_ops = {
    .name            = "LDAC",
    .open            = open_ldac_open,
    .format_check    = NULL,
    .run             = open_ldac_run,
    .get_dec_inf     = open_ldac_get_dec_inf,
    .get_playtime    = open_ldac_get_playtime,
    .get_bp_inf      = NULL,
    .need_dcbuf_size = open_ldac_need_dcbuf_size,
    .need_skbuf_size = open_ldac_need_skbuf_size,
    .need_bpbuf_size = NULL,
    .set_step        = NULL,
    .set_err_info    = NULL,
    .dec_config      = open_ldac_dec_config,
};

audio_decoder_ops *get_ldac_ops(void)
{
    return &g_open_ldac_ops;
}

bool phon_hal_bt_ldac_diag(char *out, size_t max)
{
    if (out == NULL || max == 0u) {
        return false;
    }
    phon_a2dp_flow_t flow;
    memset(&flow, 0, sizeof(flow));
    phon_br50_a2dp_read_flow(&flow);
    (void)snprintf(out, max,
                   "LDAC ok=%u dec_fail=%u lock_drop=%u resync=%u tail_carry=%u need=%u out_part=%u max_us=%u clk=%uMHz\n"
                   "LDAC last sr=%u ch=%u plen=%u in=%u max_pkt=%u a2dp_pkt=%u rep=%u emp=%u\n",
                   (unsigned)g_ldac_diag.ok_frames,
                   (unsigned)g_ldac_diag.dec_fail,
                   (unsigned)g_ldac_diag.lock_drop,
                   (unsigned)g_ldac_diag.resync_bytes,
                   (unsigned)g_ldac_diag.tail_carry,
                   (unsigned)g_ldac_diag.need_data,
                   (unsigned)g_ldac_diag.out_partial,
                   (unsigned)g_ldac_diag.max_dec_us,
                   (unsigned)g_ldac_diag.last_clk_mhz,
                   (unsigned)g_ldac_diag.last_sr,
                   (unsigned)g_ldac_diag.last_ch,
                   (unsigned)g_ldac_diag.last_plen,
                   (unsigned)g_ldac_diag.last_in_bytes,
                   (unsigned)g_ldac_diag.max_pkt,
                   (unsigned)flow.media_packets,
                   (unsigned)flow.repair_packets,
                   (unsigned)flow.empty_pulls);
    return true;
}
