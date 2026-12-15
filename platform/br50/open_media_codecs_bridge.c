/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_media_codecs_bridge.c
 *
 * Wave 7B-2: Clean-room BSD-3-Clause C11 BR50 ABI replacements for all 11
 * closed media.a Cluster A codec plugs and helpers:
 *   1. pcm_dec.c.o     -> pcm_dec_plug (AUDIO_CODING_PCM 0x100)
 *   2. cvsd_dec.c.o    -> cvsd_decoder_plug (AUDIO_CODING_CVSD 0x80) + cvsd_codec_hdl
 *   3. cvsd_enc.c.o    -> cvsd_encoder_plug (AUDIO_CODING_CVSD 0x80)
 *   4. sbc_frame.c.o   -> sbc_audio_frame_num_get() -> phon_sbc_count_frames()
 *   5. sbc_dec_hw.c.o  -> sbc_decoder_sw_plug (AUDIO_CODING_SBC 0x10) via get_sbc_dec_ops()
 *   6. sbc_hwaccel.c.o -> eliminated (0 callers; software open SBC/mSBC active)
 *   7. msbc_dec_hw.c.o -> msbc_decoder_sw_plug (AUDIO_CODING_MSBC 0x20) via get_msbc_dec_ops()
 *   8. msbc_enc.c.o    -> msbc_encoder_plug (AUDIO_CODING_MSBC 0x20) via get_msbc_enc_ops()
 *   9. lc3_dec.c.o     -> lc3_dec_plug (AUDIO_CODING_LC3 0x400000) via get_lc3_dec_ops()
 *  10. ldac_dec.c.o    -> ldac_dec_plug (AUDIO_CODING_LDAC 0x20000) via get_ldac_ops()
 *  11. aac_dec.c.o     -> aac_dec_plug (AUDIO_CODING_AAC 0x200) via get_aac_ops()
 */

#include "phon/dsp/sbc_codec.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "codec/audio_decode_common_api.h"
#include "codec/lc3_codec_api.h"
#include "codec/msbc_codec.h"
#include "codec/sbc_codec.h"
#include "media/audio_base.h"
#include "media/audio_def.h"
#include "media/framework/include/decoder_node.h"
#include "media/framework/include/encoder_node.h"
#include "media/framework/include/jlstream.h"
#include "media/media_config.h"
#include "media/media_memory.h"

/* -------------------------------------------------------------------------
 * External SDK / MaskROM / Open-Bridge Entry Points
 * ------------------------------------------------------------------------- */

extern void *zalloc(size_t size);
extern void free(void *ptr);

extern audio_decoder_ops *get_sbc_dec_ops(void);
extern audio_decoder_ops *get_ldac_ops(void);
extern audio_decoder_ops *get_aac_ops(void);
extern int _FFT_wrap_(int cfg, int *in, int *out);

extern const int config_msbc_decode_input_frame_replace;
extern const int config_lc3_dec_use_malloc;
extern const int LC3_DECODE_O24bit_ENABLE;

/* MaskROM CVSD codec vtable (0xFFFFC in maskrom_stubs.ld) */
typedef struct _BT_ESCO_CODEC {
    u32 (*need_buf)(void);
    u32 (*init)(void *ptr);
    u32 (*encode)(void *ptr, s16 *indata, u8 *outdata, s16 len);
    u32 (*decode)(void *ptr, u8 *indata, s16 *outdata, s16 len);
    void (*setting)(void *ptr, u32 cmd, void *param);
} CVSD_CODEC;

extern CVSD_CODEC *get_cvsd_codec_ops(void);

/* -------------------------------------------------------------------------
 * SDK Struct & ABI Layout Assertions
 * ------------------------------------------------------------------------- */

_Static_assert(sizeof(struct decoder_plug_ops) == 20u,
               "decoder_plug_ops ABI must be 20 bytes");
_Static_assert(sizeof(struct encoder_plug_ops) == 20u,
               "encoder_plug_ops ABI must be 20 bytes");
_Static_assert(sizeof(struct decoder_hdl) == 152u,
               "decoder_hdl ABI must be 152 bytes");
_Static_assert(__builtin_offsetof(struct decoder_hdl, scene) == 8u,
               "decoder_hdl.scene must be at +8");
_Static_assert(__builtin_offsetof(struct decoder_hdl, decoder_out_bit_wide) == 18u,
               "decoder_hdl.decoder_out_bit_wide must be at +18");
_Static_assert(__builtin_offsetof(struct decoder_hdl, data_wide) == 140u,
               "decoder_hdl.data_wide must be at +140");
_Static_assert(sizeof(struct stream_fmt) == 16u,
               "stream_fmt ABI must be 16 bytes");
_Static_assert(sizeof(struct stream_fmt_ex) == 8u,
               "stream_fmt_ex ABI must be 8 bytes");
_Static_assert(sizeof(struct stream_frame) == 32u,
               "stream_frame header ABI must be 32 bytes");
_Static_assert(sizeof(struct encoder_fmt) == 20u,
               "encoder_fmt ABI must be 20 bytes");
_Static_assert(sizeof(audio_decoder_ops) == 52u,
               "audio_decoder_ops ABI must be 52 bytes");
_Static_assert(sizeof(struct if_decoder_io) == 28u,
               "if_decoder_io ABI must be 28 bytes");
_Static_assert(sizeof(deccfg_inf) == 12u,
               "deccfg_inf ABI must be 12 bytes");
_Static_assert(sizeof(dec_inf_t) == 16u,
               "dec_inf_t ABI must be 16 bytes");
_Static_assert(sizeof(LC3_CODEC_INFO) == 16u,
               "LC3_CODEC_INFO ABI must be 16 bytes");
_Static_assert(sizeof(LC3_CODEC_IO) == 12u,
               "LC3_CODEC_IO ABI must be 12 bytes");
_Static_assert(sizeof(LC3_CODEC_OPS) == 20u,
               "LC3_CODEC_OPS ABI must be 20 bytes");
_Static_assert(sizeof(SBC_DEC_CH_OPUT_PARA) == 16u,
               "SBC_DEC_CH_OPUT_PARA ABI must be 16 bytes");
_Static_assert(sizeof(CVSD_CODEC) == 20u,
               "CVSD_CODEC ABI must be 20 bytes");

/* -------------------------------------------------------------------------
 * Shared Codec Helpers
 * ------------------------------------------------------------------------- */

struct codec_fft_callback {
    int (*FFT_wrap)(int cfg, int *in, int *out);
    void *FFT_set;
};
_Static_assert(sizeof(struct codec_fft_callback) == 8u,
               "codec_fft_callback ABI must be 8 bytes");

static const struct codec_fft_callback k_fft_wrap_cb = {
    .FFT_wrap = _FFT_wrap_,
    .FFT_set  = NULL,
};

static u8 remap_channel_mode(u8 arg, u8 output_nch, u8 mix_target)
{
    switch (arg) {
    case AUDIO_CH_L:
        return (output_nch == 2u) ? (u8)AUDIO_CH_DUAL_L : arg;
    case AUDIO_CH_R:
        return (output_nch == 2u) ? (u8)AUDIO_CH_DUAL_R : arg;
    case AUDIO_CH_MIX:
        return (output_nch == 2u) ? (u8)AUDIO_CH_LR : mix_target;
    case AUDIO_CH_LR:
        return (output_nch == 1u) ? mix_target : (u8)AUDIO_CH_LR;
    case AUDIO_CH_DUAL_L:
        return (output_nch == 1u) ? 0x10u : (u8)AUDIO_CH_DUAL_L;
    default:
        return arg;
    }
}

static bool is_plc_magic_8b(const struct stream_frame *frame)
{
    if (frame == NULL || frame->len < 8u) {
        return false;
    }
    u32 w0 = 0u;
    u32 w1 = 0u;
    memcpy(&w0, frame->data, sizeof(w0));
    memcpy(&w1, frame->data + 4u, sizeof(w1));
    return (w0 == 0xAAAA5555u) && (w1 == 0xAAAAAAAAu);
}

static bool is_tone_scene(u8 scene)
{
    return (scene == (u8)STREAM_SCENE_TONE) ||
           (scene == (u8)STREAM_SCENE_RING) ||
           (scene == (u8)STREAM_SCENE_KEY_TONE);
}

/* -------------------------------------------------------------------------
 * 1. sbc_frame.c.o replacement: sbc_audio_frame_num_get
 * ------------------------------------------------------------------------- */

int sbc_audio_frame_num_get(u8 *data, u32 len)
{
    return phon_sbc_count_frames((const uint8_t *)data, (size_t)len);
}

/* -------------------------------------------------------------------------
 * 2. pcm_dec.c.o replacement: pcm_dec_plug (AUDIO_CODING_PCM 0x100)
 * ------------------------------------------------------------------------- */

struct pcm_decoder {
    struct decoder_hdl *priv;
    struct stream_frame *frame;
    u8 channel_mode;
};
_Static_assert(sizeof(struct pcm_decoder) == 12u,
               "pcm_decoder ABI must be 12 bytes");

static void *pcm_decoder_open(struct decoder_hdl *priv)
{
    struct pcm_decoder *pcm = (struct pcm_decoder *)zalloc(sizeof(*pcm));
    if (pcm == NULL) {
        return NULL;
    }
    pcm->priv = priv;
    return pcm;
}

static int pcm_decoder_run(void *_pcm)
{
    struct pcm_decoder *pcm = (struct pcm_decoder *)_pcm;
    if (pcm == NULL || pcm->priv == NULL) {
        return 0;
    }
    if (pcm->frame == NULL) {
        pcm->frame = decoder_plug_pull_frame(pcm->priv);
        if (pcm->frame == NULL) {
            return 0;
        }
        pcm->priv->decoder_out_bit_wide = pcm->frame->bit_wide;
    }
    const u16 rem = (pcm->frame->len > pcm->frame->offset)
                        ? (u16)(pcm->frame->len - pcm->frame->offset)
                        : 0u;
    if (rem > 0u) {
        const int wlen = decoder_plug_output_data(pcm->priv,
                                                  &pcm->frame->data[pcm->frame->offset],
                                                  rem,
                                                  pcm->channel_mode,
                                                  NULL);
        if (wlen > 0) {
            const u16 step = ((u32)wlen > (u32)rem) ? rem : (u16)wlen;
            pcm->frame->offset = (u16)(pcm->frame->offset + step);
        }
    }
    if (pcm->frame->offset >= pcm->frame->len) {
        decoder_plug_free_frame(pcm->priv, pcm->frame);
        pcm->frame = NULL;
    }
    return 0;
}

static int pcm_decoder_ioctl(void *_pcm, int cmd, int arg)
{
    struct pcm_decoder *pcm = (struct pcm_decoder *)_pcm;
    if (pcm == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_SET_FMT: {
        const struct stream_fmt *fmt = (const struct stream_fmt *)(uintptr_t)arg;
        if (fmt != NULL && pcm->channel_mode == 0u) {
            pcm->channel_mode = fmt->channel_mode;
        }
        break;
    }
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        if (pcm->frame != NULL) {
            decoder_plug_free_frame(pcm->priv, pcm->frame);
            pcm->frame = NULL;
        }
        break;
    default:
        break;
    }
    return 0;
}

static void pcm_decoder_close(void *_pcm)
{
    free(_pcm);
}

REGISTER_DECODER_PLUG(pcm_dec_plug) = {
    .coding_type = AUDIO_CODING_PCM,
    .init        = pcm_decoder_open,
    .run         = pcm_decoder_run,
    .ioctl       = pcm_decoder_ioctl,
    .release     = pcm_decoder_close,
};

/* -------------------------------------------------------------------------
 * 3. cvsd_dec.c.o + cvsd_enc.c.o replacements (AUDIO_CODING_CVSD 0x80)
 * ------------------------------------------------------------------------- */

struct CVSD_CODEC_ITEM {
    u8 dec_used;
    u8 enc_used;
    void *calc_buf;
    CVSD_CODEC *ops;
};
_Static_assert(sizeof(struct CVSD_CODEC_ITEM) == 12u,
               "CVSD_CODEC_ITEM ABI must be 12 bytes");

struct CVSD_CODEC_ITEM cvsd_codec_hdl;

struct cvsd_codec_param {
    char enc_mode;
    char dec_mode;
};
_Static_assert(sizeof(struct cvsd_codec_param) == 2u,
               "cvsd_codec_param ABI must be 2 bytes");

struct cvsd_decoder {
    s16 outdata[120];
    struct decoder_hdl *priv;
};
_Static_assert(sizeof(struct cvsd_decoder) == 244u,
               "cvsd_decoder ABI must be 244 bytes");

struct cvsd_encoder {
    u8 start;
    u8 frame_len;
    void *priv;
    u8 inbuf[120];
};
_Static_assert(sizeof(struct cvsd_encoder) == 128u,
               "cvsd_encoder ABI must be 128 bytes");

static bool cvsd_ensure_shared_codec(void)
{
    if (cvsd_codec_hdl.ops == NULL) {
        cvsd_codec_hdl.ops = get_cvsd_codec_ops();
        if (cvsd_codec_hdl.ops == NULL) {
            return false;
        }
    }
    if (cvsd_codec_hdl.calc_buf == NULL) {
        const u32 sz = cvsd_codec_hdl.ops->need_buf();
        cvsd_codec_hdl.calc_buf = zalloc(sz);
        if (cvsd_codec_hdl.calc_buf == NULL) {
            return false;
        }
        (void)cvsd_codec_hdl.ops->init(cvsd_codec_hdl.calc_buf);
    }
    return true;
}

static void cvsd_release_shared_codec_if_unused(void)
{
    if (cvsd_codec_hdl.dec_used == 0u &&
        cvsd_codec_hdl.enc_used == 0u &&
        cvsd_codec_hdl.calc_buf != NULL) {
        free(cvsd_codec_hdl.calc_buf);
        cvsd_codec_hdl.calc_buf = NULL;
        cvsd_codec_hdl.ops = NULL;
    }
}

static void *cvsd_decoder_open(struct decoder_hdl *priv)
{
    struct cvsd_decoder *cvsd = (struct cvsd_decoder *)zalloc(sizeof(*cvsd));
    if (cvsd == NULL) {
        return NULL;
    }
    cvsd->priv = priv;
    if (priv != NULL) {
        priv->decoder_out_bit_wide = 0u;
    }
    if (!cvsd_ensure_shared_codec()) {
        free(cvsd);
        return NULL;
    }
    cvsd_codec_hdl.dec_used = 1u;
    if (cvsd_codec_hdl.ops->setting != NULL) {
        struct cvsd_codec_param param = { .enc_mode = 0, .dec_mode = 0 };
        cvsd_codec_hdl.ops->setting(cvsd_codec_hdl.calc_buf, 0u, &param);
    }
    return cvsd;
}

static int cvsd_decoder_run(void *_cvsd)
{
    struct cvsd_decoder *cvsd = (struct cvsd_decoder *)_cvsd;
    if (cvsd == NULL) {
        return -EINVAL;
    }
    struct stream_frame *frame = decoder_plug_pull_frame(cvsd->priv);
    if (frame == NULL) {
        return 0;
    }
    if (frame->len == 0u) {
        decoder_plug_free_frame(cvsd->priv, frame);
        return 0;
    }

    u16 in_bytes = frame->len;
    if (in_bytes > 120u) {
        in_bytes = 120u;
    }
    const u16 out_bytes = (u16)(in_bytes * 2u);
    u8 repair_flag = 0u;

    if (is_plc_magic_8b(frame)) {
        repair_flag = 5u;
        memset(cvsd->outdata, 0, out_bytes);
    } else {
        (void)cvsd_codec_hdl.ops->decode(cvsd_codec_hdl.calc_buf,
                                         frame->data,
                                         cvsd->outdata,
                                         (s16)in_bytes);
    }

    (void)decoder_plug_output_data(cvsd->priv,
                                   (u8 *)cvsd->outdata,
                                   out_bytes,
                                   AUDIO_CH_MIX,
                                   &repair_flag);
    decoder_plug_free_frame(cvsd->priv, frame);
    return 0;
}

static int cvsd_decoder_ioctl(void *_cvsd, int cmd, int arg)
{
    (void)_cvsd;
    (void)cmd;
    (void)arg;
    return 0;
}

static void cvsd_decoder_close(void *_cvsd)
{
    if (_cvsd == NULL) {
        return;
    }
    cvsd_codec_hdl.dec_used = 0u;
    cvsd_release_shared_codec_if_unused();
    free(_cvsd);
}

REGISTER_DECODER_PLUG(cvsd_decoder_plug) = {
    .coding_type = AUDIO_CODING_CVSD,
    .init        = cvsd_decoder_open,
    .run         = cvsd_decoder_run,
    .ioctl       = cvsd_decoder_ioctl,
    .release     = cvsd_decoder_close,
};

static void *cvsd_encoder_open(void *priv)
{
    struct cvsd_encoder *cvsd = (struct cvsd_encoder *)zalloc(sizeof(*cvsd));
    if (cvsd == NULL) {
        return NULL;
    }
    cvsd->priv = priv;
    if (!cvsd_ensure_shared_codec()) {
        free(cvsd);
        return NULL;
    }
    cvsd_codec_hdl.enc_used = 1u;
    return cvsd;
}

static int cvsd_encoder_run(void *_cvsd)
{
    struct cvsd_encoder *cvsd = (struct cvsd_encoder *)_cvsd;
    if (cvsd == NULL || cvsd_codec_hdl.calc_buf == NULL || cvsd_codec_hdl.ops == NULL) {
        return -EINVAL;
    }
    const int rlen = encoder_plug_read_data(cvsd->priv, cvsd->inbuf, 120u);
    if (rlen == 0) {
        return 0;
    }
    struct stream_frame *out_frame = encoder_plug_get_output_frame(cvsd->priv, 60u);
    if (out_frame == NULL) {
        return 0;
    }
    (void)cvsd_codec_hdl.ops->encode(cvsd_codec_hdl.calc_buf,
                                     (s16 *)(void *)cvsd->inbuf,
                                     out_frame->data,
                                     60);
    out_frame->len   = 60u;
    out_frame->delay = 75u;
    encoder_plug_put_output_frame(cvsd->priv, out_frame);
    return 0;
}

static int cvsd_encoder_ioctl(void *_cvsd, int cmd, int arg)
{
    (void)_cvsd;
    (void)cmd;
    (void)arg;
    return 0;
}

static void cvsd_encoder_close(void *_cvsd)
{
    cvsd_codec_hdl.enc_used = 0u;
    cvsd_release_shared_codec_if_unused();
    if (_cvsd != NULL) {
        free(_cvsd);
    }
}

REGISTER_ENCODER_PLUG(cvsd_encoder_plug) = {
    .coding_type = AUDIO_CODING_CVSD,
    .init        = cvsd_encoder_open,
    .run         = cvsd_encoder_run,
    .ioctl       = cvsd_encoder_ioctl,
    .release     = cvsd_encoder_close,
};

/* -------------------------------------------------------------------------
 * 4. sbc_dec_sw / sbc_dec_hw replacement: sbc_decoder_sw_plug (0x10)
 * ------------------------------------------------------------------------- */

struct sbc_decoder {
    u8 *data;
    struct decoder_hdl *priv;
    void *dc_buf;
    void *stk_buf;
    struct if_decoder_io dec_io;
    dec_inf_t *info;
    audio_decoder_ops *dec_ops;
    deccfg_inf dcf_obj;
    u8 channel_mode;
    u8 nch;
    u8 output_nch;
    u8 find_audio_info;
    u8 frequency;
    u8 channels;
    u16 frame_len;
    u8 start;
    u8 file_type;
    struct stream_frame *frame;
    u8 *file_frame;
    u8 output_mode;
    u8 frame_flag;
    u8 frame_num;
    u16 pcm_frame_len;
    u16 remain_len;
    u8 *output_buf;
    u32 addr;
};
_Static_assert(sizeof(struct sbc_decoder) == 100u,
               "sbc_decoder ABI must be 100 bytes");

static const u8 *sbc_find_sync(const u8 *data, u32 len)
{
    if (data == NULL || len == 0u) {
        return data;
    }
    if (data[0] == PHON_SBC_SYNCWORD) {
        return data;
    }
    if (len >= 12u) {
        u32 hdr = (u32)((((u32)data[0] & 0x0Fu) << 2u) + 12u);
        if ((data[0] & 0x10u) != 0u && (hdr + 4u) <= len) {
            const u16 ext_words = (u16)(((u16)data[hdr + 2u] << 8u) | data[hdr + 3u]);
            hdr += 4u + ((u32)ext_words * 4u);
        }
        if (hdr < len) {
            for (u32 i = 0u; i < 5u && (hdr + i) < len; ++i) {
                if (data[hdr + i] == PHON_SBC_SYNCWORD) {
                    return data + hdr + i;
                }
            }
        }
    }
    return data;
}

static bool sbc_parse_audio_info(struct sbc_decoder *sbc, const u8 *data, u32 len)
{
    if (data == NULL || len < 3u) {
        return false;
    }
    const u8 b1 = data[1];
    const u8 bitpool = data[2];
    const u8 ch_mode = (u8)((b1 >> 2u) & 0x03u);
    const u8 subbands = ((b1 & 0x01u) != 0u) ? 8u : 4u;
    const u8 blocks = (u8)((((b1 >> 4u) & 0x03u) + 1u) * 4u);
    const u8 channels = (ch_mode == 0u) ? 1u : 2u;
    const u8 joint = (ch_mode == 3u) ? 1u : 0u;

    const u32 payload_bits = (ch_mode > 1u)
                                 ? ((u32)(joint ? subbands : 0u) + (u32)blocks * bitpool)
                                 : ((u32)channels * blocks * bitpool);
    sbc->frequency = (u8)((b1 >> 6u) & 0x03u);
    sbc->channels  = (ch_mode == 0u) ? 0u : 1u;
    sbc->frame_len = (u16)(4u + ((4u * (u32)subbands * channels) >> 3u) + ((payload_bits + 7u) >> 3u));
    sbc->find_audio_info = 1u;
    return true;
}

static void sbc_set_output_channel(struct sbc_decoder *sbc, u8 output_channel)
{
    if (sbc->dec_ops == NULL || sbc->dec_ops->dec_config == NULL || sbc->dc_buf == NULL) {
        return;
    }
    if (sbc->output_mode == output_channel && sbc->start != 0u) {
        return;
    }

    SBC_DEC_CH_OPUT_PARA param;
    memset(&param, 0, sizeof(param));
    switch (output_channel) {
    case AUDIO_CH_LR:
    case AUDIO_CH_DUAL_L:
    case AUDIO_CH_DUAL_R:
    case AUDIO_CH_DUAL_LR:
        param.mode = (sbc->output_nch == 1u) ? SBC_DEC_OPUT_L : SBC_DEC_OPUT_LR;
        break;
    case AUDIO_CH_L:
        param.mode = SBC_DEC_OPUT_L;
        break;
    case AUDIO_CH_R:
        param.mode = SBC_DEC_OPUT_R;
        break;
    case 19u:
    case AUDIO_CH_MIX:
        if (sbc->nch <= 1u) {
            param.mode = SBC_DEC_OPUT_L;
        } else {
            param.mode = SBC_DEC_OPUT_MIX;
            param.pL = 8192;
            param.pR = 8192;
        }
        break;
    default:
        break;
    }
    (void)sbc->dec_ops->dec_config(sbc->dc_buf, SET_DEC_CH_MODE, &param);
    sbc->output_mode = output_channel;
}

static int sbc_io_check_buf(void *priv, u32 addr, void *buf)
{
    (void)priv;
    (void)addr;
    (void)buf;
    return 0;
}

static u32 sbc_io_get_lslen(void *priv)
{
    (void)priv;
    return 0x7FFFFFFFu;
}

static u32 sbc_io_store_rev_data(void *priv, u32 addr, int len)
{
    (void)priv;
    (void)addr;
    return (u32)len;
}

static int sbc_io_output(void *priv, void *data, int len)
{
    struct sbc_decoder *sbc = (struct sbc_decoder *)priv;
    if (sbc->output_buf == NULL) {
        sbc->output_buf = (u8 *)data;
    }
    const int ret = decoder_plug_output_data(sbc->priv,
                                             (u8 *)data,
                                             (u16)len,
                                             sbc->output_mode,
                                             NULL);
    if (ret == len && sbc->file_type == 0u) {
        sbc->pcm_frame_len = (u16)len;
        sbc->frame_num++;
    }
    return ret;
}

static int sbc_io_input_fr(void *priv, void **buf)
{
    struct sbc_decoder *sbc = (struct sbc_decoder *)priv;
    if (sbc->file_type == 0u) {
        struct stream_frame *frame = decoder_plug_pull_frame(sbc->priv);
        sbc->frame = frame;
        if (frame == NULL) {
            *buf = NULL;
            return 0;
        }
        sbc->frame_flag = 0u;
        if ((frame->flags & 4u) != 0u) {
            sbc->frame_flag = 5u;
            sbc->remain_len = (u16)((u32)sbc->frame_num * (u32)sbc->pcm_frame_len);
            *buf = NULL;
            return 0;
        }
        sbc->output_buf    = NULL;
        sbc->pcm_frame_len = 0u;
        sbc->frame_num     = 0u;
        *buf = frame->data;
        return (int)frame->len;
    }

    if (sbc->data == NULL || sbc->frame_len == 0u) {
        *buf = NULL;
        return 0;
    }
    const int rlen = decoder_plug_read_data(sbc->priv, sbc->addr, sbc->data, sbc->frame_len);
    if (rlen <= 0) {
        *buf = NULL;
        return 0;
    }
    sbc->addr += (u32)rlen;
    sbc->file_frame = (u8 *)(uintptr_t)sbc_find_sync(sbc->data, (u32)rlen);
    *buf = sbc->file_frame;
    const ptrdiff_t skip = sbc->file_frame - sbc->data;
    return (skip >= 0 && skip <= rlen) ? (int)(rlen - skip) : rlen;
}

static bool sbc_decoder_fill_frame(struct sbc_decoder *sbc)
{
    if (sbc->frame_flag != 5u || sbc->remain_len == 0u) {
        return false;
    }
    if (sbc->output_buf == NULL || sbc->pcm_frame_len == 0u) {
        sbc->remain_len = 0u;
        return false;
    }
    const u16 chunk = (sbc->remain_len > sbc->pcm_frame_len)
                          ? sbc->pcm_frame_len
                          : sbc->remain_len;
    const int wlen = decoder_plug_output_data(sbc->priv,
                                              sbc->output_buf,
                                              chunk,
                                              sbc->output_mode,
                                              NULL);
    if (wlen > 0) {
        const u16 step = ((u32)wlen > (u32)sbc->remain_len) ? sbc->remain_len : (u16)wlen;
        sbc->remain_len = (u16)(sbc->remain_len - step);
    }
    return sbc->remain_len != 0u;
}

static int sbc_decoder_get_fmt(struct sbc_decoder *sbc, struct stream_fmt *fmt)
{
    static const u32 k_sbc_sr[4] = { 16000u, 32000u, 44100u, 48000u };
    if (sbc == NULL || fmt == NULL) {
        return -EINVAL;
    }
    u8 head[4];
    const int rlen = decoder_plug_read_data(sbc->priv, 0u, head, sizeof(head));
    if (rlen <= 0) {
        return -EINVAL;
    }
    const u8 *sync = sbc_find_sync(head, (u32)rlen);
    const u32 rem = (u32)((head + rlen) - sync);
    if (!sbc_parse_audio_info(sbc, sync, rem)) {
        return -EINVAL;
    }
    fmt->sample_rate  = k_sbc_sr[sbc->frequency & 3u];
    fmt->channel_mode = (sbc->channels == 0u) ? (u8)AUDIO_CH_MIX : (u8)AUDIO_CH_LR;
    return 0;
}

static int sbc_decoder_start(struct sbc_decoder *sbc)
{
    if (sbc->start != 0u) {
        return 0;
    }
    if (sbc->file_type != 0u) {
        struct stream_fmt local_fmt;
        memset(&local_fmt, 0, sizeof(local_fmt));
        (void)sbc_decoder_get_fmt(sbc, &local_fmt);
        u8 head[3];
        const int rlen = decoder_plug_read_data(sbc->priv, 0u, head, sizeof(head));
        if (rlen >= 3) {
            (void)sbc_parse_audio_info(sbc, head, (u32)rlen);
        }
        if (sbc->frame_len > 0u && sbc->data == NULL) {
            sbc->data = (u8 *)malloc(sbc->frame_len);
        }
        sbc->addr = 0u;
    }
    if (sbc->dec_ops->open != NULL) {
        (void)sbc->dec_ops->open(sbc->dc_buf, sbc->stk_buf, &sbc->dec_io, NULL, &sbc->dcf_obj);
    }
    if (sbc->dec_ops->format_check != NULL) {
        const u32 err = sbc->dec_ops->format_check(sbc->dc_buf, sbc->stk_buf);
        if (err != FORMAT_OK) {
            return (int)err;
        }
    }
    sbc_set_output_channel(sbc, sbc->channel_mode);
    if (sbc->dec_ops->dec_config != NULL) {
        AUDIO_DECODE_PARA para = { .mode = 0u };
        (void)sbc->dec_ops->dec_config(sbc->dc_buf, SET_SPECIAL_OCH, &para);
    }
    if (sbc->dec_ops->get_dec_inf != NULL) {
        sbc->info = sbc->dec_ops->get_dec_inf(sbc->dc_buf);
    }
    sbc->start = 1u;
    return 0;
}

static void sbc_decoder_stop(struct sbc_decoder *sbc)
{
    sbc->start = 0u;
    if (sbc->dc_buf != NULL) {
        free(sbc->dc_buf);
        sbc->dc_buf = NULL;
    }
    if (sbc->stk_buf != NULL) {
        free(sbc->stk_buf);
        sbc->stk_buf = NULL;
    }
    if (sbc->data != NULL) {
        free(sbc->data);
        sbc->data = NULL;
    }
    if (sbc->frame != NULL) {
        decoder_plug_free_frame(sbc->priv, sbc->frame);
        sbc->frame = NULL;
    }
}

static void *sbc_decoder_open(struct decoder_hdl *priv)
{
    struct sbc_decoder *sbc = (struct sbc_decoder *)zalloc(sizeof(*sbc));
    if (sbc == NULL) {
        return NULL;
    }
    sbc->priv = priv;

    const u8 out_24 = (priv != NULL && priv->data_wide.oport_data_wide != 0u) ? 1u : 0u;
    sbc->dcf_obj.bitwidth = (out_24 != 0u) ? 24u : 16u;
    if (priv != NULL) {
        priv->decoder_out_bit_wide = out_24;
    }
    sbc->dcf_obj.channels = (u32)CONFIG_DEC_SUPPORT_CHANNELS;
    sbc->dcf_obj.sr       = (u32)CONFIG_DEC_SUPPORT_SAMPLERATE;

    sbc->dec_ops = get_sbc_dec_ops();
    if (sbc->dec_ops == NULL) {
        free(sbc);
        return NULL;
    }

    sbc->dec_io.priv           = sbc;
    sbc->dec_io.input          = NULL;
    sbc->dec_io.check_buf      = sbc_io_check_buf;
    sbc->dec_io.output         = sbc_io_output;
    sbc->dec_io.get_lslen      = sbc_io_get_lslen;
    sbc->dec_io.store_rev_data = sbc_io_store_rev_data;
    sbc->dec_io.input_fr       = sbc_io_input_fr;

    const u32 dcbuf_sz = sbc->dec_ops->need_dcbuf_size(&sbc->dcf_obj);
    sbc->dc_buf = zalloc(dcbuf_sz);
    if (sbc->dc_buf == NULL) {
        free(sbc);
        return NULL;
    }
    const u32 skbuf_sz = sbc->dec_ops->need_skbuf_size(&sbc->dcf_obj);
    if (skbuf_sz != 0u) {
        sbc->stk_buf = zalloc(skbuf_sz);
        if (sbc->stk_buf == NULL) {
            free(sbc->dc_buf);
            free(sbc);
            return NULL;
        }
    }
    return sbc;
}

static int sbc_decoder_run(void *_sbc)
{
    struct sbc_decoder *sbc = (struct sbc_decoder *)_sbc;
    if (sbc == NULL) {
        return 0;
    }
    if (sbc->start == 0u) {
        if (sbc_decoder_start(sbc) != 0) {
            return 0;
        }
    }
    if (sbc_decoder_fill_frame(sbc)) {
        return 0;
    }
    const u32 err = sbc->dec_ops->run(sbc->dc_buf, 0u, sbc->stk_buf);
    if (err != (u32)NO_ERR) {
        if (sbc->file_type != 0u) {
            if (err == (u32)ERR_READ_NO_DATA) {
                return (int)(NODE_STA_DEC_END | NODE_STA_STOP);
            }
            return 0;
        }
        if (err == (u32)ERR_NEED_NEW_PACKET || err == (u32)ERR_READ_NO_DATA) {
            (void)sbc_decoder_fill_frame(sbc);
            if (sbc->frame != NULL) {
                decoder_plug_free_frame(sbc->priv, sbc->frame);
                sbc->frame = NULL;
            }
        }
    }
    return 0;
}

static int sbc_decoder_ioctl(void *_sbc, int cmd, int arg)
{
    struct sbc_decoder *sbc = (struct sbc_decoder *)_sbc;
    if (sbc == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_GET_FMT:
        return sbc_decoder_get_fmt(sbc, (struct stream_fmt *)(uintptr_t)arg);
    case NODE_IOC_SET_FMT: {
        const struct stream_fmt *fmt = (const struct stream_fmt *)(uintptr_t)arg;
        if (fmt != NULL) {
            if (fmt->coding_type == AUDIO_CODING_PCM) {
                sbc->channel_mode = fmt->channel_mode;
                const u8 ch = (fmt->channel_mode == (u8)AUDIO_CH_MIX) ? 19u : fmt->channel_mode;
                sbc->output_nch = (u8)(ch >> 4u);
                sbc_set_output_channel(sbc, ch);
            } else {
                sbc->nch = (u8)(fmt->channel_mode >> 4u);
            }
        }
        break;
    }
    case NODE_IOC_SET_SCENE:
        if (is_tone_scene((u8)arg)) {
            sbc->file_type = 1u;
        }
        break;
    case NODE_IOC_SET_CHANNEL: {
        const u8 ch = remap_channel_mode((u8)arg, sbc->output_nch, 19u);
        sbc->channel_mode = (ch == 19u) ? (u8)AUDIO_CH_MIX : ch;
        sbc_set_output_channel(sbc, sbc->channel_mode);
        break;
    }
    case NODE_IOC_START:
        if (sbc->file_type == 0u && sbc->dec_ops != NULL) {
            return sbc_decoder_start(sbc);
        }
        break;
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        sbc_decoder_stop(sbc);
        break;
    default:
        break;
    }
    return 0;
}

static void sbc_decoder_close(void *_sbc)
{
    if (_sbc != NULL) {
        sbc_decoder_stop((struct sbc_decoder *)_sbc);
        free(_sbc);
    }
}

REGISTER_DECODER_PLUG(sbc_decoder_sw_plug) = {
    .coding_type = AUDIO_CODING_SBC,
    .init        = sbc_decoder_open,
    .run         = sbc_decoder_run,
    .ioctl       = sbc_decoder_ioctl,
    .release     = sbc_decoder_close,
};

/* -------------------------------------------------------------------------
 * 5. msbc_dec_hw / msbc_dec replacement: msbc_decoder_sw_plug (0x20)
 * ------------------------------------------------------------------------- */

static const u8 k_msbc_mute_frame[58] = {
    0xADu, 0x00u, 0x00u, 0xC5u, 0x00u, 0x00u, 0x00u, 0x00u,
    0x77u, 0x6Du, 0xB6u, 0xDDu, 0xDBu, 0x6Du, 0xB7u, 0x76u,
    0xDBu, 0x6Du, 0xDDu, 0xB6u, 0xDBu, 0x77u, 0x6Du, 0xB6u,
    0xDDu, 0xDBu, 0x6Du, 0xB7u, 0x76u, 0xDBu, 0x6Du, 0xDDu,
    0xB6u, 0xDBu, 0x77u, 0x6Du, 0xB6u, 0xDDu, 0xDBu, 0x6Du,
    0xB7u, 0x76u, 0xDBu, 0x6Du, 0xDDu, 0xB6u, 0xDBu, 0x77u,
    0x6Du, 0xB6u, 0xDDu, 0xDBu, 0x6Du, 0xB7u, 0x76u, 0xDBu,
    0x6Cu, 0x00u,
};

struct msbc_decoder {
    struct decoder_hdl *priv;
    BT_ESCO_CODEC_D *ops;
    void *calc_buf;
    int frame_len;
    int output_len;
    u8 pkt_buf[60];
    s16 reserved[128];
    u8 *indata;
    u8 *outdata;
    s16 remain_len;
    u8 repair_flag;
    u8 err_byte_cnt;
    u8 remain_in_len;
    u8 output_flag;
    u8 read_mode;
    int fpos;
};
_Static_assert(sizeof(struct msbc_decoder) == 356u,
               "msbc_decoder ABI must be 356 bytes");

static void msbc_output_finish(struct msbc_decoder *msbc, u8 *buf, int size)
{
    if (size <= 0) {
        return;
    }
    const int wlen = decoder_plug_output_data(msbc->priv,
                                              buf,
                                              (u16)size,
                                              AUDIO_CH_MIX,
                                              &msbc->repair_flag);
    const int rem = (wlen > 0 && wlen < size) ? (size - wlen) : ((wlen <= 0) ? size : 0);
    msbc->remain_len  = (s16)rem;
    msbc->output_flag = 1u;
}

static void msbc_dec_recover_frame(struct msbc_decoder *msbc)
{
    if (msbc->indata == NULL || msbc->outdata == NULL || msbc->calc_buf == NULL) {
        return;
    }
    memcpy(msbc->indata, k_msbc_mute_frame, sizeof(k_msbc_mute_frame));
    msbc->repair_flag = 5u;
    (void)msbc->ops->decode(msbc->calc_buf,
                            msbc->indata,
                            (s16 *)(void *)msbc->outdata,
                            (s16)sizeof(k_msbc_mute_frame));
    msbc_output_finish(msbc, msbc->outdata, msbc->output_len);
}

static void msbc_decoder_start(struct msbc_decoder *msbc)
{
    msbc->ops = get_msbc_dec_ops();
    if (msbc->ops == NULL) {
        return;
    }
    msbc->calc_buf = zalloc(msbc->ops->need_buf());
    if (msbc->calc_buf == NULL) {
        return;
    }
    (void)msbc->ops->init(msbc->calc_buf);
    msbc->frame_len = (int)msbc->ops->set_bitpool(msbc->calc_buf, 26u) + 2;
    if (msbc->frame_len > 0) {
        msbc->indata = (u8 *)zalloc((size_t)msbc->frame_len);
    }
    msbc->output_len = 240;
    msbc->outdata    = (u8 *)zalloc((size_t)msbc->output_len);
}

static void msbc_decoder_stop(struct msbc_decoder *msbc)
{
    if (msbc->calc_buf != NULL) {
        free(msbc->calc_buf);
        msbc->calc_buf = NULL;
    }
    if (msbc->indata != NULL) {
        free(msbc->indata);
        msbc->indata = NULL;
    }
    if (msbc->outdata != NULL) {
        free(msbc->outdata);
        msbc->outdata = NULL;
    }
    msbc->ops           = NULL;
    msbc->remain_len    = 0;
    msbc->remain_in_len = 0u;
    msbc->err_byte_cnt  = 0u;
}

static void *msbc_decoder_open(struct decoder_hdl *priv)
{
    struct msbc_decoder *msbc = (struct msbc_decoder *)zalloc(sizeof(*msbc));
    if (msbc == NULL) {
        return NULL;
    }
    msbc->priv = priv;
    if (priv != NULL) {
        priv->decoder_out_bit_wide = 0u;
    }
    return msbc;
}

static int msbc_decoder_run(void *_msbc)
{
    struct msbc_decoder *msbc = (struct msbc_decoder *)_msbc;
    if (msbc == NULL) {
        return 0;
    }

    if (msbc->remain_len > 0 && msbc->outdata != NULL) {
        const int off = msbc->output_len - (int)msbc->remain_len;
        msbc_output_finish(msbc, msbc->outdata + off, (int)msbc->remain_len);
        if (msbc->remain_len > 0) {
            return 0;
        }
    }

    if (msbc->read_mode != 0u) {
        if (msbc->ops == NULL) {
            msbc_decoder_start(msbc);
            msbc->fpos = 0;
        }
        if (msbc->ops == NULL || msbc->calc_buf == NULL || msbc->indata == NULL || msbc->outdata == NULL) {
            return 0;
        }
        const int rlen = decoder_plug_read_data(msbc->priv, (u32)msbc->fpos, msbc->indata, 58u);
        msbc->fpos += rlen;
        if (rlen == 0) {
            return (int)(NODE_STA_DEC_END | NODE_STA_STOP);
        }
        const int err = (int)msbc->ops->decode(msbc->calc_buf,
                                               msbc->indata,
                                               (s16 *)(void *)msbc->outdata,
                                               58);
        if (err == 0 || err == 3 || err == -14) {
            msbc_output_finish(msbc, msbc->outdata, msbc->output_len);
            return 0;
        }
        if (err == 129) {
            msbc_dec_recover_frame(msbc);
            return 0;
        }
        return -14;
    }

    struct stream_frame *frame = decoder_plug_pull_frame(msbc->priv);
    if (frame == NULL) {
        return 0;
    }
    if (msbc->ops == NULL) {
        msbc_decoder_start(msbc);
    }
    if (msbc->ops == NULL || msbc->calc_buf == NULL || msbc->outdata == NULL) {
        decoder_plug_free_frame(msbc->priv, frame);
        return 0;
    }

    msbc->repair_flag = is_plc_magic_8b(frame) ? 5u : 0u;
    if (config_msbc_decode_input_frame_replace == 1 && frame->len >= 60u) {
        memcpy(frame->data + 2u, k_msbc_mute_frame, sizeof(k_msbc_mute_frame));
    }

    msbc->output_flag = 0u;
    u16 pos = 0u;

    if (msbc->remain_in_len != 0u) {
        if ((u32)msbc->remain_in_len + (u32)frame->len <= 57u) {
            memcpy(msbc->pkt_buf + msbc->remain_in_len, frame->data, frame->len);
            msbc->remain_in_len = (u8)(msbc->remain_in_len + frame->len);
            decoder_plug_free_frame(msbc->priv, frame);
            return 0;
        }
        const u16 take = (u16)(58u - msbc->remain_in_len);
        memcpy(msbc->pkt_buf + msbc->remain_in_len, frame->data, take);
        msbc->remain_in_len = 0u;
        if (msbc->ops->decode(msbc->calc_buf,
                              msbc->pkt_buf,
                              (s16 *)(void *)msbc->outdata,
                              58) != 0u) {
            msbc_dec_recover_frame(msbc);
            decoder_plug_free_frame(msbc->priv, frame);
            return 0;
        }
        msbc_output_finish(msbc, msbc->outdata, msbc->output_len);
        pos = take;
    }

    while (pos < frame->len) {
        if (frame->data[pos] == PHON_MSBC_SYNCWORD) {
            bool h2_ok = true;
            if (pos >= 2u) {
                const u16 h2 = (u16)(((u16)(frame->data[pos - 1u] & 0x0Fu) << 8u) |
                                     (u16)frame->data[pos - 2u]);
                h2_ok = (h2 == 0x0801u);
            }
            if (!h2_ok) {
                pos++;
                msbc->err_byte_cnt++;
            } else {
                msbc->err_byte_cnt = 0u;
                const u16 rem = (u16)(frame->len - pos);
                if (rem >= 58u) {
                    if (msbc->ops->decode(msbc->calc_buf,
                                          frame->data + pos,
                                          (s16 *)(void *)msbc->outdata,
                                          58) != 0u) {
                        msbc_dec_recover_frame(msbc);
                        break;
                    }
                    msbc_output_finish(msbc, msbc->outdata, msbc->output_len);
                    pos = (u16)(pos + 58u);
                } else {
                    if (msbc->remain_in_len == 0u) {
                        memcpy(msbc->pkt_buf, frame->data + pos, rem);
                        msbc->remain_in_len = (u8)rem;
                        if (msbc->output_flag == 0u) {
                            msbc_dec_recover_frame(msbc);
                        }
                        break;
                    }
                    pos++;
                }
            }
        } else {
            pos++;
            msbc->err_byte_cnt++;
        }

        if (msbc->err_byte_cnt == 60u) {
            msbc_dec_recover_frame(msbc);
            msbc->err_byte_cnt = 0u;
        }
    }

    decoder_plug_free_frame(msbc->priv, frame);
    return 0;
}

static int msbc_decoder_ioctl(void *_msbc, int cmd, int arg)
{
    struct msbc_decoder *msbc = (struct msbc_decoder *)_msbc;
    if (msbc == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_SET_SCENE:
        if (is_tone_scene((u8)arg)) {
            msbc->read_mode = 1u;
        }
        break;
    case NODE_IOC_START:
        if (msbc->read_mode == 0u && msbc->ops == NULL) {
            msbc_decoder_start(msbc);
        }
        break;
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        msbc_decoder_stop(msbc);
        break;
    default:
        break;
    }
    return 0;
}

static void msbc_decoder_close(void *_msbc)
{
    if (_msbc != NULL) {
        msbc_decoder_stop((struct msbc_decoder *)_msbc);
        free(_msbc);
    }
}

REGISTER_DECODER_PLUG(msbc_decoder_sw_plug) = {
    .coding_type = AUDIO_CODING_MSBC,
    .init        = msbc_decoder_open,
    .run         = msbc_decoder_run,
    .ioctl       = msbc_decoder_ioctl,
    .release     = msbc_decoder_close,
};

/* -------------------------------------------------------------------------
 * 6. msbc_enc.c.o replacement: msbc_encoder_plug (AUDIO_CODING_MSBC 0x20)
 * ------------------------------------------------------------------------- */

static const u8 k_msbc_h2_seq[4] = { 0x08u, 0x38u, 0xC8u, 0xF8u };

struct msbc_encoder {
    u8 seq_idx;
    u8 sw_hw_option;
    void *priv;
    int output_len;
    void *calc_buf;
    u8 inbuf[240];
    BT_ESCO_CODEC_E *ops;
};

static void *msbc_encoder_open(void *priv)
{
    struct msbc_encoder *msbc = (struct msbc_encoder *)zalloc(sizeof(*msbc));
    if (msbc == NULL) {
        return NULL;
    }
    msbc->priv = priv;
    return msbc;
}

static int msbc_encoder_run(void *_msbc)
{
    struct msbc_encoder *msbc = (struct msbc_encoder *)_msbc;
    if (msbc == NULL || msbc->ops == NULL || msbc->calc_buf == NULL) {
        return 0;
    }
    const int rlen = encoder_plug_read_data(msbc->priv, msbc->inbuf, 240u);
    if (rlen == 0) {
        return 0;
    }
    const u16 frame_sz = (u16)(msbc->output_len + 2);
    struct stream_frame *out_frame = encoder_plug_get_output_frame(msbc->priv, frame_sz);
    if (out_frame == NULL) {
        return 0;
    }
    const u32 err = msbc->ops->encode(msbc->calc_buf,
                                      (s16 *)(void *)msbc->inbuf,
                                      out_frame->data + 2u,
                                      240);
    if (err != 0u) {
        encoder_plug_free_frame(msbc->priv, out_frame);
        return msbc->output_len;
    }
    out_frame->data[0] = 0x01u;
    out_frame->data[1] = k_msbc_h2_seq[msbc->seq_idx & 3u];
    msbc->seq_idx = (u8)((msbc->seq_idx + 1u) & 3u);
    out_frame->len   = frame_sz;
    out_frame->delay = 75u;
    encoder_plug_put_output_frame(msbc->priv, out_frame);
    return 0;
}

static int msbc_encoder_ioctl(void *_msbc, int cmd, int arg)
{
    struct msbc_encoder *msbc = (struct msbc_encoder *)_msbc;
    if (msbc == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_SET_PRIV_FMT: {
        const struct encoder_fmt *fmt = (const struct encoder_fmt *)(uintptr_t)arg;
        if (fmt != NULL) {
            msbc->sw_hw_option = fmt->sw_hw_option;
        }
        break;
    }
    case NODE_IOC_START:
        if (msbc->calc_buf == NULL) {
            msbc->ops = get_msbc_enc_ops();
            if (msbc->ops != NULL) {
                msbc->calc_buf = zalloc(msbc->ops->need_buf() + 3u);
                if (msbc->calc_buf != NULL) {
                    (void)msbc->ops->init(msbc->calc_buf);
                    msbc->output_len = (int)msbc->ops->set_bitpool(msbc->calc_buf,
                                                                   PHON_MSBC_DEFAULT_BITPOOL);
                }
            }
        }
        break;
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        if (msbc->calc_buf != NULL) {
            free(msbc->calc_buf);
            msbc->calc_buf = NULL;
        }
        break;
    default:
        break;
    }
    return 0;
}

static void msbc_encoder_close(void *_msbc)
{
    if (_msbc != NULL) {
        struct msbc_encoder *msbc = (struct msbc_encoder *)_msbc;
        if (msbc->calc_buf != NULL) {
            free(msbc->calc_buf);
            msbc->calc_buf = NULL;
        }
        free(msbc);
    }
}

REGISTER_ENCODER_PLUG(msbc_encoder_plug) = {
    .coding_type = AUDIO_CODING_MSBC,
    .init        = msbc_encoder_open,
    .run         = msbc_encoder_run,
    .ioctl       = msbc_encoder_ioctl,
    .release     = msbc_encoder_close,
};

/* -------------------------------------------------------------------------
 * 7. lc3_dec.c.o replacement: lc3_dec_plug (AUDIO_CODING_LC3 0x400000)
 * ------------------------------------------------------------------------- */

struct lc3_decoder {
    struct decoder_hdl *priv;
    u8 *dc_buf;
    u8 *st_buf;
    u32 stbuf_size;
    LC3_CODEC_INFO info;
    LC3_CODEC_IO dec_io;
    LC3_CODEC_OPS *ops;
    u8 *data;
    u8 start;
    u8 dec_out_ch_mode;
    struct stream_frame *in_frame;
    u8 output_mode;
    u8 output_nch;
    u16 frame_len;
    u8 *frame_buf;
};
_Static_assert(sizeof(struct lc3_decoder) == 68u,
               "lc3_decoder ABI must be 68 bytes");

static u16 lc3_dec_io_input(void *_lc3, u8 *buf, u16 len)
{
    struct lc3_decoder *lc3 = (struct lc3_decoder *)_lc3;
    if (lc3 == NULL || buf == NULL || len == 0u) {
        return 0u;
    }
    if (lc3->in_frame == NULL) {
        lc3->in_frame = decoder_plug_pull_frame(lc3->priv);
        if (lc3->in_frame == NULL) {
            return 0u;
        }
    }
    struct stream_frame *frame = lc3->in_frame;
    const u16 avail = (frame->len > frame->offset)
                          ? (u16)(frame->len - frame->offset)
                          : 0u;
    const u16 copy_len = (len < avail) ? len : avail;
    if (copy_len > 0u) {
        memcpy(buf, frame->data + frame->offset, copy_len);
        frame->offset = (u16)(frame->offset + copy_len);
    }
    if (frame->offset >= frame->len) {
        decoder_plug_free_frame(lc3->priv, frame);
        lc3->in_frame = NULL;
    }
    return copy_len;
}

static u16 lc3_dec_io_output(void *_lc3, u8 *data, u16 len)
{
    struct lc3_decoder *lc3 = (struct lc3_decoder *)_lc3;
    if (lc3 == NULL || data == NULL || len == 0u) {
        return 0u;
    }
    const int wlen = decoder_plug_output_data(lc3->priv,
                                              data,
                                              len,
                                              lc3->output_mode,
                                              NULL);
    return (wlen > 0) ? (u16)wlen : 0u;
}

static void lc3_decoder_start(struct lc3_decoder *lc3)
{
    if (lc3->start != 0u) {
        return;
    }
    lc3->ops = get_lc3_dec_ops();
    if (lc3->ops == NULL) {
        return;
    }
    if (lc3->ops->need_dcbuf_size != NULL && lc3->dc_buf == NULL) {
        const u32 sz = lc3->ops->need_dcbuf_size(&lc3->info);
        lc3->dc_buf = (u8 *)zalloc(sz);
        if (lc3->dc_buf == NULL) {
            return;
        }
    }
    if (lc3->ops->need_stbuf_size != NULL && lc3->st_buf == NULL) {
        lc3->stbuf_size = lc3->ops->need_stbuf_size(&lc3->info);
        if ((LC3_CODEC_STKBUF_RELEASE_ENABLE == 0 || config_lc3_dec_use_malloc == 0) &&
            lc3->stbuf_size != 0u) {
            lc3->st_buf = (u8 *)zalloc(lc3->stbuf_size);
            if (lc3->st_buf == NULL) {
                return;
            }
        }
    }

    lc3->dec_io.priv        = lc3;
    lc3->dec_io.input_data  = lc3_dec_io_input;
    lc3->dec_io.output_data = lc3_dec_io_output;

    if (lc3->ops->open(lc3->dc_buf, &lc3->dec_io, &lc3->info) != 0u) {
        return;
    }
    if (lc3->ops->codec_config != NULL) {
        lc3->frame_len = (u16)lc3->ops->codec_config(lc3->dc_buf, GET_EDFRAME_LEN, NULL);
        u32 flen_u32 = lc3->frame_len;
        (void)lc3->ops->codec_config(lc3->dc_buf, SET_EDFRAME_LEN, &flen_u32);
        u32 dec_mode = 1u;
        (void)lc3->ops->codec_config(lc3->dc_buf, SET_DECODE_MODE, &dec_mode);
        (void)lc3->ops->codec_config(lc3->dc_buf, SET_FADE_IN_TMS, NULL);
    }
    lc3->start = 1u;
}

static void lc3_decoder_set_output_channel(struct lc3_decoder *lc3, u8 output_channel)
{
    if (lc3->start == 0u) {
        lc3_decoder_start(lc3);
    }
    if (lc3->ops == NULL || lc3->ops->codec_config == NULL || lc3->dc_buf == NULL) {
        return;
    }
    LC3_DEC_CH_OPUT_PARA param;
    memset(&param, 0, sizeof(param));

    if (lc3->info.nch == 1u && lc3->output_nch == 2u) {
        lc3->output_nch      = 1u;
        param.mode           = LC3_L_OUT;
        param.pL             = 8192;
        lc3->dec_out_ch_mode = LC3_L_OUT;
        output_channel       = AUDIO_CH_L;
    } else {
        switch (output_channel) {
        case AUDIO_CH_LR:
        case AUDIO_CH_DUAL_L:
        case AUDIO_CH_DUAL_R:
        case AUDIO_CH_DUAL_LR:
            param.mode           = LC3_NORMAL_CH;
            lc3->dec_out_ch_mode = LC3_NORMAL_CH;
            break;
        case AUDIO_CH_L:
            param.mode           = LC3_L_OUT;
            param.pL             = 8192;
            lc3->dec_out_ch_mode = LC3_L_OUT;
            break;
        case AUDIO_CH_R:
            param.mode           = LC3_R_OUT;
            param.pR             = 8192;
            lc3->dec_out_ch_mode = LC3_R_OUT;
            break;
        case 19u:
        case AUDIO_CH_MIX:
            param.mode           = LC3_LR_MEAN;
            param.pL             = 8192;
            param.pR             = 8192;
            lc3->dec_out_ch_mode = LC3_LR_MEAN;
            break;
        default:
            break;
        }
    }
    (void)lc3->ops->codec_config(lc3->dc_buf, SET_DEC_CH_MODE, &param);
    lc3->output_mode = output_channel;
}

static void *lc3_decoder_open(struct decoder_hdl *priv)
{
    struct lc3_decoder *lc3 = (struct lc3_decoder *)zalloc(sizeof(*lc3));
    if (lc3 == NULL) {
        return NULL;
    }
    lc3->priv = priv;
    const u8 s24 = (priv != NULL &&
                    priv->data_wide.oport_data_wide != 0u &&
                    LC3_DECODE_O24bit_ENABLE != 0)
                       ? 1u
                       : 0u;
    lc3->info.if_s24 = s24;
    if (priv != NULL) {
        priv->decoder_out_bit_wide = s24;
    }
    return lc3;
}

static int lc3_decoder_run(void *_lc3)
{
    struct lc3_decoder *lc3 = (struct lc3_decoder *)_lc3;
    if (lc3 == NULL) {
        return 0;
    }
    if (lc3->start == 0u) {
        lc3_decoder_start(lc3);
    }
    if (lc3->ops == NULL || lc3->dc_buf == NULL) {
        return 0;
    }
    if (LC3_CODEC_STKBUF_RELEASE_ENABLE != 0 &&
        config_lc3_dec_use_malloc != 0 &&
        lc3->st_buf == NULL &&
        lc3->stbuf_size != 0u) {
        lc3->st_buf = (u8 *)zalloc(lc3->stbuf_size);
        if (lc3->st_buf == NULL) {
            return 0;
        }
    }
    (void)lc3->ops->run(lc3->dc_buf, lc3->st_buf);
    if (LC3_CODEC_STKBUF_RELEASE_ENABLE != 0 &&
        config_lc3_dec_use_malloc != 0 &&
        lc3->st_buf != NULL) {
        free(lc3->st_buf);
        lc3->st_buf = NULL;
    }
    return 0;
}

static int lc3_decoder_ioctl(void *_lc3, int cmd, int arg)
{
    struct lc3_decoder *lc3 = (struct lc3_decoder *)_lc3;
    if (lc3 == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_SET_FMT: {
        const struct stream_fmt *fmt = (const struct stream_fmt *)(uintptr_t)arg;
        if (fmt != NULL) {
            if (fmt->coding_type == AUDIO_CODING_LC3) {
                lc3->info.nch     = (u16)(fmt->channel_mode >> 4u);
                lc3->info.sr      = fmt->sample_rate;
                lc3->info.br      = fmt->bit_rate;
                lc3->info.fr_dms  = fmt->frame_dms;
                lc3->info.ep_mode = 0u;
                lc3->output_mode  = fmt->channel_mode;
            } else {
                lc3->output_nch  = (u8)(fmt->channel_mode >> 4u);
                lc3->output_mode = fmt->channel_mode;
                lc3_decoder_set_output_channel(lc3, fmt->channel_mode);
            }
        }
        break;
    }
    case NODE_IOC_SET_CHANNEL:
        if (lc3->start != 0u) {
            const u8 ch = remap_channel_mode((u8)arg, lc3->output_nch, (u8)AUDIO_CH_MIX);
            lc3_decoder_set_output_channel(lc3, ch);
        }
        break;
    case NODE_IOC_START:
        if (lc3->start == 0u) {
            lc3_decoder_start(lc3);
        }
        break;
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        lc3->start       = 0u;
        lc3->output_mode = 0u;
        break;
    default:
        break;
    }
    return 0;
}

static void lc3_decoder_close(void *_lc3)
{
    struct lc3_decoder *lc3 = (struct lc3_decoder *)_lc3;
    if (lc3 == NULL) {
        return;
    }
    if (lc3->in_frame != NULL) {
        decoder_plug_free_frame(lc3->priv, lc3->in_frame);
        lc3->in_frame = NULL;
    }
    if (lc3->dc_buf != NULL) {
        free(lc3->dc_buf);
        lc3->dc_buf = NULL;
    }
    if (lc3->st_buf != NULL) {
        free(lc3->st_buf);
        lc3->st_buf = NULL;
    }
    free(lc3);
}

REGISTER_DECODER_PLUG(lc3_dec_plug) = {
    .coding_type = AUDIO_CODING_LC3,
    .init        = lc3_decoder_open,
    .run         = lc3_decoder_run,
    .ioctl       = lc3_decoder_ioctl,
    .release     = lc3_decoder_close,
};

/* -------------------------------------------------------------------------
 * 8. ldac_dec.c.o replacement: ldac_dec_plug (AUDIO_CODING_LDAC 0x20000)
 * ------------------------------------------------------------------------- */

struct ldac_lib_info {
    u16 version;
    u8 release;
    u8 limit_time;
};
_Static_assert(sizeof(struct ldac_lib_info) == 4u,
               "ldac_lib_info ABI must be 4 bytes");

struct ldac_frame_info {
    u32 samplerate;
    u16 mdchannels;
    u16 lock_sr_ch;
    int frlen;
};
_Static_assert(sizeof(struct ldac_frame_info) == 12u,
               "ldac_frame_info ABI must be 12 bytes");

struct ldac_switch_nch_mode {
    int switch_mode;
};
_Static_assert(sizeof(struct ldac_switch_nch_mode) == 4u,
               "ldac_switch_nch_mode ABI must be 4 bytes");

struct ldac_decoder {
    struct decoder_hdl *priv;
    struct if_decoder_io io_ops;
    audio_decoder_ops *ops;
    int dec_channels;
    void *dec_buf;
    u32 sample_rate;
    u8 nchannels;
    u8 output_nch;
    u8 output_mode;
    u8 start;
    u8 chconfig_id;
    u8 lib_type;
    u8 frame_flag;
    u8 frame_num;
    u8 jl_lib_offset;
    u16 frame_len;
    u16 remain_len;
    s16 *output_buf;
    u16 detect_packet_len;
    struct stream_frame *in_frame;
    deccfg_inf dcf_obj;
    void *stk_buf;
    u8 *detect_packet;
};
_Static_assert(sizeof(struct ldac_decoder) == 96u,
               "ldac_decoder ABI must be 96 bytes");

static int ldac_decoder_check_buf(void *priv, u32 addr, void *buf);

static int ldac_decoder_input(void *_ldac, u32 addr, void *buf, int len, u8 type)
{
    (void)addr;
    (void)type;
    struct ldac_decoder *ldac = (struct ldac_decoder *)_ldac;
    if (ldac == NULL || buf == NULL || len <= 0) {
        return 0;
    }
    if (ldac->in_frame == NULL) {
        ldac->in_frame = decoder_plug_pull_frame(ldac->priv);
        if (ldac->in_frame == NULL) {
            return 0;
        }
    }

    struct stream_frame *frame = ldac->in_frame;
    ldac->frame_flag = 0u;
    if ((frame->flags & 4u) != 0u) {
        decoder_plug_free_frame(ldac->priv, frame);
        ldac->in_frame   = NULL;
        ldac->remain_len = (u16)((u32)ldac->frame_num * (u32)ldac->frame_len);
        ldac->frame_flag = 5u;
        return 0;
    }

    ldac->frame_num = 0u;
    ldac->frame_len = 0u;
    if (ldac->lib_type == 0u && ldac->jl_lib_offset != 0u) {
        if ((u32)frame->offset + (u32)ldac->jl_lib_offset <= (u32)frame->len) {
            frame->offset = (u16)(frame->offset + (u16)ldac->jl_lib_offset);
        }
    }
    const u16 avail = (frame->len > frame->offset)
                          ? (u16)(frame->len - frame->offset)
                          : 0u;
    const u16 copy_len = ((int)avail > len) ? (u16)len : avail;
    if (copy_len > 0u) {
        memcpy(buf, frame->data + frame->offset, copy_len);
        frame->offset = (u16)(frame->offset + copy_len);
    }
    if (frame->offset >= frame->len) {
        decoder_plug_free_frame(ldac->priv, frame);
        ldac->in_frame = NULL;
    }
    return (int)copy_len;
}

static int ldac_decoder_check_buf(void *priv, u32 addr, void *buf)
{
    return ldac_decoder_input(priv, addr, buf, 512, 0u);
}

static u32 ldac_decoder_get_lslen(void *priv)
{
    (void)priv;
    return 0x7FFFFFFFu;
}

static int ldac_decoder_output(void *_ldac, void *data, int len)
{
    struct ldac_decoder *ldac = (struct ldac_decoder *)_ldac;
    const int ret = decoder_plug_output_data(ldac->priv,
                                             (u8 *)data,
                                             (u16)len,
                                             ldac->output_mode,
                                             NULL);
    if (ret == len) {
        ldac->frame_num++;
        ldac->frame_len  = (u16)len;
        ldac->output_buf = (s16 *)data;
    }
    return ret;
}

static bool ldac_decoder_fill_frame(struct ldac_decoder *ldac)
{
    if (ldac->frame_flag != 5u || ldac->remain_len == 0u) {
        return false;
    }
    if (ldac->frame_len == 0u) {
        ldac->remain_len = 0u;
        return false;
    }
    while (ldac->remain_len != 0u) {
        const u16 chunk = (ldac->remain_len > ldac->frame_len)
                              ? ldac->frame_len
                              : ldac->remain_len;
        u8 *silence = (u8 *)zalloc(chunk);
        if (silence == NULL) {
            return true;
        }
        const int wlen = decoder_plug_output_data(ldac->priv,
                                                  silence,
                                                  chunk,
                                                  ldac->output_mode,
                                                  NULL);
        free(silence);
        if (wlen <= 0) {
            return true;
        }
        const u16 step = ((u32)wlen > (u32)ldac->remain_len) ? ldac->remain_len : (u16)wlen;
        ldac->remain_len = (u16)(ldac->remain_len - step);
        if (wlen < (int)chunk) {
            return true;
        }
    }
    return false;
}

static void ldac_decoder_set_output_channel(struct ldac_decoder *ldac, u8 output_channel)
{
    if (ldac->ops == NULL || ldac->ops->dec_config == NULL || ldac->dec_buf == NULL) {
        return;
    }
    if (ldac->output_mode == output_channel && ldac->start != 0u) {
        return;
    }
    AUDIO_DEC_CH_OPUT_PARA param;
    memset(&param, 0, sizeof(param));
    switch (output_channel) {
    case AUDIO_CH_LR:
    case AUDIO_CH_DUAL_L:
    case AUDIO_CH_DUAL_R:
    case AUDIO_CH_DUAL_LR:
        param.mode = (ldac->nchannels == 1u) ? 1u : 0u;
        ldac->dec_channels = (int)ldac->nchannels;
        break;
    case AUDIO_CH_L:
        param.mode = 1u;
        ldac->dec_channels = 1;
        break;
    case AUDIO_CH_R: {
        struct ldac_switch_nch_mode sw = { .switch_mode = 0 };
        (void)ldac->ops->dec_config(ldac->dec_buf, 0x85u, &sw);
        param.mode = 2u;
        ldac->dec_channels = 1;
        break;
    }
    case 19u:
    case AUDIO_CH_MIX:
        if (ldac->nchannels <= 1u) {
            param.mode = 1u;
        } else {
            param.mode = 3u;
            param.pL = 8192;
            param.pR = 8192;
        }
        ldac->dec_channels = 1;
        break;
    default:
        break;
    }
    (void)ldac->ops->dec_config(ldac->dec_buf, SET_DEC_CH_MODE, &param);
    ldac->output_mode = output_channel;
}

static int ldac_get_chconfig_id(struct ldac_decoder *ldac)
{
    if (ldac->in_frame == NULL) {
        ldac->in_frame = decoder_plug_pull_frame(ldac->priv);
        if (ldac->in_frame == NULL) {
            return -EINVAL;
        }
    }
    const struct stream_frame *frame = ldac->in_frame;
    for (u8 i = 0u; i < 3u && (u16)(i + 1u) < frame->len; ++i) {
        if (frame->data[i] == 0xAAu) {
            ldac->chconfig_id   = (u8)((frame->data[i + 1u] >> 3u) & 0x03u);
            ldac->jl_lib_offset = i;
            return 0;
        }
    }
    return 0;
}

static void ldac_decoder_start(struct ldac_decoder *ldac)
{
    u16 mapped = ldac->chconfig_id;
    if (ldac->lib_type != 0u) {
        if (ldac->chconfig_id == 0u) {
            mapped = 4u;
        } else if (ldac->chconfig_id == 1u) {
            mapped = 2u;
        } else if (ldac->chconfig_id == 2u) {
            mapped = 1u;
        } else {
            mapped = 0u;
        }
    }
    struct ldac_frame_info info = {
        .samplerate = ldac->sample_rate,
        .mdchannels = mapped,
        .lock_sr_ch = 1u,
        .frlen      = 1024,
    };
    AUDIO_DECODE_PARA para = { .mode = 1u };
    (void)ldac->ops->dec_config(ldac->dec_buf, 0x84u, &info);
    (void)ldac->ops->dec_config(ldac->dec_buf, SET_DECODE_MODE, &para);
    ldac_decoder_set_output_channel(ldac, ldac->output_mode);
    ldac->start = 1u;
}

static void *ldac_decoder_open(struct decoder_hdl *priv)
{
    struct ldac_decoder *ldac = (struct ldac_decoder *)zalloc(sizeof(*ldac));
    if (ldac == NULL) {
        return NULL;
    }
    ldac->priv = priv;
    ldac->ops  = get_ldac_ops();
    if (ldac->ops == NULL) {
        free(ldac);
        return NULL;
    }

    ldac->io_ops.priv           = ldac;
    ldac->io_ops.input          = ldac_decoder_input;
    ldac->io_ops.check_buf      = ldac_decoder_check_buf;
    ldac->io_ops.output         = ldac_decoder_output;
    ldac->io_ops.get_lslen      = ldac_decoder_get_lslen;
    ldac->io_ops.store_rev_data = NULL;
    ldac->io_ops.input_fr       = NULL;

    const u8 out_24 = (priv != NULL &&
                    priv->data_wide.oport_data_wide != 0u &&
                    config_media_24bit_enable != 0)
                       ? 1u
                       : 0u;
    ldac->dcf_obj.bitwidth = (out_24 != 0u) ? 24u : 16u;
    if (priv != NULL) {
        priv->decoder_out_bit_wide = out_24;
    }
    ldac->dcf_obj.channels = (u32)CONFIG_DEC_SUPPORT_CHANNELS;
    ldac->dcf_obj.sr       = (u32)CONFIG_DEC_SUPPORT_SAMPLERATE;

    ldac->dec_buf = zalloc(ldac->ops->need_dcbuf_size(&ldac->dcf_obj));
    if (ldac->dec_buf == NULL) {
        free(ldac);
        return NULL;
    }
    const u32 sk_sz = ldac->ops->need_skbuf_size(&ldac->dcf_obj);
    if (sk_sz != 0u) {
        ldac->stk_buf = zalloc(sk_sz);
        if (ldac->stk_buf == NULL) {
            free(ldac->dec_buf);
            free(ldac);
            return NULL;
        }
    }

    (void)ldac->ops->open(ldac->dec_buf, ldac->stk_buf, &ldac->io_ops, NULL, &ldac->dcf_obj);
    if (ldac->ops->dec_config != NULL) {
        (void)ldac->ops->dec_config(ldac->dec_buf, 0x82u, (void *)&k_fft_wrap_cb);
        const struct ldac_lib_info *ver =
            (const struct ldac_lib_info *)(uintptr_t)ldac->ops->dec_config(ldac->dec_buf, 0x91u, NULL);
        if (ver != NULL) {
            ldac->lib_type = (ver->version < 200u) ? 1u : 0u;
        }
    }
    return ldac;
}

static int ldac_decoder_run(void *_ldac)
{
    struct ldac_decoder *ldac = (struct ldac_decoder *)_ldac;
    if (ldac == NULL || ldac->ops == NULL || ldac->dec_buf == NULL) {
        return 0;
    }
    if (ldac->start == 0u) {
        if (ldac_get_chconfig_id(ldac) != 0) {
            return 0;
        }
        ldac_decoder_start(ldac);
    }
    if (ldac_decoder_fill_frame(ldac)) {
        return 0;
    }
    const u32 err = ldac->ops->run(ldac->dec_buf, 0u, ldac->stk_buf);
    if (err == (u32)MAD_ERROR_NODATA || err == (u32)MAD_ERROR_UNKNOWN_REQ_INDEX_CODEBOOK) {
        (void)ldac_decoder_fill_frame(ldac);
    }
    return 0;
}

static int ldac_decoder_ioctl(void *_ldac, int cmd, int arg)
{
    struct ldac_decoder *ldac = (struct ldac_decoder *)_ldac;
    if (ldac == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_SET_FMT: {
        const struct stream_fmt *fmt = (const struct stream_fmt *)(uintptr_t)arg;
        if (fmt != NULL) {
            if (fmt->coding_type == AUDIO_CODING_LDAC) {
                ldac->nchannels   = (u8)(fmt->channel_mode >> 4u);
                ldac->sample_rate = fmt->sample_rate;
                ldac->output_mode = fmt->channel_mode;
            } else {
                ldac->output_nch  = (u8)(fmt->channel_mode >> 4u);
                ldac->output_mode = fmt->channel_mode;
                ldac_decoder_set_output_channel(ldac, fmt->channel_mode);
            }
        }
        break;
    }
    case NODE_IOC_SET_FMT_EX: {
        const struct stream_fmt_ex *ex = (const struct stream_fmt_ex *)(uintptr_t)arg;
        if (ex != NULL) {
            ldac->chconfig_id = ex->chconfig_id;
        }
        break;
    }
    case NODE_IOC_SET_CHANNEL:
        if (ldac->start != 0u) {
            const u8 ch = remap_channel_mode((u8)arg, ldac->output_nch, (u8)AUDIO_CH_MIX);
            ldac_decoder_set_output_channel(ldac, ch);
        }
        break;
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        ldac->start       = 0u;
        ldac->output_mode = 0u;
        break;
    default:
        break;
    }
    return 0;
}

static void ldac_decoder_close(void *_ldac)
{
    struct ldac_decoder *ldac = (struct ldac_decoder *)_ldac;
    if (ldac == NULL) {
        return;
    }
    if (ldac->in_frame != NULL) {
        decoder_plug_free_frame(ldac->priv, ldac->in_frame);
        ldac->in_frame = NULL;
    }
    if (ldac->dec_buf != NULL) {
        free(ldac->dec_buf);
        ldac->dec_buf = NULL;
    }
    if (ldac->stk_buf != NULL) {
        free(ldac->stk_buf);
        ldac->stk_buf = NULL;
    }
    free(ldac);
}

REGISTER_DECODER_PLUG(ldac_dec_plug) = {
    .coding_type = AUDIO_CODING_LDAC,
    .init        = ldac_decoder_open,
    .run         = ldac_decoder_run,
    .ioctl       = ldac_decoder_ioctl,
    .release     = ldac_decoder_close,
};

/* -------------------------------------------------------------------------
 * 9. aac_dec.c.o replacement: aac_dec_plug (AUDIO_CODING_AAC 0x200)
 * ------------------------------------------------------------------------- */

struct aac_dec_container {
    u16 parse;
    u16 cpresent;
    void *config_info;
    int aac_cinfo_len;
};
_Static_assert(sizeof(struct aac_dec_container) == 12u,
               "aac_dec_container ABI must be 12 bytes");

struct aac_default_setting {
    u32 samplerate;
    u32 nchannels;
    u32 bitrate;
};
_Static_assert(sizeof(struct aac_default_setting) == 12u,
               "aac_default_setting ABI must be 12 bytes");

struct aac_decoder {
    struct decoder_hdl *priv;
    u8 start;
    u8 output_mode;
    u8 nchannels;
    u8 output_nch;
    u8 channel_fade;
    u8 output_remain;
    u8 frame_flag;
    s16 l_fade;
    s16 r_fade;
    u16 detect_packet_len;
    u16 frame_pcm_len;
    u16 frame_remain;
    u32 sample_rate;
    int dec_channels;
    void *dec_buf;
    u8 *detect_packet;
    audio_decoder_ops *ops;
    struct if_decoder_io io_ops;
    u32 audio_mux_element;
    struct stream_frame *frame;
    deccfg_inf dcf_obj;
    void *stk_buf;
    u32 stk_buf_size;
};
_Static_assert(sizeof(struct aac_decoder) == 100u,
               "aac_decoder ABI must be 100 bytes");

static int aac_decoder_check_buf(void *priv, u32 addr, void *buf);

static int aac_decoder_input(void *_aac, u32 addr, void *buf, int len, u8 type)
{
    struct aac_decoder *aac = (struct aac_decoder *)_aac;
    if (aac == NULL || aac->priv == NULL || buf == NULL || len <= 0) {
        return 0;
    }
    if (aac->priv->scene != (enum stream_scene)0) {
        return decoder_plug_read_data(aac->priv, addr, (u8 *)buf, (u16)len);
    }

    int rem = len;
    int copied = 0;
    while (rem > 0) {
        if (aac->frame == NULL) {
            aac->frame = decoder_plug_pull_frame(aac->priv);
            if (aac->frame == NULL) {
                if (type == 1u) {
                    aac->audio_mux_element = 0u;
                }
                return copied;
            }
            aac->frame_flag = 0u;
            if (AAC_DEC_MP4A_LATM_ANALYSIS == 0 && aac->frame->len > 1u) {
                aac->frame->offset = 1u;
            }
        }

        struct stream_frame *frame = aac->frame;
        if ((frame->flags & 4u) != 0u) {
            aac->frame_flag   = 5u;
            aac->frame_remain = aac->frame_pcm_len;
            decoder_plug_free_frame(aac->priv, frame);
            aac->frame = NULL;
            return 0;
        }

        aac->frame_pcm_len = 0u;
        const int avail = (frame->len > frame->offset)
                              ? (int)(frame->len - frame->offset)
                              : 0;
        const int chunk = (avail > rem) ? rem : avail;
        if (chunk > 0) {
            memcpy((u8 *)buf + copied, frame->data + frame->offset, (size_t)chunk);
            frame->offset = (u16)(frame->offset + (u16)chunk);
            copied += chunk;
            rem    -= chunk;
        }
        if (frame->offset >= frame->len) {
            decoder_plug_free_frame(aac->priv, frame);
            aac->frame = NULL;
        }
        if (type == 1u) {
            aac->audio_mux_element = 0xFFFFFFFFu;
            const int hdr_n = (chunk < 4) ? chunk : 4;
            if (hdr_n > 0) {
                memcpy(&aac->audio_mux_element, buf, (size_t)hdr_n);
            }
            return copied;
        }
    }
    return copied;
}

static int aac_decoder_check_buf(void *priv, u32 addr, void *buf)
{
    return aac_decoder_input(priv, addr, buf, 512, 0u);
}

static u32 aac_decoder_get_lslen(void *priv)
{
    (void)priv;
    return 0xFFFFFFFFu;
}

static int aac_decoder_output(void *_aac, void *data, int len)
{
    struct aac_decoder *aac = (struct aac_decoder *)_aac;
    const int ret = decoder_plug_output_data(aac->priv,
                                             (u8 *)data,
                                             (u16)len,
                                             aac->output_mode,
                                             NULL);
    aac->output_remain = (ret < len) ? 1u : 0u;
    if (ret > 0) {
        aac->frame_pcm_len = (u16)(aac->frame_pcm_len + (u16)ret);
    }
    return ret;
}

static bool aac_decoder_fill_frame(struct aac_decoder *aac)
{
    if (aac->frame_flag != 5u || aac->frame_remain == 0u) {
        return false;
    }
    u32 off = 0u;
    if (aac->ops != NULL && aac->ops->dec_config != NULL) {
        off = aac->ops->dec_config(aac->dec_buf, 131u, NULL);
    }
    if (off == 0u) {
        off = 12288u;
    }
    u8 *pcm = (u8 *)aac->dec_buf + off;
    memset(pcm, 0, aac->frame_remain);
    const int wlen = decoder_plug_output_data(aac->priv,
                                              pcm,
                                              aac->frame_remain,
                                              aac->output_mode,
                                              NULL);
    if (wlen > 0) {
        const u16 step = ((u32)wlen > (u32)aac->frame_remain) ? aac->frame_remain : (u16)wlen;
        aac->frame_remain = (u16)(aac->frame_remain - step);
    }
    return aac->frame_remain != 0u;
}

static void aac_step_channel_fade(struct aac_decoder *aac)
{
    switch (aac->channel_fade) {
    case 4u:
        aac->l_fade = (s16)(aac->l_fade + 300);
        aac->r_fade = (s16)(aac->r_fade - 300);
        if (aac->l_fade > 16384) { aac->l_fade = 16384; }
        if (aac->r_fade < 0)     { aac->r_fade = 0; }
        if (aac->l_fade >= 16384 && aac->r_fade <= 0) { aac->channel_fade = 0u; }
        break;
    case 2u:
        aac->l_fade = (s16)(aac->l_fade - 300);
        aac->r_fade = (s16)(aac->r_fade + 300);
        if (aac->l_fade < 0)     { aac->l_fade = 0; }
        if (aac->r_fade > 16384) { aac->r_fade = 16384; }
        if (aac->l_fade <= 0 && aac->r_fade >= 16384) { aac->channel_fade = 0u; }
        break;
    case 1u:
        aac->l_fade = (s16)(aac->l_fade + 300);
        aac->r_fade = (s16)(aac->r_fade - 300);
        if (aac->l_fade > 8192) { aac->l_fade = 8192; }
        if (aac->r_fade < 8192) { aac->r_fade = 8192; }
        if (aac->l_fade >= 8192 && aac->r_fade <= 8192) { aac->channel_fade = 0u; }
        break;
    case 3u:
        aac->l_fade = (s16)(aac->l_fade - 300);
        aac->r_fade = (s16)(aac->r_fade + 300);
        if (aac->l_fade < 8192) { aac->l_fade = 8192; }
        if (aac->r_fade > 8192) { aac->r_fade = 8192; }
        if (aac->l_fade <= 8192 && aac->r_fade >= 8192) { aac->channel_fade = 0u; }
        break;
    default:
        break;
    }
}

static void aac_decoder_set_output_channel(struct aac_decoder *aac, u8 output_channel)
{
    if (aac->ops == NULL || aac->ops->dec_config == NULL || aac->dec_buf == NULL) {
        return;
    }
    const u32 fifo_sz = (config_bt_aac_dec_fifo_precision == 24) ? 4096u : 2048u;
    const u32 fifo_off = aac->ops->dec_config(aac->dec_buf, 131u, NULL);
    u8 *l_fifo = (u8 *)aac->dec_buf + fifo_off;
    u8 *r_fifo = l_fifo + fifo_sz;

    if (aac->channel_fade != 0u) {
        aac_step_channel_fade(aac);
    } else if (aac->output_mode == output_channel && aac->start != 0u) {
        return;
    } else if (aac->output_mode == (u8)AUDIO_CH_MIX &&
               (output_channel == (u8)AUDIO_CH_L || output_channel == (u8)AUDIO_CH_R)) {
        aac->channel_fade = (output_channel == (u8)AUDIO_CH_L) ? 4u : 2u;
        aac->l_fade = 8192;
        aac->r_fade = 8192;
    } else if (aac->output_mode == (u8)AUDIO_CH_L && output_channel == (u8)AUDIO_CH_MIX) {
        aac->channel_fade = 3u;
        aac->l_fade = 16384;
        aac->r_fade = 0;
    } else if (aac->output_mode == (u8)AUDIO_CH_R && output_channel == (u8)AUDIO_CH_MIX) {
        if (fifo_off != 0u) {
            memcpy(l_fifo, r_fifo, fifo_sz);
        }
        aac->channel_fade = 1u;
        aac->l_fade = 0;
        aac->r_fade = 16384;
    }

    const u8 eff_ch = (aac->channel_fade == 0u) ? output_channel : (u8)AUDIO_CH_MIX;
    AUDIO_DEC_CH_OPUT_PARA param;
    memset(&param, 0, sizeof(param));
    switch (eff_ch) {
    case AUDIO_CH_LR:
    case AUDIO_CH_DUAL_L:
    case AUDIO_CH_DUAL_R:
    case AUDIO_CH_DUAL_LR:
        param.mode = (aac->output_nch == 1u) ? 1u : 0u;
        break;
    case AUDIO_CH_L:
        param.mode = 1u;
        break;
    case AUDIO_CH_R:
        if (fifo_off != 0u) {
            memcpy(r_fifo, l_fifo, fifo_sz);
        }
        param.mode = 2u;
        break;
    case 19u:
    case AUDIO_CH_MIX:
        if (aac->nchannels <= 1u) {
            param.mode = 1u;
        } else {
            param.mode = 3u;
            if (aac->channel_fade != 0u) {
                param.pL = aac->l_fade;
                param.pR = aac->r_fade;
            } else {
                param.pL = 8192;
                param.pR = 8192;
            }
        }
        break;
    default:
        break;
    }
    (void)aac->ops->dec_config(aac->dec_buf, SET_DEC_CH_MODE, &param);
    aac->output_mode = output_channel;
}

static void aac_decoder_start(struct aac_decoder *aac)
{
    struct aac_default_setting def = {
        .samplerate = aac->sample_rate,
        .nchannels  = aac->nchannels,
        .bitrate    = 256000u,
    };
    AUDIO_DECODE_PARA para = { .mode = 1u };
    (void)aac->ops->dec_config(aac->dec_buf, 1u, &def);
    (void)aac->ops->dec_config(aac->dec_buf, SET_DECODE_MODE, &para);
    aac->channel_fade = 0u;
    aac_decoder_set_output_channel(aac, aac->output_mode);
}

static void *aac_decoder_open(struct decoder_hdl *priv)
{
    struct aac_decoder *aac = (struct aac_decoder *)zalloc(sizeof(*aac));
    if (aac == NULL) {
        return NULL;
    }
    aac->priv         = priv;
    aac->dec_channels = 255;
    aac->ops          = get_aac_ops();
    if (aac->ops == NULL) {
        free(aac);
        return NULL;
    }

    aac->io_ops.priv           = aac;
    aac->io_ops.input          = aac_decoder_input;
    aac->io_ops.check_buf      = aac_decoder_check_buf;
    aac->io_ops.output         = aac_decoder_output;
    aac->io_ops.get_lslen      = aac_decoder_get_lslen;
    aac->io_ops.store_rev_data = NULL;
    aac->io_ops.input_fr       = NULL;

    const u8 s24 = (AAC_DEC_LIB_SUPPORT_24BIT_OUTPUT != 0 &&
                    priv != NULL &&
                    priv->data_wide.oport_data_wide != 0u)
                       ? 1u
                       : 0u;
    aac->dcf_obj.bitwidth = (s24 != 0u) ? 24u : 16u;
    if (priv != NULL) {
        priv->decoder_out_bit_wide = s24;
    }
    aac->dcf_obj.channels = (u32)CONFIG_DEC_SUPPORT_CHANNELS;
    aac->dcf_obj.sr       = (u32)CONFIG_DEC_SUPPORT_SAMPLERATE;

    const u32 dc_sz = aac->ops->need_dcbuf_size(&aac->dcf_obj);
    aac->dec_buf = media_malloc(AUD_MODULE_AAC, dc_sz);
    if (aac->dec_buf == NULL) {
        free(aac);
        return NULL;
    }

    aac->stk_buf_size = aac->ops->need_skbuf_size(&aac->dcf_obj);
    if (AAC_DEC_STKBUF_RELEASE_ENABLE == 0 && aac->stk_buf_size != 0u) {
        aac->stk_buf = media_malloc(AUD_MODULE_AAC_TMP, aac->stk_buf_size);
        if (aac->stk_buf == NULL) {
            media_free(aac->dec_buf);
            free(aac);
            return NULL;
        }
    }

    (void)aac->ops->open(aac->dec_buf, aac->stk_buf, &aac->io_ops, NULL, &aac->dcf_obj);

    if (AAC_DEC_MP4A_LATM_ANALYSIS != 0 && aac->ops->dec_config != NULL) {
        struct aac_dec_container container = { 0 };
        if (priv == NULL || (((u8)priv->scene & 0x20u) == 0u)) {
            container.parse    = 1u;
            container.cpresent = 1u;
        }
        (void)aac->ops->dec_config(aac->dec_buf, 160u, &container);
    }
    if (aac->ops->dec_config != NULL) {
        (void)aac->ops->dec_config(aac->dec_buf, 130u, (void *)&k_fft_wrap_cb);
    }
    return aac;
}

static int aac_decoder_run(void *_aac)
{
    struct aac_decoder *aac = (struct aac_decoder *)_aac;
    if (aac == NULL || aac->ops == NULL || aac->dec_buf == NULL) {
        return 0;
    }
    if (aac->start == 0u) {
        aac->start = 1u;
        aac_decoder_start(aac);
    }
    if (aac_decoder_fill_frame(aac)) {
        return 0;
    }
    if (aac->channel_fade != 0u) {
        aac_decoder_set_output_channel(aac, aac->output_mode);
    }
    if (AAC_DEC_STKBUF_RELEASE_ENABLE != 0 &&
        aac->stk_buf == NULL &&
        aac->stk_buf_size != 0u) {
        aac->stk_buf = media_malloc(AUD_MODULE_AAC_TMP, aac->stk_buf_size);
        if (aac->stk_buf == NULL) {
            return 0;
        }
    }

    const u32 err = aac->ops->run(aac->dec_buf, 0u, aac->stk_buf);

    if (AAC_DEC_STKBUF_RELEASE_ENABLE != 0 &&
        aac->output_remain == 0u &&
        aac->stk_buf != NULL) {
        media_free(aac->stk_buf);
        aac->stk_buf = NULL;
    }

    if (err == 0u) {
        return 0;
    }
    if (err == (u32)MAD_ERROR_NODATA) {
        if (aac->priv != NULL && aac->priv->scene != (enum stream_scene)0) {
            return (int)MAD_ERROR_NODATA;
        }
        (void)aac_decoder_fill_frame(aac);
        if (aac->audio_mux_element == 0xFC47u || aac->audio_mux_element == 0x10120020u) {
            (void)aac->ops->dec_config(aac->dec_buf, 163u, (void *)(uintptr_t)1u);
        }
        return 0;
    }
    return (aac->priv != NULL && aac->priv->scene != (enum stream_scene)0) ? (int)err : 0;
}

static int aac_decoder_ioctl(void *_aac, int cmd, int arg)
{
    struct aac_decoder *aac = (struct aac_decoder *)_aac;
    if (aac == NULL) {
        return 0;
    }
    switch ((u32)cmd) {
    case NODE_IOC_SET_FMT: {
        const struct stream_fmt *fmt = (const struct stream_fmt *)(uintptr_t)arg;
        if (fmt != NULL) {
            if (fmt->coding_type == AUDIO_CODING_AAC) {
                aac->nchannels   = (u8)(fmt->channel_mode >> 4u);
                aac->sample_rate = fmt->sample_rate;
                aac->output_mode = fmt->channel_mode;
            } else {
                aac->output_nch  = (u8)(fmt->channel_mode >> 4u);
                aac->output_mode = fmt->channel_mode;
                aac_decoder_set_output_channel(aac, fmt->channel_mode);
            }
        }
        break;
    }
    case NODE_IOC_SET_CHANNEL:
        if (aac->start != 0u) {
            const u8 ch = remap_channel_mode((u8)arg, aac->output_nch, (u8)AUDIO_CH_MIX);
            aac_decoder_set_output_channel(aac, ch);
        }
        break;
    case NODE_IOC_STOP:
    case NODE_IOC_SUSPEND:
        aac->start       = 0u;
        aac->output_mode = 0u;
        break;
    default:
        break;
    }
    return 0;
}

static void aac_decoder_close(void *_aac)
{
    struct aac_decoder *aac = (struct aac_decoder *)_aac;
    if (aac == NULL) {
        return;
    }
    if (aac->frame != NULL) {
        decoder_plug_free_frame(aac->priv, aac->frame);
        aac->frame = NULL;
    }
    if (aac->dec_buf != NULL) {
        media_free(aac->dec_buf);
        aac->dec_buf = NULL;
    }
    if (aac->stk_buf != NULL) {
        media_free(aac->stk_buf);
        aac->stk_buf = NULL;
    }
    free(aac);
}

REGISTER_DECODER_PLUG(aac_dec_plug) = {
    .coding_type = AUDIO_CODING_AAC,
    .init        = aac_decoder_open,
    .run         = aac_decoder_run,
    .ioctl       = aac_decoder_ioctl,
    .release     = aac_decoder_close,
};
