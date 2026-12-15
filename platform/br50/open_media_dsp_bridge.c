/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_media_dsp_bridge.c
 *
 * Wave 7B-1: Clean-room C11 BR50 ABI replacements for 6 closed media.a members:
 *   1. audio_splicing.c.o   (pcm_dual_to_single*, pcm_single_to_dual*)
 *   2. pcm_analysis.c.o     (pcm_silence_check, pcm_noise_check)
 *   3. convert_data.c.o     (sample-format conversions, open/close/run/offset, data_satuation_run)
 *   4. convert_data_node.c.o (convert_node_adapter 0x1AA6, convert_data_round_node_adapter 0x7DE5)
 *   5. audio_limiter.c.o    (audio_limiter_{open,run,close,update_parm}, limiter_printf)
 *   6. limiter_node.c.o     (limiter_node_adapter 0x4E5B, online-adjust target)
 */

#include "phon/dsp/pcm_utils.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "media/audio_splicing.h"
#include "media/media_config.h"
#include "media/media_memory.h"
#include "media/framework/include/jlstream.h"
#include "media/effects/effects_adj.h"
#include "media/effects/convert_data.h"
#include "media/effects/audio_limiter.h"

/* -------------------------------------------------------------------------
 * SDK ABI Layout Verification
 * ------------------------------------------------------------------------- */

_Static_assert(sizeof(struct convert_data_param) == 4u,
               "convert_data_param ABI must be 4 bytes");
_Static_assert(sizeof(struct convert_data_out) == 8u,
               "convert_data_out ABI must be 8 bytes");
_Static_assert(sizeof(struct convert_data) == 12u,
               "convert_data ABI must be 12 bytes");
_Static_assert(sizeof(struct limiter_param_tool) == 56u,
               "limiter_param_tool ABI must be 56 bytes");
_Static_assert(sizeof(struct limiter_param_tool_set) == 60u,
               "limiter_param_tool_set ABI must be 60 bytes");
_Static_assert(sizeof(struct audio_limiter_param) == 12u,
               "audio_limiter_param ABI must be 12 bytes");
_Static_assert(sizeof(struct audio_limiter) == 24u,
               "audio_limiter ABI must be 24 bytes");
_Static_assert(sizeof(struct limiter_param) == 72u,
               "limiter_param ABI must be 72 bytes");

struct convert_data_node_hdl {
    struct stream_frame *frame;
    struct node_port_data_wide data_wide;
    int err;
};
_Static_assert(sizeof(struct convert_data_node_hdl) == 12u,
               "convert_data_node_hdl ABI must be 12 bytes");

struct limiter_node_hdl {
    struct audio_limiter *limiter;
    struct stream_frame *frame;
    struct limiter_param_tool_set limiter_parm;
    struct node_port_data_wide data_wide;
    int err;
    u8 is_bypass;
    void *fade_src_data;
};
_Static_assert(sizeof(struct limiter_node_hdl) == 84u,
               "limiter_node_hdl ABI must be 84 bytes");

/* -------------------------------------------------------------------------
 * 1. audio_splicing.c.o replacements
 * ------------------------------------------------------------------------- */

void pcm_dual_to_single(void *out, void *in, u16 len)
{
    if (out == NULL || in == NULL) {
        return;
    }
    phon_pcm_dual_to_single_i16((int16_t *)out, (const int16_t *)in, (size_t)len >> 2u);
}

void pcm_single_to_dual(void *out, void *in, u16 len)
{
    if (out == NULL || in == NULL) {
        return;
    }
    phon_pcm_single_to_dual_i16((int16_t *)out, (const int16_t *)in, (size_t)len >> 1u);
}

void pcm_dual_to_single_32bit(void *out, void *in, u16 len)
{
    if (config_ch_adapter_32bit_enable == 0 || out == NULL || in == NULL) {
        return;
    }
    phon_pcm_dual_to_single_i32((int32_t *)out, (const int32_t *)in, (size_t)len >> 3u);
}

void pcm_single_to_dual_32bit(void *out, void *in, u16 len)
{
    if (out == NULL || in == NULL) {
        return;
    }
    phon_pcm_single_to_dual_i32((int32_t *)out, (const int32_t *)in, (size_t)len >> 2u);
}

/* -------------------------------------------------------------------------
 * 2. pcm_analysis.c.o replacements
 * ------------------------------------------------------------------------- */

int pcm_silence_check(const void *ptr, u32 len, u8 bit_width);
int pcm_noise_check(const void *ptr, u32 len, u8 bit_width, int noise_thr);

int pcm_silence_check(const void *ptr, u32 len, u8 bit_width)
{
    return phon_pcm_silence_check(ptr, (size_t)len, bit_width == 1u) ? 1 : 0;
}

int pcm_noise_check(const void *ptr, u32 len, u8 bit_width, int noise_thr)
{
    return phon_pcm_noise_check(ptr, (size_t)len, bit_width == 1u, (int32_t)noise_thr) ? 1 : 0;
}

/* -------------------------------------------------------------------------
 * 3. convert_data.c.o replacements
 * ------------------------------------------------------------------------- */

void audio_convert_data_16bit_to_32bit_round(s16 *indata, s32 *outdata, int npoint)
{
    if (config_media_24bit_enable == 0 || indata == NULL || outdata == NULL || npoint <= 0) {
        return;
    }
    phon_pcm_i16_to_i32_q23(indata, outdata, (size_t)npoint);
}

void audio_convert_data_32bit_to_16bit_round(s32 *in, s16 *out, u32 npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    phon_pcm_i32_q23_to_i16_round(in, out, (size_t)npoint);
}

void audio_convert_data_16bit_to_32bit(s16 *indata, s32 *outdata, int npoint)
{
    if (indata == NULL || outdata == NULL || npoint <= 0) {
        return;
    }
    phon_pcm_i16_to_i32_signext(indata, outdata, (size_t)npoint);
}

void audio_convert_data_32bit_to_16bit(s32 *in, s16 *out, u32 npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    phon_pcm_i32_to_i16_sat(in, out, (size_t)npoint);
}

void audio_convert_data_3byte24bit_to_16bit(int *in, short *out, unsigned int total_point)
{
    if (in == NULL || out == NULL || total_point == 0u) {
        return;
    }
    phon_pcm_24p_to_i16((const uint8_t *)in, (int16_t *)out, (size_t)total_point);
}

void audio_convert_data_3byte24bit_to_4byte24bit(int *in, int *out, unsigned int total_point)
{
    if (in == NULL || out == NULL || total_point == 0u) {
        return;
    }
    phon_pcm_24p_to_i32((const uint8_t *)in, (int32_t *)out, (size_t)total_point);
}

void audio_convert_data_32bit_to_32bit_round(s32 *in, s32 *out, u32 npoint)
{
    if (in == NULL || out == NULL || npoint == 0u) {
        return;
    }
    for (u32 i = 0u; i < npoint; ++i) {
        const int32_t shifted = (int32_t)((uint32_t)in[i] << 8u);
        out[i] = shifted;
    }
    phon_pcm_saturate_q23(out, (size_t)npoint);
}

void data_satuation_run(void *data, int len, u16 bit_wide)
{
    if (data == NULL || len <= 0) {
        return;
    }
    if (bit_wide != 0u && config_media_24bit_enable != 0) {
        phon_pcm_saturate_q23((int32_t *)data, (size_t)((u32)len >> 2u));
    }
}

struct convert_data *audio_convert_data_open(struct convert_data_param *param)
{
    if (param == NULL) {
        return NULL;
    }
    struct convert_data *hdl = (struct convert_data *)zalloc(sizeof(struct convert_data));
    if (hdl == NULL) {
        return NULL;
    }
    hdl->parm = *param;
    return hdl;
}

void audio_convert_data_close(struct convert_data *hdl)
{
    if (hdl == NULL) {
        return;
    }
    if (hdl->out.buf != NULL) {
        free(hdl->out.buf);
        hdl->out.buf = NULL;
    }
    free(hdl);
}

struct convert_data_out *audio_convert_data_run(struct convert_data *hdl, void *in, u16 inlen)
{
    if (hdl == NULL || in == NULL) {
        return NULL;
    }
    const u8 in_w  = hdl->parm.in_bit_width;
    const u8 out_w = hdl->parm.out_bit_width;
    u32 out_len = 0u;

    if (in_w == 0u && out_w != 0u) {
        out_len = (u32)inlen << 1u;
    } else if (in_w != 0u && out_w == 0u) {
        out_len = (u32)inlen >> 1u;
    } else {
        if (out_w != 0u && hdl->parm.qval == AUDIO_QVAL_16BIT) {
            audio_convert_data_32bit_to_32bit_round((s32 *)in, (s32 *)in, (u32)inlen >> 2u);
        }
        return NULL;
    }

    if (out_len != (u32)hdl->out.len && hdl->out.buf != NULL) {
        free(hdl->out.buf);
        hdl->out.buf = NULL;
    }
    if (hdl->out.buf == NULL) {
        hdl->out.len = (u16)out_len;
        hdl->out.buf = (s16 *)malloc(out_len & 0xFFFFu);
        if (hdl->out.buf == NULL) {
            hdl->out.len = 0u;
            return NULL;
        }
    }
    hdl->out.offset = 0u;

    if (in_w == 0u && out_w != 0u) {
        audio_convert_data_16bit_to_32bit_round((s16 *)in, (s32 *)hdl->out.buf, (int)((u32)inlen >> 1u));
    } else {
        audio_convert_data_32bit_to_16bit((s32 *)in, (s16 *)hdl->out.buf, (u32)inlen >> 2u);
    }
    return &hdl->out;
}

u32 audio_convert_data_offset(struct convert_data *hdl, u32 offset)
{
    if (hdl == NULL) {
        return offset;
    }
    const u8 in_w  = hdl->parm.in_bit_width;
    const u8 out_w = hdl->parm.out_bit_width;
    if (in_w == 0u && out_w != 0u) {
        return offset >> 1u;
    }
    if (in_w != 0u && out_w == 0u) {
        return offset << 1u;
    }
    return offset;
}

/* -------------------------------------------------------------------------
 * 4. convert_data_node.c.o replacements
 * ------------------------------------------------------------------------- */

int bitwidth_convert_version_1_0_0(void);
int convert_version_1_0_0(void);

int bitwidth_convert_version_1_0_0(void)
{
    return 0x100;
}

int convert_version_1_0_0(void)
{
    return 0x100;
}

static int convert_data_adapter_bind(struct stream_node *node, u16 uuid)
{
    (void)node;
    (void)uuid;
    return 0;
}

static void convert_data_adapter_release(struct stream_node *node)
{
    if (node == NULL) {
        return;
    }
    struct convert_data_node_hdl *hdl = (struct convert_data_node_hdl *)node->private_data;
    if (hdl->frame != NULL) {
        jlstream_free_frame(hdl->frame);
        hdl->frame = NULL;
    }
}

static int convert_data_adapter_ioctl(struct stream_iport *iport, int cmd, int arg)
{
    (void)arg;
    struct stream_node *node = iport->node;
    struct convert_data_node_hdl *hdl = (struct convert_data_node_hdl *)node->private_data;

    if (cmd == NODE_IOC_START) {
        if (node->iport != NULL && node->iport->prev != NULL) {
            hdl->data_wide.iport_data_wide = node->iport->prev->fmt.bit_wide;
        }
        if (node->oport != NULL) {
            hdl->data_wide.oport_data_wide = node->oport->fmt.bit_wide;
        }
    } else if (cmd == NODE_IOC_STOP || cmd == NODE_IOC_SUSPEND) {
        if (hdl->frame != NULL) {
            jlstream_free_frame(hdl->frame);
            hdl->frame = NULL;
        }
    }
    return 0;
}

static void convert_data_handle_frame(struct stream_iport *iport, struct stream_note *note)
{
    struct stream_node *node = iport->node;
    struct convert_data_node_hdl *hdl = (struct convert_data_node_hdl *)node->private_data;

    if (hdl->frame == NULL) {
        hdl->frame = jlstream_pull_frame(iport, note);
        if (hdl->frame == NULL) {
            return;
        }
    }
    if (node->oport == NULL) {
        jlstream_free_frame(hdl->frame);
        hdl->frame = NULL;
        return;
    }

    const u8 in_w  = hdl->data_wide.iport_data_wide;
    const u8 out_w = hdl->data_wide.oport_data_wide;
    u16 out_len = 0u;

    if (in_w == 0u && out_w != 0u) {
        out_len = (u16)(hdl->frame->len << 1u);
    } else if (in_w != 0u && out_w == 0u) {
        out_len = (u16)(hdl->frame->len >> 1u);
    } else {
        jlstream_push_frame(node->oport, hdl->frame);
        hdl->frame = NULL;
        return;
    }

    struct stream_frame *out_frame = jlstream_get_frame(node->oport, out_len);
    if (out_frame == NULL) {
        return;
    }

    if (out_len != 0u) {
        if (node->uuid == NODE_UUID_CONVERT) {
            if (out_w == 0u) {
                audio_convert_data_32bit_to_16bit((s32 *)hdl->frame->data,
                                                  (s16 *)out_frame->data,
                                                  (u32)hdl->frame->len >> 2u);
            } else {
                audio_convert_data_16bit_to_32bit((s16 *)hdl->frame->data,
                                                  (s32 *)out_frame->data,
                                                  (int)(hdl->frame->len >> 1u));
            }
        } else if (config_media_24bit_enable != 0) {
            if (out_w == 0u) {
                audio_convert_data_32bit_to_16bit_round((s32 *)hdl->frame->data,
                                                        (s16 *)out_frame->data,
                                                        (u32)hdl->frame->len >> 2u);
            } else {
                audio_convert_data_16bit_to_32bit_round((s16 *)hdl->frame->data,
                                                        (s32 *)out_frame->data,
                                                        (int)(hdl->frame->len >> 1u));
            }
        }
    }

    out_frame->len       = out_len;
    out_frame->timestamp = hdl->frame->timestamp;
    out_frame->flags     = hdl->frame->flags;
    jlstream_push_frame(node->oport, out_frame);

    if (hdl->frame != NULL) {
        jlstream_free_frame(hdl->frame);
        hdl->frame = NULL;
    }
}

REGISTER_STREAM_NODE_ADAPTER(convert_node_adapter) = {
    .hdl_size           = sizeof(struct convert_data_node_hdl),
    .uuid               = NODE_UUID_CONVERT,
    .ability_channel_in = 7u,
    .ability_channel_out = 7u,
    .ability_bit_wide   = 1u,
    .bind               = convert_data_adapter_bind,
    .ioctl              = convert_data_adapter_ioctl,
    .release            = convert_data_adapter_release,
    .handle_frame       = convert_data_handle_frame,
};

REGISTER_STREAM_NODE_ADAPTER(convert_data_round_node_adapter) = {
    .hdl_size           = sizeof(struct convert_data_node_hdl),
    .uuid               = NODE_UUID_BIT_WIDTH_CONVERT,
    .ability_channel_in = 7u,
    .ability_channel_out = 7u,
    .ability_bit_wide   = 1u,
    .bind               = convert_data_adapter_bind,
    .ioctl              = convert_data_adapter_ioctl,
    .release            = convert_data_adapter_release,
    .handle_frame       = convert_data_handle_frame,
};

/* -------------------------------------------------------------------------
 * 5. audio_limiter.c.o replacements
 * ------------------------------------------------------------------------- */

void limiter_printf(struct limiter_param_tool_set *limiter)
{
    (void)limiter;
}

static void limiter_uninit_api(struct audio_limiter *hdl)
{
    if (hdl != NULL && hdl->work_buf != NULL) {
        media_free(hdl->work_buf);
        hdl->work_buf = NULL;
    }
}

static int limiter_init_api(struct audio_limiter *hdl,
                            const struct limiter_param_tool_set *parm,
                            u8 init)
{
    struct limiter_param lparm;
    memset(&lparm, 0, sizeof(lparm));

    lparm.channel      = (int)hdl->param.channel;
    lparm.sample_rate  = (int)hdl->param.sample_rate;
    lparm.attack_time  = parm->parm.attack_time;
    lparm.release_time = parm->parm.release_time;
    lparm.threshold    = parm->parm.threshold;
    lparm.hold_time    = parm->parm.hold_time;
    lparm.detect_time  = parm->parm.detect_time;
    lparm.input_gain   = parm->parm.input_gain;
    lparm.output_gain  = parm->parm.output_gain;

    if ((limiter_run_mode & (EFx_PRECISION_PRO | EFx_PRECISION_NOR)) ==
        (EFx_PRECISION_PRO | EFx_PRECISION_NOR)) {
        lparm.precision = parm->parm.precision;
    } else if ((limiter_run_mode & EFx_PRECISION_PRO) != 0) {
        lparm.precision = 1;
    } else {
        lparm.precision = (parm->parm.precision == 1) ? 2 : parm->parm.precision;
    }

    memcpy(lparm.resever, parm->parm.resever, sizeof(lparm.resever));
    lparm.pcm_info.IndataBit  = hdl->param.in_bit_width;
    lparm.pcm_info.OutdataBit = hdl->param.out_bit_width;
    lparm.pcm_info.IndataInc  = hdl->param.channel;
    lparm.pcm_info.OutdataInc = hdl->param.channel;
    lparm.pcm_info.Qval       = hdl->param.Qval;

    if (init != 0u) {
        const int buf_size = get_limiter_buf(&lparm);
        hdl->work_buf = media_malloc(AUD_MODULE_LIMITER, (size_t)buf_size);
        if (hdl->work_buf == NULL) {
            return 0;
        }
        if (limiter_init(hdl->work_buf, &lparm) != 0) {
            media_free(hdl->work_buf);
            hdl->work_buf = NULL;
            return -3;
        }
        return 0;
    }

    (void)limiter_update(hdl->work_buf, &lparm);
    return 0;
}

static int limiter_updata_internal(struct audio_limiter *hdl)
{
    struct limiter_param_tool_set *src = hdl->param.limiter;

    if (hdl->work_buf != NULL &&
        hdl->limiter_inside->parm.detect_time == src->parm.detect_time) {
        *hdl->limiter_inside = *src;
        if (hdl->limiter_inside->is_bypass == 0) {
            return limiter_init_api(hdl, hdl->limiter_inside, 0u);
        }
        limiter_uninit_api(hdl);
        return 0;
    }

    *hdl->limiter_inside = *src;
    limiter_uninit_api(hdl);
    if (hdl->limiter_inside->is_bypass == 0) {
        return limiter_init_api(hdl, hdl->limiter_inside, 1u);
    }
    return 0;
}

struct audio_limiter *audio_limiter_open(struct audio_limiter_param *param)
{
    if (param == NULL || param->limiter == NULL) {
        return NULL;
    }
    struct audio_limiter *hdl = (struct audio_limiter *)zalloc(sizeof(struct audio_limiter));
    if (hdl == NULL) {
        return NULL;
    }
    hdl->limiter_inside =
        (struct limiter_param_tool_set *)zalloc(sizeof(struct limiter_param_tool_set));
    if (hdl->limiter_inside == NULL) {
        free(hdl);
        return NULL;
    }
    hdl->param = *param;
    (void)limiter_updata_internal(hdl);
    return hdl;
}

void audio_limiter_update_parm(struct audio_limiter *hdl, struct limiter_param_tool_set *parm)
{
    if (hdl == NULL || hdl->param.limiter == NULL) {
        return;
    }
    if (parm != NULL) {
        *hdl->param.limiter = *parm;
    }
    hdl->updata = 1u;
}

int audio_limiter_close(struct audio_limiter *hdl)
{
    if (hdl == NULL) {
        return -1;
    }
    if (hdl->limiter_inside != NULL) {
        free(hdl->limiter_inside);
        hdl->limiter_inside = NULL;
    }
    limiter_uninit_api(hdl);
    free(hdl);
    return 0;
}

int audio_limiter_run(struct audio_limiter *hdl, s16 *indata, s16 *outdata, u32 len)
{
    if (hdl == NULL) {
        return -2;
    }
    if (len == 0u || indata == NULL || outdata == NULL) {
        return 0;
    }
    int ret = 0;
    if (hdl->updata != 0u) {
        hdl->updata = 0u;
        ret = limiter_updata_internal(hdl);
    }
    if (hdl->work_buf != NULL) {
        const u32 shift = (hdl->param.in_bit_width != 0u) ? 2u : 1u;
        const u32 ch    = (hdl->param.channel != 0u) ? (u32)hdl->param.channel : 1u;
        const u32 per_ch_points = (len >> shift) / ch;
        (void)limiter_run(hdl->work_buf, indata, outdata, (int)per_ch_points);
    }
    return ret;
}

/* -------------------------------------------------------------------------
 * 6. limiter_node.c.o replacements
 * ------------------------------------------------------------------------- */

REGISTER_ONLINE_ADJUST_TARGET(limiter) = {
    .uuid = NODE_UUID_LIMITER,
};

static int limiter_adapter_bind(struct stream_node *node, u16 uuid)
{
    (void)node;
    (void)uuid;
    return 0;
}

static void limiter_free_fade_buf(struct limiter_node_hdl *hdl);

static void limiter_adapter_release(struct stream_node *node)
{
    if (node == NULL) {
        return;
    }
    struct limiter_node_hdl *hdl = (struct limiter_node_hdl *)node->private_data;
    if (hdl->limiter != NULL) {
        (void)audio_limiter_close(hdl->limiter);
        hdl->limiter = NULL;
    }
    if (hdl->frame != NULL) {
        jlstream_free_frame(hdl->frame);
        hdl->frame = NULL;
    }
    limiter_free_fade_buf(hdl);
}

static void limiter_fill_open_param(struct audio_limiter_param *out,
                                    struct stream_node *node,
                                    struct limiter_node_hdl *hdl)
{
    out->limiter       = &hdl->limiter_parm;
    out->sample_rate   = node->oport->fmt.sample_rate;
    out->channel       = (u8)(node->oport->fmt.channel_mode >> 4u);
    out->in_bit_width  = hdl->data_wide.iport_data_wide;
    out->out_bit_width = hdl->data_wide.oport_data_wide;
    out->Qval          = node->oport->fmt.Qval;
}

static void limiter_free_fade_buf(struct limiter_node_hdl *hdl)
{
    if (hdl->fade_src_data != NULL) {
        free(hdl->fade_src_data);
        hdl->fade_src_data = NULL;
    }
}

static int limiter_adapter_ioctl(struct stream_iport *iport, int cmd, int arg)
{
    struct stream_node *node = iport->node;
    struct limiter_node_hdl *hdl = (struct limiter_node_hdl *)node->private_data;

    if (cmd == NODE_IOC_START) {
        char name[16];
        if (jlstream_read_node_data_new(node->uuid, node->subid, &hdl->limiter_parm, name) == 0) {
            return 0;
        }
        if (config_audio_cfg_online_enable != 0) {
            (void)jlstream_read_effects_online_param(node->uuid, name,
                                                     &hdl->limiter_parm,
                                                     (u16)sizeof(hdl->limiter_parm));
        }
        if (node->iport != NULL && node->iport->prev != NULL) {
            hdl->data_wide.iport_data_wide = node->iport->prev->fmt.bit_wide;
        }
        if (node->oport != NULL) {
            hdl->data_wide.oport_data_wide = node->oport->fmt.bit_wide;
        }
        hdl->is_bypass = (u8)hdl->limiter_parm.is_bypass;
        if (hdl->is_bypass == 0u && node->oport != NULL) {
            struct audio_limiter_param param;
            limiter_fill_open_param(&param, node, hdl);
            hdl->limiter = audio_limiter_open(&param);
            if (hdl->limiter == NULL) {
                hdl->err = -2;
            }
        }
        return 0;
    }

    if (cmd == NODE_IOC_STOP || cmd == NODE_IOC_SUSPEND) {
        if (hdl->limiter != NULL) {
            (void)audio_limiter_close(hdl->limiter);
            hdl->limiter = NULL;
        }
        if (hdl->frame != NULL) {
            jlstream_free_frame(hdl->frame);
            hdl->frame = NULL;
        }
        limiter_free_fade_buf(hdl);
        return 0;
    }

    if (cmd == NODE_IOC_SET_PARAM) {
        struct limiter_param_tool_set *parm = (struct limiter_param_tool_set *)(uintptr_t)arg;
        if (parm == NULL) {
            return 0;
        }
        const u32 raw_bypass = (u32)parm->is_bypass;
        const u32 bypass_bit = raw_bypass & 0x0Fu;
        parm->is_bypass = (int)bypass_bit;

        if (config_audio_limiter_xfade_enable != 0) {
            const bool xfade = (raw_bypass & 0xFF0u) != 0u;
            if (bypass_bit == 0u) {
                hdl->is_bypass = xfade ? 2u : 0u;
            } else {
                hdl->is_bypass = xfade ? 3u : 1u;
            }
        } else {
            hdl->is_bypass = (u8)bypass_bit;
        }

        if (bypass_bit == 0u && hdl->limiter != NULL) {
            audio_limiter_update_parm(hdl->limiter, parm);
        } else {
            hdl->limiter_parm = *parm;
        }
        return 1;
    }

    return 0;
}

static void limiter_run_xfade(struct limiter_node_hdl *hdl, void *wet_buf, u16 wet_len, bool is_32bit)
{
    if (config_audio_limiter_xfade_enable == 0) {
        return;
    }
    if (hdl->is_bypass == 3u) {
        if (hdl->fade_src_data != NULL) {
            if (is_32bit) {
                jlstream_cross_fade_32bit((s32 *)hdl->fade_src_data, (s32 *)wet_buf,
                                          (s32 *)wet_buf, (int)wet_len, 2);
            } else {
                jlstream_cross_fade((s16 *)hdl->fade_src_data, (s16 *)wet_buf,
                                    (s16 *)wet_buf, (int)wet_len, 2);
            }
        }
        hdl->is_bypass = 1u;
    } else if (hdl->is_bypass == 2u) {
        hdl->is_bypass = 0u;
        if (hdl->fade_src_data != NULL) {
            if (is_32bit) {
                jlstream_cross_fade_32bit((s32 *)wet_buf, (s32 *)hdl->fade_src_data,
                                          (s32 *)wet_buf, (int)wet_len, 2);
            } else {
                jlstream_cross_fade((s16 *)wet_buf, (s16 *)hdl->fade_src_data,
                                    (s16 *)wet_buf, (int)wet_len, 2);
            }
        }
    }
    limiter_free_fade_buf(hdl);
}

static void limiter_handle_frame(struct stream_iport *iport, struct stream_note *note)
{
    struct stream_node *node = iport->node;
    struct limiter_node_hdl *hdl = (struct limiter_node_hdl *)node->private_data;

    if (hdl->frame == NULL) {
        hdl->frame = jlstream_pull_frame(iport, note);
        if (hdl->frame == NULL) {
            return;
        }
    }

    const u8 in_w  = hdl->data_wide.iport_data_wide;
    const u8 out_w = hdl->data_wide.oport_data_wide;

    if (config_audio_limiter_xfade_enable != 0 && (hdl->is_bypass == 2u || hdl->is_bypass == 3u)) {
        if (hdl->fade_src_data == NULL) {
            const u32 alloc_sz = (in_w == 0u && out_w != 0u)
                                     ? ((u32)hdl->frame->len << 1u)
                                     : (u32)hdl->frame->len;
            hdl->fade_src_data = malloc(alloc_sz);
        }
        if (hdl->fade_src_data != NULL) {
            memcpy(hdl->fade_src_data, hdl->frame->data, hdl->frame->len);
        }
    }

    if (hdl->is_bypass == 1u) {
        if (hdl->limiter != NULL) {
            (void)audio_limiter_close(hdl->limiter);
            hdl->limiter = NULL;
        }
    } else if (hdl->limiter == NULL && node->oport != NULL) {
        struct audio_limiter_param param;
        limiter_fill_open_param(&param, node, hdl);
        hdl->limiter = audio_limiter_open(&param);
    }

    if ((in_w == 0u && out_w == 0u) || (in_w != 0u && out_w != 0u)) {
        if (hdl->limiter != NULL) {
            hdl->err = audio_limiter_run(hdl->limiter,
                                         (s16 *)hdl->frame->data,
                                         (s16 *)hdl->frame->data,
                                         hdl->frame->len);
        }
        limiter_run_xfade(hdl, hdl->frame->data, hdl->frame->len, in_w != 0u);
        jlstream_push_frame(node->oport, hdl->frame);
        hdl->frame = NULL;
        return;
    }

    const u16 out_len = (in_w == 0u && out_w != 0u)
                            ? (u16)(hdl->frame->len << 1u)
                            : (u16)(hdl->frame->len >> 1u);
    struct stream_frame *out_frame = jlstream_get_frame(node->oport, out_len);
    if (out_frame == NULL) {
        limiter_free_fade_buf(hdl);
        return;
    }
    out_frame->len = out_len;

    if (hdl->limiter != NULL) {
        hdl->err = audio_limiter_run(hdl->limiter,
                                     (s16 *)hdl->frame->data,
                                     (s16 *)out_frame->data,
                                     hdl->frame->len);
        if (config_audio_limiter_xfade_enable != 0 && (hdl->is_bypass == 2u || hdl->is_bypass == 3u)) {
            if (hdl->fade_src_data != NULL) {
                if (in_w == 0u && out_w != 0u) {
                    audio_convert_data_16bit_to_32bit((s16 *)hdl->fade_src_data,
                                                      (s32 *)hdl->fade_src_data,
                                                      (int)(hdl->frame->len >> 1u));
                } else {
                    audio_convert_data_32bit_to_16bit_round((s32 *)hdl->fade_src_data,
                                                            (s16 *)hdl->fade_src_data,
                                                            (u32)hdl->frame->len >> 2u);
                }
            }
            limiter_run_xfade(hdl, out_frame->data, out_frame->len, out_w != 0u);
        } else {
            limiter_free_fade_buf(hdl);
        }
    } else {
        const u8 qval = node->oport->fmt.Qval;
        if (in_w == 0u && out_w != 0u) {
            if (qval == AUDIO_QVAL_24BIT) {
                audio_convert_data_16bit_to_32bit_round((s16 *)hdl->frame->data,
                                                        (s32 *)out_frame->data,
                                                        (int)(hdl->frame->len >> 1u));
            } else {
                audio_convert_data_16bit_to_32bit((s16 *)hdl->frame->data,
                                                  (s32 *)out_frame->data,
                                                  (int)(hdl->frame->len >> 1u));
            }
        } else {
            if (qval == AUDIO_QVAL_24BIT) {
                if (config_media_24bit_enable != 0) {
                    audio_convert_data_32bit_to_16bit_round((s32 *)hdl->frame->data,
                                                            (s16 *)out_frame->data,
                                                            (u32)hdl->frame->len >> 2u);
                }
            } else {
                audio_convert_data_32bit_to_16bit((s32 *)hdl->frame->data,
                                                  (s16 *)out_frame->data,
                                                  (u32)hdl->frame->len >> 2u);
            }
        }
        limiter_free_fade_buf(hdl);
    }

    jlstream_push_frame(node->oport, out_frame);
    jlstream_free_frame(hdl->frame);
    hdl->frame = NULL;
}

REGISTER_STREAM_NODE_ADAPTER(limiter_node_adapter) = {
    .hdl_size         = sizeof(struct limiter_node_hdl),
    .uuid             = NODE_UUID_LIMITER,
    .ability_bit_wide = 1u,
    .bind             = limiter_adapter_bind,
    .ioctl            = limiter_adapter_ioctl,
    .release          = limiter_adapter_release,
    .handle_frame     = limiter_handle_frame,
};
