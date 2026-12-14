/*
 * platform/br50/open_limiter_plc_bridge.c
 *
 * R2 Open C11 ABI drop-in replacements for closed SDK archives:
 *   - lib_limiter.a        (get_limiter_buf, limiter_init, limiter_update, limiter_run, lib_limiter_version_1_0_0)
 *   - lib_advaudio_plc.a   (get_lfaudioPLC_api -> need_buf, open, run)
 *   - lib_esco_audio_plc.a (PLC_query, PLC_init, PLC_run, PLC_exit — also supersedes aec.a(PLC.c.o))
 *
 * All DSP math executes in pure freestanding C11 inside phon_dsp (phon_limiter_t / phon_plc_t).
 */

#include "phon/dsp/limiter_plc.h"

#include <stdint.h>
#include <string.h>

#include "effects/limiter_api.h"
#include "tech_lib/LFaudio_plc_api.h"
#include "PLC.h"

/* =========================================================================
 * 1. Open 32-bit/Q23 Brickwall Lookahead Limiter (replaces lib_limiter.a)
 * ========================================================================= */

typedef struct {
    phon_limiter_t lim;
    uint8_t       channels;
    uint8_t       in_bit_width;
    uint8_t       out_bit_width;
    uint8_t       qval;
} phon_sdk_limiter_ctx_t;

static void fill_limiter_cfg(phon_limiter_cfg_t *cfg, const struct limiter_param *p)
{
    phon_limiter_default_cfg(cfg);
    cfg->enabled = true;
    /* SDK hold_time: 400 = soft_limiter, 1000 = hard_limiter */
    cfg->soft_clip = (p->hold_time < 700);

    float thr_db = (float)p->threshold * 0.001f;
    if (thr_db < -60.0f) { thr_db = -60.0f; }
    if (thr_db > 0.0f)   { thr_db = 0.0f; }
    cfg->ceiling_db = thr_db;

    float rel_ms = (float)p->release_time;
    if (rel_ms < 1.0f)    { rel_ms = 50.0f; }
    if (rel_ms > 1500.0f) { rel_ms = 1500.0f; }
    cfg->release_ms = rel_ms;

    float in_db = (float)p->input_gain * 0.001f;
    if (in_db < -50.0f) { in_db = -50.0f; }
    if (in_db > 20.0f)  { in_db = 20.0f; }
    cfg->input_gain_db = in_db;

    float out_db = (float)p->output_gain * 0.001f;
    if (out_db < -50.0f) { out_db = -50.0f; }
    if (out_db > 20.0f)  { out_db = 20.0f; }
    cfg->output_gain_db = out_db;

    /* Lookahead: use 16 samples (~0.33 ms @ 48 kHz) by default; honor detect_time if small */
    uint32_t la = 16u;
    if (p->detect_time > 0 && p->sample_rate >= 8000) {
        /* detect_time is in 0.01 ms units */
        uint32_t det_samples = (uint32_t)(((uint64_t)p->sample_rate * (uint64_t)p->detect_time) / 100000u);
        if (det_samples > PHON_LIM_MAX_LOOKAHEAD) { det_samples = PHON_LIM_MAX_LOOKAHEAD; }
        la = det_samples;
    }
    cfg->lookahead_samples = (uint8_t)la;
}

int lib_limiter_version_1_0_0(void)
{
    return 0;
}

int get_limiter_buf(struct limiter_param *param)
{
    (void)param;
    return (int)sizeof(phon_sdk_limiter_ctx_t);
}

int limiter_init(void *work_buf, struct limiter_param *param)
{
    if (work_buf == NULL || param == NULL) {
        return -1;
    }
    phon_sdk_limiter_ctx_t *ctx = (phon_sdk_limiter_ctx_t *)work_buf;
    memset(ctx, 0, sizeof(*ctx));

    uint32_t sr = (param->sample_rate >= 8000 && param->sample_rate <= 192000)
                      ? (uint32_t)param->sample_rate
                      : 48000u;
    ctx->channels      = (param->channel == 1) ? 1u : 2u;
    ctx->in_bit_width  = param->pcm_info.IndataBit;
    ctx->out_bit_width = param->pcm_info.OutdataBit;
    ctx->qval          = (param->pcm_info.Qval >= 15 && param->pcm_info.Qval <= 23)
                             ? (uint8_t)param->pcm_info.Qval
                             : (ctx->in_bit_width ? 23u : 15u);

    phon_limiter_cfg_t cfg;
    fill_limiter_cfg(&cfg, param);
    return phon_limiter_init(&ctx->lim, sr, &cfg);
}

int limiter_update(void *work_buf, struct limiter_param *param)
{
    if (work_buf == NULL || param == NULL) {
        return -1;
    }
    phon_sdk_limiter_ctx_t *ctx = (phon_sdk_limiter_ctx_t *)work_buf;
    phon_limiter_cfg_t cfg;
    fill_limiter_cfg(&cfg, param);
    return phon_limiter_set_cfg(&ctx->lim, &cfg);
}

int limiter_run(void *work_buf, void *indata, void *outdata, int per_channel_npoint)
{
    if (work_buf == NULL || indata == NULL || outdata == NULL || per_channel_npoint <= 0) {
        return 0;
    }
    phon_sdk_limiter_ctx_t *ctx = (phon_sdk_limiter_ctx_t *)work_buf;
    const uint32_t frames = (uint32_t)per_channel_npoint;

    return phon_limiter_process_mixed(&ctx->lim,
                                     indata,
                                     outdata,
                                     frames,
                                     ctx->channels,
                                     ctx->in_bit_width == DATA_INT_32BIT,
                                     ctx->out_bit_width == DATA_INT_32BIT,
                                     ctx->qval);
}

/* =========================================================================
 * 2. Open Music / LC3 / A2DP PLC (replaces lib_advaudio_plc.a)
 * ========================================================================= */

typedef struct {
    phon_plc_t plc;
    uint8_t   channels;
    uint8_t   bit_wide;
    uint8_t   qval;
} phon_sdk_lfaudio_plc_ctx_t;

static unsigned int open_lfaudio_plc_need_buf(LFaudio_plc_parm *p)
{
    (void)p;
    return (unsigned int)sizeof(phon_sdk_lfaudio_plc_ctx_t);
}

static int open_lfaudio_plc_open(unsigned int *ptr, LFaudio_plc_parm *p)
{
    if (ptr == NULL || p == NULL) {
        return -1;
    }
    phon_sdk_lfaudio_plc_ctx_t *ctx = (phon_sdk_lfaudio_plc_ctx_t *)ptr;
    memset(ctx, 0, sizeof(*ctx));

    uint32_t sr = (p->sr >= 8000 && p->sr <= 96000) ? (uint32_t)p->sr : 48000u;
    uint8_t ch  = (p->nch == 1) ? 1u : 2u;

    phon_plc_cfg_t cfg;
    phon_plc_default_cfg(&cfg, ch);
    if (p->lf_audio_plc_duration_ms >= 10 && p->lf_audio_plc_duration_ms <= 250) {
        cfg.decay_ms = (float)p->lf_audio_plc_duration_ms;
    }
    if (p->laudio_plc_freeze_ms >= 20 && p->laudio_plc_freeze_ms <= 500) {
        cfg.max_conceal_ms = (uint16_t)p->laudio_plc_freeze_ms;
    }

    /* Note: SDK plc_node.c:music_plc_open() leaves plc_params.dataTypeobj.Qval
     * uninitialized on the stack; derive Qval deterministically from IndataBit. */
    ctx->channels = ch;
    ctx->bit_wide = p->dataTypeobj.IndataBit;
    ctx->qval     = (ctx->bit_wide == DATA_INT_32BIT) ? 23u : 15u;

    return phon_plc_init(&ctx->plc, sr, &cfg);
}

static int open_lfaudio_plc_run(unsigned int *ptr, void *inbuf, void *obuf, short len, short err_flag)
{
    if (ptr == NULL || inbuf == NULL || obuf == NULL || len <= 0) {
        return 0;
    }
    phon_sdk_lfaudio_plc_ctx_t *ctx = (phon_sdk_lfaudio_plc_ctx_t *)ptr;
    /* plc_node.c passes len = total_bytes >> (bit_wide ? 2 : 1) = frames * channels */
    const uint32_t frames = (uint32_t)len / (uint32_t)ctx->channels;
    if (frames == 0u) {
        return 0;
    }

    if (ctx->bit_wide == DATA_INT_32BIT) {
        if (err_flag != 0) {
            return phon_plc_conceal_frame_q23(&ctx->plc, (int32_t *)obuf, frames, ctx->qval);
        }
        return phon_plc_good_frame_q23(&ctx->plc, (const int32_t *)inbuf, (int32_t *)obuf,
                                      frames, ctx->qval);
    }
    if (err_flag != 0) {
        return phon_plc_conceal_frame_i16(&ctx->plc, (int16_t *)obuf, frames);
    }
    return phon_plc_good_frame_i16_io(&ctx->plc, (const int16_t *)inbuf, (int16_t *)obuf, frames);
}

static LFaudio_PLC_API g_open_lfaudio_plc_api = {
    .need_buf = open_lfaudio_plc_need_buf,
    .open     = open_lfaudio_plc_open,
    .run      = open_lfaudio_plc_run,
};

LFaudio_PLC_API *get_lfaudioPLC_api(void)
{
    return &g_open_lfaudio_plc_api;
}

/* =========================================================================
 * 3. Open eSCO / HFP PLC (replaces lib_esco_audio_plc.a + aec.a(PLC.c.o))
 * ========================================================================= */

typedef struct {
    phon_plc_t plc;
    uint8_t   bit_wide;
    uint8_t   qval;
} phon_sdk_esco_plc_ctx_t;

static phon_sdk_esco_plc_ctx_t *g_esco_plc_ctx = NULL;

u32 PLC_query(struct esco_plc_parm *parm, void *dataTypeobj)
{
    (void)parm;
    (void)dataTypeobj;
    return (u32)sizeof(phon_sdk_esco_plc_ctx_t);
}

s8 PLC_init(void *pbuf, struct esco_plc_parm *parm, void *dataTypeobj)
{
    if (pbuf == NULL || parm == NULL) {
        return -1;
    }
    phon_sdk_esco_plc_ctx_t *ctx = (phon_sdk_esco_plc_ctx_t *)pbuf;
    memset(ctx, 0, sizeof(*ctx));

    uint32_t sr = (parm->sr >= 8000 && parm->sr <= 96000) ? (uint32_t)parm->sr : 16000u;
    phon_plc_cfg_t cfg;
    phon_plc_default_cfg(&cfg, 1u);

    const af_DataType *dt = (const af_DataType *)dataTypeobj;
    ctx->bit_wide = (dt != NULL) ? dt->IndataBit : DATA_INT_16BIT;
    ctx->qval     = (dt != NULL && dt->Qval >= 15 && dt->Qval <= 23)
                        ? (uint8_t)dt->Qval
                        : (ctx->bit_wide ? 23u : 15u);

    if (phon_plc_init(&ctx->plc, sr, &cfg) != 0) {
        return -1;
    }
    g_esco_plc_ctx = ctx;
    return 0;
}

void PLC_exit(void)
{
    g_esco_plc_ctx = NULL;
}

void PLC_run(s16 *inbuf, s16 *outbuf, u16 point, u8 repair_flag)
{
    phon_sdk_esco_plc_ctx_t *ctx = g_esco_plc_ctx;
    if (ctx == NULL || inbuf == NULL || outbuf == NULL || point == 0u) {
        return;
    }
    /* repair_flag: 0 = good, 1 = lost/conceal, 2 = wideband mSBC post-loss good frame */
    const bool is_loss = (repair_flag == 1u);
    if (ctx->bit_wide == DATA_INT_32BIT) {
        if (is_loss) {
            (void)phon_plc_conceal_frame_q23(&ctx->plc, (int32_t *)outbuf, (uint32_t)point, ctx->qval);
        } else {
            (void)phon_plc_good_frame_q23(&ctx->plc, (const int32_t *)inbuf, (int32_t *)outbuf,
                                         (uint32_t)point, ctx->qval);
        }
        return;
    }
    if (is_loss) {
        (void)phon_plc_conceal_frame_i16(&ctx->plc, (int16_t *)outbuf, (uint32_t)point);
    } else {
        (void)phon_plc_good_frame_i16_io(&ctx->plc, (const int16_t *)inbuf, (int16_t *)outbuf,
                                        (uint32_t)point);
    }
}
