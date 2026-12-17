/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_media_utils_bridge.c
 *
 * Wave 9A: Clean-room C11 BR50 ABI replacements for 10 zero-MMIO closed media.a members
 * (plus dropping unused tone_file.c.o via phon_used_list.c = 11 members total):
 *   1. media_memory.c.o        (media_malloc, media_free, media_mem_unfree_dump)
 *   2. media_analysis.c.o      (peak_calc, peak_calc_32bit, rms_calc, rms_calc_32bit)
 *   3. jlstream_fade.c.o       (jlstream_fade_*, jlstream_cross_fade*, jlstream_frames_cross_fade_*)
 *   4. audio_fade.c.o          (audio_fade_*, audio_xfade_run)
 *   5. src_math_func.c.o       ([CS]_udiv64_u32_{ceil,round*}, [CS]_udiv32_round*)
 *   6. audio_event_manager.c.o (audio_event_notify)
 *   7. dummy_hook.c.o          (9 no-op stream hooks + media_rom_init)
 *   8. jlstream_report.c.o     (node report stubs when config_jlstream_node_report_enable=0)
 *   9. jldemuxer.c.o           (jldemuxer_file_coding_type_filter, tone fmt, mp3 hdr)
 *  10. reference_time.c.o      (audio_reference_clock_* + le_audio_* clock helpers)
 */

#include "phon/dsp/pcm_utils.h"
#include "phon/dsp/bt_timestamp.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "generic/list.h"
#include "system/malloc.h"
#include "os/os_api.h"
#include "asm/cpu.h"
#include "crc.h"
#include "system/boot.h"
#include "fs/resfile.h"
#include "clock_manager.h"
#include "media/anc.h"
#include "media/audio_def.h"
#include "media/audio_event_manager.h"
#include "media/audio_time.h"
#include "media/bt_audio_timestamp.h"
#include "media/media_analysis.h"
#include "media/media_config.h"
#include "media/media_memory.h"
#include "media/reference_time.h"
#include "media/effects/audio_fade.h"
#include "media/framework/include/jldemuxer.h"
#include "media/framework/include/jlstream.h"
#include "media/framework/include/jlstream_report.h"

/* -------------------------------------------------------------------------
 * SDK ABI Layout Verification
 * ------------------------------------------------------------------------- */

_Static_assert(sizeof(struct jlstream_fade) == 10u,
               "jlstream_fade ABI must be 10 bytes");
_Static_assert(sizeof(struct jlsream_crossfade) == 32u,
               "jlsream_crossfade ABI must be 32 bytes");
_Static_assert(sizeof(fade_hdl) == 52u,
               "audio_fade fade_hdl ABI must be 52 bytes");

/* -------------------------------------------------------------------------
 * 1. media_memory.c.o replacements
 * ------------------------------------------------------------------------- */

void *media_malloc(enum audio_module module, size_t size)
{
    (void)module;
    return zalloc(size);
}

void media_free(void *pv)
{
    free(pv);
}

void media_mem_unfree_dump(void)
{
}

/* -------------------------------------------------------------------------
 * 2. media_analysis.c.o replacements
 * ------------------------------------------------------------------------- */

int peak_calc(short *mono_pcm, int npoint)
{
    if (mono_pcm == NULL || npoint <= 0) {
        return 0;
    }
    return (int)phon_pcm_peak_i16(mono_pcm, (size_t)npoint);
}

int peak_calc_32bit(int *mono_pcm, int npoint)
{
    if (mono_pcm == NULL || npoint <= 0) {
        return 0;
    }
    return (int)phon_pcm_peak_i32(mono_pcm, (size_t)npoint);
}

float rms_calc(const short *mono_pcm, int npoint)
{
    if (mono_pcm == NULL || npoint <= 0) {
        return 0.0f;
    }
    return phon_pcm_mean_square_i16(mono_pcm, (size_t)npoint);
}

float rms_calc_32bit(const int *mono_pcm, int npoint)
{
    if (mono_pcm == NULL || npoint <= 0) {
        return 0.0f;
    }
    return phon_pcm_mean_square_i32(mono_pcm, (size_t)npoint);
}

/* -------------------------------------------------------------------------
 * 3. jlstream_fade.c.o replacements
 * ------------------------------------------------------------------------- */

int jlstream_fade_in(int value, s16 step, s16 *data, int len, u8 channel)
{
    if (data == NULL || len <= 0) {
        return value;
    }
    return (int)phon_pcm_fade_in_i16((int32_t)value, step, data, (size_t)len, channel);
}

int jlstream_fade_out(int value, s16 step, s16 *data, int len, u8 channel)
{
    if (data == NULL || len <= 0) {
        return value;
    }
    return (int)phon_pcm_fade_out_i16((int32_t)value, step, data, (size_t)len, channel);
}

int jlstream_fade_in_32bit(int value, s16 step, s32 *data, int len, u8 channel)
{
    if (data == NULL || len <= 0) {
        return value;
    }
    return (int)phon_pcm_fade_in_i32((int32_t)value, step, data, (size_t)len, channel);
}

int jlstream_fade_out_32bit(int value, s16 step, s32 *data, int len, u8 channel)
{
    if (data == NULL || len <= 0) {
        return value;
    }
    return (int)phon_pcm_fade_out_i32((int32_t)value, step, data, (size_t)len, channel);
}

void jlstream_fade_init(struct jlstream_fade *fade, int dir, u32 sample_rate,
                        u8 channel, u16 msec)
{
    if (fade == NULL) {
        return;
    }
    fade->channel = channel;
    if (msec == 0u) {
        fade->in = 0u;
        fade->out = 0u;
        fade->fade_in_silence_check = 0u;
        fade->step = 0;
        fade->value = (dir != 0) ? (s16)FADE_GAIN_MAX : 0;
        return;
    }
    if (dir != 0) {
        fade->in = 1u;
        fade->out = 0u;
        fade->fade_in_silence_check = 1u;
        fade->value = 0;
    } else {
        fade->in = 0u;
        fade->out = 1u;
        fade->fade_in_silence_check = 0u;
        fade->value = (s16)FADE_GAIN_MAX;
    }
    const u32 frames = (u32)(((uint64_t)msec * (uint64_t)sample_rate) / 1000u);
    u32 st = (frames > 0u) ? ((FADE_GAIN_MAX / frames) + 1u) : FADE_GAIN_MAX;
    if (st > FADE_GAIN_MAX) {
        st = FADE_GAIN_MAX;
    }
    fade->step = (s16)st;
}

enum stream_fade_result jlstream_fade_data(struct jlstream_fade *fade, u8 *data, int len)
{
    if (fade == NULL || data == NULL || len <= 0) {
        return STREAM_FADE_END;
    }
    if (fade->in != 0u) {
        if (fade->fade_in_silence_check != 0u) {
            if (!phon_pcm_silence_check(data, (size_t)len, fade->bit_wide != 0u)) {
                return STREAM_FADE_IN;
            }
            fade->fade_in_silence_check = 0u;
        }
        int next_val;
        if (fade->bit_wide != 0u) {
            next_val = jlstream_fade_in_32bit(fade->value, fade->step, (s32 *)data, len, fade->channel);
        } else {
            next_val = jlstream_fade_in(fade->value, fade->step, (s16 *)data, len, fade->channel);
        }
        fade->value = (s16)next_val;
        if (fade->value >= FADE_GAIN_MAX) {
            fade->in = 0u;
            return STREAM_FADE_IN_END;
        }
        return STREAM_FADE_IN;
    }
    if (fade->out != 0u) {
        int next_val;
        if (fade->bit_wide != 0u) {
            next_val = jlstream_fade_out_32bit(fade->value, fade->step, (s32 *)data, len, fade->channel);
        } else {
            next_val = jlstream_fade_out(fade->value, fade->step, (s16 *)data, len, fade->channel);
        }
        fade->value = (s16)next_val;
        if (fade->value <= 0) {
            fade->out = 0u;
            return STREAM_FADE_OUT_END;
        }
        return STREAM_FADE_OUT;
    }
    return STREAM_FADE_END;
}

void jlstream_cross_fade(s16 *fadein_addr, s16 *fadeout_addr, s16 *output_addr, int len, int ch)
{
    if (len <= 0 || ch <= 0) {
        return;
    }
    phon_pcm_crossfade_i16(fadein_addr, fadeout_addr, output_addr, (size_t)len, (u8)ch);
}

void jlstream_cross_fade_32bit(s32 *fadein_addr, s32 *fadeout_addr, s32 *output_addr, int len, int ch)
{
    if (len <= 0 || ch <= 0) {
        return;
    }
    phon_pcm_crossfade_i32(fadein_addr, fadeout_addr, output_addr, (size_t)len, (u8)ch);
}

void jlstream_frames_cross_fade_init(struct jlsream_crossfade *crossfade)
{
    if (crossfade == NULL) {
        return;
    }
    crossfade->fade[0].bit_wide = crossfade->bit_width;
    crossfade->fade[1].bit_wide = crossfade->bit_width;
    jlstream_fade_init(&crossfade->fade[0], 0, crossfade->sample_rate, crossfade->channel, crossfade->msec);
    jlstream_fade_init(&crossfade->fade[1], 1, crossfade->sample_rate, crossfade->channel, crossfade->msec);
    crossfade->fade[1].fade_in_silence_check = 0u;
    crossfade->enable = 1u;
}

u8 jlstream_frames_cross_fade_run(struct jlsream_crossfade *crossfade,
                                  void *fadein_addr, void *fadeout_addr,
                                  void *output_addr, int len)
{
    if (crossfade == NULL || fadein_addr == NULL || fadeout_addr == NULL ||
        output_addr == NULL || len <= 0) {
        return (u8)STREAM_FADE_END;
    }
    if (crossfade->enable == 0u) {
        return (u8)STREAM_FADE_END;
    }
    const enum stream_fade_result r_out = jlstream_fade_data(&crossfade->fade[0], (u8 *)fadeout_addr, len);
    const enum stream_fade_result r_in  = jlstream_fade_data(&crossfade->fade[1], (u8 *)fadein_addr, len);
    if (crossfade->bit_width != 0u) {
        const size_t n = (size_t)len >> 2u;
        const s32 *a = (const s32 *)fadein_addr;
        const s32 *b = (const s32 *)fadeout_addr;
        s32 *dst = (s32 *)output_addr;
        for (size_t i = 0u; i < n; ++i) {
            const int64_t s = (int64_t)a[i] + (int64_t)b[i];
            dst[i] = (s > PHON_PCM_Q23_MAX_VAL) ? PHON_PCM_Q23_MAX_VAL
                   : (s < PHON_PCM_Q23_MIN_VAL) ? PHON_PCM_Q23_MIN_VAL
                                                : (s32)s;
        }
    } else {
        const size_t n = (size_t)len >> 1u;
        const s16 *a = (const s16 *)fadein_addr;
        const s16 *b = (const s16 *)fadeout_addr;
        s16 *dst = (s16 *)output_addr;
        for (size_t i = 0u; i < n; ++i) {
            const int32_t s = (int32_t)a[i] + (int32_t)b[i];
            dst[i] = (s > INT16_MAX) ? INT16_MAX
                   : (s < INT16_MIN) ? INT16_MIN
                                     : (s16)s;
        }
    }
    if ((r_out == STREAM_FADE_OUT_END || r_out == STREAM_FADE_END) &&
        (r_in == STREAM_FADE_IN_END || r_in == STREAM_FADE_END)) {
        crossfade->enable = 0u;
        return (u8)STREAM_FADE_END;
    }
    return (u8)STREAM_FADE_IN;
}

/* -------------------------------------------------------------------------
 * 4. audio_fade.c.o replacements
 * ------------------------------------------------------------------------- */

float audio_fade_in(void *data, float step, float value, int channel,
                    int per_channel_npoint, u8 bit_width)
{
    return phon_pcm_fade_in_f32(data, step, value, channel, per_channel_npoint, bit_width != 0u);
}

float audio_fade_out(void *data, float step, float value, int channel,
                     int per_channel_npoint, u8 bit_width)
{
    return phon_pcm_fade_out_f32(data, step, value, channel, per_channel_npoint, bit_width != 0u);
}

void audio_xfade_run(struct audio_xfade *xfade, void *fin, void *fout, void *out, u32 len)
{
    if (xfade == NULL || len == 0u) {
        return;
    }
    phon_pcm_xfade_f32(&xfade->fin_value, &xfade->fout_value, xfade->step,
                       fin, fout, out, (size_t)len, xfade->ch_num, xfade->bit_width != 0u);
}

static void fade_recompute_params(fade_hdl *hdl)
{
    const struct fade_update_parm *p = &hdl->fade_parm.parm;
    const u32 sr = hdl->fade_parm.samplerate;
    const u32 ch = (hdl->fade_parm.channel_num > 0u) ? hdl->fade_parm.channel_num : 1u;
    const u32 sb = (hdl->fade_parm.bit_width != 0u) ? 4u : 2u;

    hdl->dump_len = (p->dump_time > 0)
        ? (u32)(((uint64_t)(u32)p->dump_time * sr / 1000u) * ch * sb)
        : 0u;

    const u32 fade_frames = (p->fade_time > 0)
        ? (u32)((uint64_t)(u32)p->fade_time * sr / 1000u)
        : 0u;
    hdl->step = (fade_frames > 0u) ? (1.0f / (float)fade_frames) : 1.0f;
    hdl->value = (p->type == 0) ? 0.0f : 1.0f;
    hdl->status = 0u;
}

fade_hdl *audio_fade_open(struct fade_open_parm *param)
{
    if (param == NULL) {
        return NULL;
    }
    fade_hdl *hdl = (fade_hdl *)media_malloc(AUD_MODULE_DEFAULT, sizeof(*hdl));
    if (hdl == NULL) {
        return NULL;
    }
    hdl->fade_parm = *param;
    fade_recompute_params(hdl);
    return hdl;
}

void audio_fade_close(fade_hdl *hdl)
{
    if (hdl != NULL) {
        media_free(hdl);
    }
}

void audio_fade_update_parm(fade_hdl *hdl, struct fade_update_parm *parm)
{
    if (hdl == NULL || parm == NULL) {
        return;
    }
    hdl->fade_parm.parm = *parm;
    fade_recompute_params(hdl);
}

void audio_fade_update_parm_with_callback(fade_hdl *hdl, struct fade_update_parm_with_callback *parm)
{
    if (hdl == NULL || parm == NULL) {
        return;
    }
    hdl->priv = parm->priv;
    hdl->callback = parm->callback;
    hdl->fade_parm.parm = parm->parm;
    fade_recompute_params(hdl);
}

void audio_fade_bypass(fade_hdl *hdl, u8 bypass)
{
    if (hdl != NULL) {
        hdl->status = bypass ? 2u : 0u;
    }
}

int audio_fade_run(fade_hdl *hdl, s16 *indata, s16 *outdata, int len)
{
    if (hdl == NULL || indata == NULL || outdata == NULL || len <= 0) {
        return len;
    }
    if (indata != outdata) {
        memcpy(outdata, indata, (size_t)len);
    }
    if (hdl->status == 2u) {
        return len;
    }
    if (hdl->dump_len > 0u) {
        const u32 zero_n = ((u32)len < hdl->dump_len) ? (u32)len : hdl->dump_len;
        memset(outdata, 0, zero_n);
        hdl->dump_len -= zero_n;
        if (zero_n == (u32)len) {
            return len;
        }
    }
    const int ch = (hdl->fade_parm.channel_num > 0u) ? (int)hdl->fade_parm.channel_num : 1;
    const int sb = (hdl->fade_parm.bit_width != 0u) ? 4 : 2;
    const int npoint = len / (ch * sb);
    if (npoint <= 0) {
        return len;
    }
    if (hdl->fade_parm.parm.type == 0) {
        if (hdl->value < 1.0f) {
            if (hdl->fade_parm.parm.slience_check != 0 &&
                !phon_pcm_silence_check(outdata, (size_t)len, hdl->fade_parm.bit_width != 0u)) {
                return len;
            }
            hdl->fade_parm.parm.slience_check = 0;
            hdl->value = audio_fade_in(outdata, hdl->step, hdl->value, ch, npoint, hdl->fade_parm.bit_width);
            if (hdl->value >= 1.0f && hdl->status == 0u) {
                hdl->status = 1u;
                if (hdl->callback != NULL) {
                    (void)hdl->callback(hdl->priv, AUDIO_FADE_IN_FINISH);
                }
            }
        }
    } else {
        if (hdl->value > 0.0f) {
            hdl->value = audio_fade_out(outdata, hdl->step, hdl->value, ch, npoint, hdl->fade_parm.bit_width);
            if (hdl->value <= 0.0f && hdl->status == 0u) {
                hdl->status = 1u;
                if (hdl->callback != NULL) {
                    (void)hdl->callback(hdl->priv, AUDIO_FADE_OUT_FINISH);
                }
            }
        } else {
            memset(outdata, 0, (size_t)len);
        }
    }
    return len;
}

/* -------------------------------------------------------------------------
 * 5. src_math_func.c.o replacements
 * ------------------------------------------------------------------------- */

u64 C_udiv64_u32_ceil(u64 n, u32 d);
u64 C_udiv64_u32_round(u64 n, u32 d);
u32 C_udiv32_round(u32 n, u32 d);
u64 S_udiv64_u32_ceil(u64 n, u32 d);
u64 S_udiv64_u32_round(u64 n, u32 d);
u64 S_udiv64_u32_round_lite(u64 n, u32 d);
u32 S_udiv32_round(u32 n, u32 d);
u32 S_udiv32_round_lite(u32 n, u32 d);

u64 C_udiv64_u32_ceil(u64 n, u32 d)        { return phon_udiv64_u32_ceil(n, d); }
u64 C_udiv64_u32_round(u64 n, u32 d)       { return phon_udiv64_u32_round(n, d); }
u32 C_udiv32_round(u32 n, u32 d)           { return phon_udiv32_round(n, d); }
u64 S_udiv64_u32_ceil(u64 n, u32 d)        { return phon_udiv64_u32_ceil(n, d); }
u64 S_udiv64_u32_round(u64 n, u32 d)       { return phon_udiv64_u32_round(n, d); }
u64 S_udiv64_u32_round_lite(u64 n, u32 d)  { return phon_udiv64_u32_round(n, d); }
u32 S_udiv32_round(u32 n, u32 d)           { return phon_udiv32_round(n, d); }
u32 S_udiv32_round_lite(u32 n, u32 d)      { return phon_udiv32_round(n, d); }

/* -------------------------------------------------------------------------
 * 6. audio_event_manager.c.o replacement
 * ------------------------------------------------------------------------- */

int audio_event_notify(enum audio_lib_event event, void *priv, int arg)
{
    (void)event;
    (void)priv;
    (void)arg;
    return 0;
}

/* -------------------------------------------------------------------------
 * 7. dummy_hook.c.o replacements (9 no-op hooks + media_rom_init)
 * ------------------------------------------------------------------------- */

void *decoder_node_get_plug_hook(int a, int b);
void *encoder_node_get_plug_hook(int a, int b);
void *source_node_get_plug_hook(int a, int b);
void *get_node_adapter_hook(int a, int b);
int handle_frame_hook(void *a, void *b);
int jlstream_ioctl_hook(void *a, int b, int c);
int stream_state_machine_hook(void *a, int b);
int stream_run_hook(void *a);
void media_rom_init(void);

void *decoder_node_get_plug_hook(int a, int b) { (void)a; (void)b; return NULL; }
void *encoder_node_get_plug_hook(int a, int b) { (void)a; (void)b; return NULL; }
void *source_node_get_plug_hook(int a, int b)  { (void)a; (void)b; return NULL; }
void *get_node_adapter_hook(int a, int b)      { (void)a; (void)b; return NULL; }
int handle_frame_hook(void *a, void *b)        { (void)a; (void)b; return 0; }
int jlstream_ioctl_hook(void *a, int b, int c) { (void)a; (void)b; (void)c; return 0; }
int stream_state_machine_hook(void *a, int b)  { (void)a; (void)b; return 0; }
int stream_run_hook(void *a)                   { (void)a; return 0; }
void media_rom_init(void)                      {}

/* -------------------------------------------------------------------------
 * 8. jlstream_report.c.o replacements (inactive when report_enable == 0)
 * ------------------------------------------------------------------------- */

const char *const node_report_desc = "";

struct node_report_hdl *__get_node_report_hdl(u16 uuid, u8 subid)
{
    (void)uuid; (void)subid;
    return NULL;
}

struct node_report_hdl *get_node_report_hdl(u16 uuid, u8 subid)
{
    (void)uuid; (void)subid;
    return NULL;
}

void put_node_report_hdl(struct node_report_hdl *hdl)
{
    (void)hdl;
}

const char *jlstream_get_node_report_description(void)
{
    return node_report_desc;
}

int jlstream_node_report_create(u16 uuid, u8 subid)
{
    (void)uuid; (void)subid;
    return 0;
}

void jlstream_node_report_free(u16 uuid, u8 subid)
{
    (void)uuid; (void)subid;
}

void __node_report_set_fmt(struct node_report_hdl *hdl, struct stream_fmt *fmt)
{
    (void)hdl; (void)fmt;
}

void jlstream_node_report_set_fmt(u16 uuid, u8 subid, struct stream_fmt *fmt)
{
    (void)uuid; (void)subid; (void)fmt;
}

void jlstream_node_report_set_run_time(struct node_report_hdl *hdl, u32 run_time);
void jlstream_node_report_set_run_time(struct node_report_hdl *hdl, u32 run_time)
{
    (void)hdl; (void)run_time;
}

int jlstream_node_report_read(u8 *report, int len, bool *is_end)
{
    (void)report; (void)len;
    if (is_end != NULL) {
        *is_end = true;
    }
    return 0;
}

/* -------------------------------------------------------------------------
 * 9. jldemuxer.c.o replacements
 * ------------------------------------------------------------------------- */

int jldemuxer_file_coding_type_filter(u8 *data, int len, int types[])
{
    if (data == NULL || types == NULL || len < 4) {
        return 0;
    }
    switch (phon_demux_probe_magic(data, (size_t)len)) {
    case PHON_DEMUX_FMT_FLAC:
        types[0] = AUDIO_CODING_FLAC;
        return 1;
    case PHON_DEMUX_FMT_WAV:
        types[0] = AUDIO_CODING_DTS;
        types[1] = AUDIO_CODING_WAV;
        types[2] = AUDIO_CODING_MP3;
        return 3;
    case PHON_DEMUX_FMT_WMA:
        types[0] = AUDIO_CODING_WMA;
        return 1;
    case PHON_DEMUX_FMT_M4A:
        types[0] = AUDIO_CODING_M4A;
        return 1;
    case PHON_DEMUX_FMT_APE:
        types[0] = AUDIO_CODING_APE;
        return 1;
    case PHON_DEMUX_FMT_DTS:
        types[0] = AUDIO_CODING_DTS;
        return 1;
    case PHON_DEMUX_FMT_AMR:
        types[0] = AUDIO_CODING_AMR;
        return 1;
    case PHON_DEMUX_FMT_OGG:
        types[0] = AUDIO_CODING_OGG;
        return 1;
    case PHON_DEMUX_FMT_UNKNOWN:
    default:
        return 0;
    }
}

int jldemuxer_get_tone_file_fmt(struct stream_file_info *info, struct stream_fmt *fmt)
{
    (void)info; (void)fmt;
    return -1;
}

int parse_mp3_frame_header(const u8 *buf, int len, u32 *sr, u8 *ch);
int parse_mp3_frame_header(const u8 *buf, int len, u32 *sr, u8 *ch)
{
    (void)buf; (void)len; (void)sr; (void)ch;
    return -1;
}

/* -------------------------------------------------------------------------
 * 10. reference_time.c.o replacements (zero-heap static pool)
 * ------------------------------------------------------------------------- */

#define PHON_REF_CLK_POOL_MAX  8u
#define PHON_REF_CLK_NET_LOCAL 2u

struct phon_ref_clk_node {
    bool             in_use;
    u8               id;
    u8               network;
    u8               addr[6];
    struct list_head entry;
};

static struct phon_ref_clk_node g_ref_clk_pool[PHON_REF_CLK_POOL_MAX];
static LIST_HEAD(g_ref_clk_head);
static u8 g_ref_clk_next_id = 1u;

static struct phon_ref_clk_node *ref_clk_alloc(void)
{
    for (size_t i = 0u; i < PHON_REF_CLK_POOL_MAX; ++i) {
        if (!g_ref_clk_pool[i].in_use) {
            memset(&g_ref_clk_pool[i], 0, sizeof(g_ref_clk_pool[i]));
            g_ref_clk_pool[i].in_use = true;
            return &g_ref_clk_pool[i];
        }
    }
    return NULL;
}

int audio_reference_clock_select(void *addr, u8 network)
{
    local_irq_disable();
    struct phon_ref_clk_node *node = ref_clk_alloc();
    if (node == NULL) {
        local_irq_enable();
        return -1;
    }
    node->network = network;
    if (addr != NULL) {
        memcpy(node->addr, addr, 6u);
    }
    const u8 id = g_ref_clk_next_id;
    g_ref_clk_next_id = (u8)(id + 1u);
    if (g_ref_clk_next_id == 0u) {
        g_ref_clk_next_id = 1u;
    }
    node->id = id;
    list_add(&node->entry, &g_ref_clk_head);
    local_irq_enable();

    if (network != PHON_REF_CLK_NET_LOCAL) {
        (void)bt_audio_reference_clock_select(node->addr, node->network);
    }
    return (int)id;
}

void audio_reference_clock_exit(u8 id)
{
    local_irq_disable();
    struct phon_ref_clk_node *pos, *tmp;
    list_for_each_entry_safe(pos, tmp, &g_ref_clk_head, entry) {
        if (pos->id == id) {
            list_del(&pos->entry);
            pos->in_use = false;
            break;
        }
    }
    if (!list_empty(&g_ref_clk_head)) {
        struct phon_ref_clk_node *head = list_first_entry(&g_ref_clk_head, struct phon_ref_clk_node, entry);
        if (head->network != PHON_REF_CLK_NET_LOCAL) {
            (void)bt_audio_reference_clock_select(head->addr, head->network);
        }
    }
    local_irq_enable();
}

u8 audio_reference_clock_network(void *addr)
{
    if (list_empty(&g_ref_clk_head)) {
        return 0xFFu;
    }
    struct phon_ref_clk_node *head = list_first_entry(&g_ref_clk_head, struct phon_ref_clk_node, entry);
    if (addr != NULL && head->network != PHON_REF_CLK_NET_LOCAL) {
        memcpy(addr, head->addr, 6u);
    }
    return head->network;
}

u32 audio_reference_clock_time(void)
{
    if (list_empty(&g_ref_clk_head)) {
        return bt_audio_reference_clock_time(0xFFu);
    }
    struct phon_ref_clk_node *head = list_first_entry(&g_ref_clk_head, struct phon_ref_clk_node, entry);
    if (head->network == PHON_REF_CLK_NET_LOCAL) {
        return 0u;
    }
    return bt_audio_reference_clock_time(head->network);
}

u32 audio_reference_network_clock_time(u8 network)
{
    if (network == PHON_REF_CLK_NET_LOCAL) {
        return 0u;
    }
    return bt_audio_reference_clock_time(network);
}

u8 is_audio_reference_clock_enable(void)
{
    return list_empty(&g_ref_clk_head) ? 0u : 1u;
}

u8 audio_reference_clock_match(void *addr, u8 network)
{
    if (list_empty(&g_ref_clk_head)) {
        return 0u;
    }
    struct phon_ref_clk_node *head = list_first_entry(&g_ref_clk_head, struct phon_ref_clk_node, entry);
    if (head->network != network) {
        return 0u;
    }
    if (addr != NULL && network != PHON_REF_CLK_NET_LOCAL) {
        return (memcmp(head->addr, addr, 6u) == 0) ? 1u : 0u;
    }
    return 1u;
}

u32 audio_reference_clock_remapping(u8 now_network, u8 dst_network, u32 clock)
{
    (void)now_network;
    (void)dst_network;
    return clock;
}

u8 audio_reference_network_exist(u8 reference)
{
    struct phon_ref_clk_node *pos;
    list_for_each_entry(pos, &g_ref_clk_head, entry) {
        if (pos->network == reference) {
            return 1u;
        }
    }
    return 0u;
}

/* -------------------------------------------------------------------------
 * 11. aud_clock_manager.c.o replacements (Wave 9B)
 * ------------------------------------------------------------------------- */

int aud_clock_alloc(const char *name, u32 clk);
int aud_clock_free(const char *name);

int aud_clock_alloc(const char *name, u32 clk)
{
    (void)clock_alloc((char *)name, clk);
    return 0;
}

int aud_clock_free(const char *name)
{
    (void)clock_free((char *)name);
    return 0;
}

/* -------------------------------------------------------------------------
 * 12. jlstream_async_node.c.o replacements (CONFIG_JLSTREAM_ASYNC_NODE_ENABLE=0)
 * ------------------------------------------------------------------------- */

int jlstream_async_node_handle_frame(struct stream_iport *iport, struct stream_note *note);
int jlstream_stop_node_task(struct stream_node *node);
int jlstream_del_node_task(struct stream_node *node);

int jlstream_async_node_handle_frame(struct stream_iport *iport, struct stream_note *note)
{
    (void)iport; (void)note;
    return 0;
}

int jlstream_stop_node_task(struct stream_node *node)
{
    (void)node;
    return 0;
}

int jlstream_del_node_task(struct stream_node *node)
{
    (void)node;
    return 0;
}

int jlstream_set_node_task(struct jlstream *stream, u16 node_uuid,
                           const char *node_name, const char *task_name)
{
    (void)stream; (void)node_uuid; (void)node_name; (void)task_name;
    return 0;
}

/* -------------------------------------------------------------------------
 * 13. Unused closed SDK ANC sub-blobs (Wave 9B: 5 members dropped)
 *     - audio_anc_sz_fft.c.o + HpEst_Loop.c.o (CONST_ANC_DUT_SZ_EN = 0)
 *     - anc_adaptive.c.o + anc_btspp.c.o (Phon owns Smart ANC v2; SPP = 0)
 *     - anc_howling_detect.c.o (preserves anc_core_hd_corr_ie(0) in anc_isr)
 * ------------------------------------------------------------------------- */

extern void anc_core_hd_corr_ie(u8 en);

void audio_anc_sz_fft_start(audio_anc_t *param, int len);
void audio_anc_pow_adap_start(void);
void audio_anc_pow_adap_stop(void);
void anc_howling_detect_isr_handle(u8 pend);

void audio_anc_sz_fft_start(audio_anc_t *param, int len)
{
    (void)param; (void)len;
}

void audio_anc_pow_adap_start(void)
{
}

void audio_anc_pow_adap_stop(void)
{
}

void anc_howling_detect_isr_handle(u8 pend)
{
    (void)pend;
    anc_core_hd_corr_ie(0u);
}

/* -------------------------------------------------------------------------
 * 14. bt_audio_timestamp.c.o replacements (zero-heap static pool)
 * ------------------------------------------------------------------------- */

#define PHON_A2DP_TS_SLOTS 2u
#define PHON_ESCO_TS_SLOTS 2u

static struct {
    bool           in_use;
    phon_a2dp_ts_t ts;
} g_a2dp_ts_pool[PHON_A2DP_TS_SLOTS];

static struct {
    bool           in_use;
    phon_esco_ts_t ts;
} g_esco_ts_pool[PHON_ESCO_TS_SLOTS];

void *a2dp_audio_timestamp_create(int sample_rate, u32 timestamp, u8 factor)
{
    for (size_t i = 0u; i < PHON_A2DP_TS_SLOTS; ++i) {
        if (!g_a2dp_ts_pool[i].in_use) {
            g_a2dp_ts_pool[i].in_use = true;
            phon_a2dp_ts_init(&g_a2dp_ts_pool[i].ts, sample_rate, timestamp, factor);
            return &g_a2dp_ts_pool[i].ts;
        }
    }
    return NULL;
}

u32 a2dp_audio_update_timestamp(void *handle, u16 seqn, u32 dts)
{
    return phon_a2dp_ts_update((phon_a2dp_ts_t *)handle, seqn, dts);
}

void a2dp_audio_delay_offset_update(void *handle, int distance)
{
    phon_a2dp_ts_delay_offset_update((phon_a2dp_ts_t *)handle, (int32_t)distance);
}

int a2dp_audio_sample_rate(void *handle)
{
    return (int)phon_a2dp_ts_sample_rate((const phon_a2dp_ts_t *)handle);
}

bool a2dp_audio_timestamp_is_available(void *handle, u16 seqn, u32 dts, int *drop)
{
    (void)handle; (void)seqn; (void)dts;
    if (drop != NULL) { *drop = 0; }
    return true;
}

int tws_a2dp_share_timestamp(void *handle)
{
    (void)handle;
    return 0;
}

void a2dp_audio_set_base_time(void *handle, u32 base_time)
{
    phon_a2dp_ts_t *ts = (phon_a2dp_ts_t *)handle;
    if (ts != NULL) {
        ts->pts_base = (uint32_t)((uint64_t)base_time * 625ULL * (uint64_t)ts->factor);
    }
}

void a2dp_audio_timestamp_close(void *handle)
{
    if (handle == NULL) {
        return;
    }
    for (size_t i = 0u; i < PHON_A2DP_TS_SLOTS; ++i) {
        if (&g_a2dp_ts_pool[i].ts == handle) {
            g_a2dp_ts_pool[i].in_use = false;
            return;
        }
    }
}

int a2dp_tws_audio_conn_offline(void) { return 0; }
void a2dp_tws_audio_conn_delete(void) {}
int a2dp_tws_timestamp_event_handler(int event, void *args)
{
    (void)event; (void)args;
    return 0;
}

void *esco_audio_timestamp_create(u8 frame_clkn, u32 delay_time, u8 factor)
{
    for (size_t i = 0u; i < PHON_ESCO_TS_SLOTS; ++i) {
        if (!g_esco_ts_pool[i].in_use) {
            g_esco_ts_pool[i].in_use = true;
            phon_esco_ts_init(&g_esco_ts_pool[i].ts, frame_clkn, delay_time, factor);
            return &g_esco_ts_pool[i].ts;
        }
    }
    return NULL;
}

u32 esco_audio_timestamp_update(void *handle, u32 time)
{
    return phon_esco_ts_update((const phon_esco_ts_t *)handle, time);
}

void esco_audio_timestamp_close(void *handle)
{
    if (handle == NULL) {
        return;
    }
    for (size_t i = 0u; i < PHON_ESCO_TS_SLOTS; ++i) {
        if (&g_esco_ts_pool[i].ts == handle) {
            g_esco_ts_pool[i].in_use = false;
            return;
        }
    }
}

/* -------------------------------------------------------------------------
 * 15. system.a(memory_trace.c.o) & system.a(memory.c.o) replacements (Wave 9B)
 * ------------------------------------------------------------------------- */

void unfree_rets_push(void *ptr, u32 rets, u32 size);
void unfree_rets_pop(void *ptr);

void unfree_rets_push(void *ptr, u32 rets, u32 size) { (void)ptr; (void)rets; (void)size; }
void unfree_rets_pop(void *ptr)                      { (void)ptr; }
void memory_trace_dump(void)                         {}
int  memory_trace_dump_minimal(void)                 { return 0; }
void memory_trace_reset(void)                        {}
void mem_unfree_dump(void)                           {}

void *arch_malloc(size_t size);
void *arch_free(void *ptr);

void *arch_malloc(size_t size)
{
    (void)size;
    return NULL;
}

void *arch_free(void *ptr)
{
    return ptr;
}

extern const int DMA_MALLOC_USED_VMEM_ENABLE;
extern u8 vmem_is_undefrag(const void *ptr);

__attribute__((section(".memory.text.cache.L1")))
int memory_in_phy(const void *mem)
{
    const uintptr_t addr = (uintptr_t)mem;
    if (addr >= 0x00100000u && addr <= 0x00160000u) {
        return 1;
    }
    if (DMA_MALLOC_USED_VMEM_ENABLE != 0) {
        return (vmem_is_undefrag(mem) != 0u) ? 1 : 0;
    }
    return 0;
}

__attribute__((section(".memory.text.cache.L1")))
int memory_in_vtl(const void *mem)
{
    const uintptr_t addr = (uintptr_t)mem;
    return (addr >= 0x00400000u && addr <= 0x00800000u) ? 1 : 0;
}

/* -------------------------------------------------------------------------
 * 16. media.a(dac_noisegate.c.o) replacements (Wave 9C, noisefloor_opt=0)
 * ------------------------------------------------------------------------- */

int  audio_dac_noisegate_init(void *dac);
void audio_dac_noisegate_run(void *dac, void *data, int len);
int  audio_dac_noisefloor_optimize_ioctl(int cmd, int arg);
void audio_dac_noisefloor_optimize_mute(u8 mute);
void audio_dac_noisefloor_optimize_onoff(u8 onoff);
void audio_dac_set_unmute_disable_ch(u8 ch);

int  audio_dac_noisegate_init(void *dac)                       { (void)dac; return 0; }
void audio_dac_noisegate_run(void *dac, void *data, int len)   { (void)dac; (void)data; (void)len; }
int  audio_dac_noisefloor_optimize_ioctl(int cmd, int arg)     { (void)cmd; (void)arg; return 0; }
void audio_dac_noisefloor_optimize_mute(u8 mute)               { (void)mute; }
void audio_dac_noisefloor_optimize_onoff(u8 onoff)             { (void)onoff; }
void audio_dac_set_unmute_disable_ch(u8 ch)                    { (void)ch; }

/* -------------------------------------------------------------------------
 * 17. media.a(anc_db.c.o) replacements (Wave 9C, zero-MMIO ANCIF/ANCIF1 reader)
 * ------------------------------------------------------------------------- */

static const char *const k_anc_coeff_paths[2] = {
    "flash/app/ANCIF1",
    "flash/EXT_RESERVED/ANCIF3",
};
static const char *const k_anc_gains_paths[2] = {
    "flash/app/ANCIF",
    "flash/EXT_RESERVED/ANCIF2",
};

static OS_MUTEX g_anc_db_mutex;
static anc_db_t g_anc_db;

int anc_db_init(void)
{
    os_mutex_create(&g_anc_db_mutex);
    g_anc_db.state = 1u;
    g_anc_db.index = 0u;
    return 0;
}

int anc_db_index_set(u8 index)
{
    g_anc_db.index = (index < 2u) ? index : 0u;
    return 0;
}

int *anc_db_get(u8 id, u32 *len)
{
    if (id > ANC_DB_GAIN || (g_anc_db.state & 1u) == 0u) {
        return NULL;
    }
    os_mutex_pend(&g_anc_db_mutex, 0);

    const u8 idx = (g_anc_db.index < 2u) ? g_anc_db.index : 0u;
    const char *path = (id == ANC_DB_COEFF) ? k_anc_coeff_paths[idx] : k_anc_gains_paths[idx];
    const u16 expect_magic = (id == ANC_DB_COEFF) ? 0x98C1u : 0x9881u;
    const char *expect_tag = (id == ANC_DB_COEFF) ? "ANCCOEF01" : "ANCGAIN01";

    RESFILE *fp = resfile_open(path);
    if (fp == NULL) {
        os_mutex_post(&g_anc_db_mutex);
        return NULL;
    }

    struct resfile_attrs attrs;
    memset(&attrs, 0, sizeof(attrs));
    resfile_get_attrs(fp, &attrs);
    if (attrs.sclust == 0u || attrs.fsize < 20u) {
        goto fail;
    }
    const u8 *base = (const u8 *)(uintptr_t)attrs.sclust;
    u32 total_len = 0u;
    memcpy(&total_len, base, sizeof(total_len));

    if (total_len < 16u || total_len == 0xFFFFFFFFu || total_len > attrs.fsize - 4u) {
        goto fail;
    }
    u16 crc_stored = 0u, magic = 0u, pay_plus_10 = 0u;
    memcpy(&crc_stored, base + 4u, sizeof(crc_stored));
    memcpy(&magic, base + 6u, sizeof(magic));
    memcpy(&pay_plus_10, base + 8u, sizeof(pay_plus_10));

    if (magic != expect_magic || pay_plus_10 <= 10u) {
        goto fail;
    }
    if (strcmp((const char *)(base + 10u), expect_tag) != 0) {
        goto fail;
    }
    if (CRC16(base + 6u, total_len - 2u) != crc_stored) {
        goto fail;
    }

    if (len != NULL) {
        *len = (u32)(pay_plus_10 - 10u);
    }
    resfile_close(fp);
    os_mutex_post(&g_anc_db_mutex);
    return (int *)(uintptr_t)(attrs.sclust + 20u);

fail:
    resfile_close(fp);
    os_mutex_post(&g_anc_db_mutex);
    if (len != NULL) {
        *len = 0u;
    }
    return NULL;
}

int anc_db_put(audio_anc_t *param, anc_gain_t *gain, anc_coeff_t *coeff)
{
    (void)param; (void)gain; (void)coeff;
    return -1;
}

/* -------------------------------------------------------------------------
 * 18. system.a(boot.c.o) replacements (Wave 9C — also drops cpu.a(key0_decode.c.o))
 * ------------------------------------------------------------------------- */

BOOT_INFO boot_info __attribute__((section(".boot_info")));
volatile unsigned long jiffies = 10;
u8 jiffies_unit = 10u;

__attribute__((weak)) void boot_init_hook(BOOT_DEVICE_INFO *_info)
{
    (void)_info;
}

BOOT_INFO *get_boot_info(void)
{
    return &boot_info;
}

u32 boot_info_get_sfc_base_addr(void)
{
    return boot_info.sfc.sfc_base_addr;
}

void printf_boot_info(void);
void printf_boot_info(void)
{
}

void boot_info_init(BOOT_DEVICE_INFO *_info);
void boot_info_init(BOOT_DEVICE_INFO *_info)
{
    boot_init_hook(_info);
    if (_info == NULL) {
        return;
    }
    boot_info.sfc = _info->sfc;
    if (_info->fs_info != NULL) {
        boot_info.flash_size = _info->fs_info->FlashSize;
        boot_info.vm.align   = _info->fs_info->align;
    }
    boot_info.chip_id    = _info->chip_id;
    boot_info.trim_value = _info->trim_value;
    memcpy(&boot_info.mac, _info->bt_mac_addr, sizeof(boot_info.mac));
}
