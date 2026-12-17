/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_media_mixer_bridge.c
 *
 * Wave 9B: Clean-room C11 BR50 replacement for the 3-member closed media.a mixer group:
 *   - mixer_node.c.o  (mixer_node_adapter, NODE_UUID_MIXER = 0xE62A)
 *   - mixer.c.o       (multi-channel & 1-ch direct pass-through mixing)
 *   - pcm_editor.c.o  (16-bit / 24-bit Q23 saturating accumulation via phon_pcm_mix_accum_*)
 */

#include "phon/dsp/pcm_utils.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "media/audio_def.h"
#include "media/effects/effects_adj.h"
#include "media/framework/include/jlstream.h"
#include "media/sync/audio_syncts.h"

#define PHON_MIXER_MAX_PORTS       12u
#define PHON_MIXER_MAX_SYNCTS      4u

enum {
    PHON_MIX_TS_NONE = 0u,
    PHON_MIX_TS_FOLLOW = 1u,
    PHON_MIX_TS_MAIN = 2u,
};

struct phon_mixer_cfg_blob {
    u8  ch_syncts_en[PHON_MIXER_MAX_PORTS];
    u32 frame_point;
} __attribute__((packed));

struct phon_mixer_hdl {
    u8  nch;
    u8  bit_wide;
    u8  param_loaded;
    u8  ts_valid;
    u32 sample_rate;
    u32 priv_frame_point;
    u32 cfg_frame_point;
    u32 timestamp;
    s16 d_sample_rate;
    u8  ch_syncts_en[PHON_MIXER_MAX_PORTS];
};

struct phon_mixer_iport {
    u8  started;
    u8  active;
    u8  paused;
    u8  ts_state;
    u8  syncts_count;
    struct stream_frame *cur_frame;
    void *syncts[PHON_MIXER_MAX_SYNCTS];
};

int mixer_version_1_0_0(void);
int mixer_version_1_0_0(void)
{
    return 0x100;
}

static u8 mixer_count_ports(struct stream_node *node, u8 *out_active)
{
    u8 total = 0u;
    u8 active = 0u;
    for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
        const struct phon_mixer_iport *ch = (const struct phon_mixer_iport *)p->private_data;
        if (ch->started != 0u) {
            total++;
            if (ch->active != 0u && ch->paused == 0u) {
                active++;
            }
        }
    }
    if (out_active != NULL) {
        *out_active = active;
    }
    return total;
}

static u32 mixer_frame_timestamp(const struct phon_mixer_hdl *hdl, const struct stream_frame *f)
{
    const u32 sb = (hdl->bit_wide != 0u) ? 4u : 2u;
    const u32 nch = (hdl->nch != 0u) ? (u32)hdl->nch : 1u;
    const u32 frames = (u32)f->offset / (sb * nch);
    if (frames == 0u) {
        return f->timestamp;
    }
    const int32_t eff_sr = (int32_t)hdl->sample_rate + (int32_t)f->d_sample_rate;
    const u32 sr = (eff_sr > 1000) ? (u32)eff_sr : ((hdl->sample_rate > 0u) ? hdl->sample_rate : 48000u);
    const u32 delta_ticks = (u32)(((uint64_t)frames * 32000000ULL) / (uint64_t)sr);
    return f->timestamp + delta_ticks;
}

static void mixer_syncts_update_frames(struct phon_mixer_iport *ch, int frames)
{
    if (frames <= 0) {
        return;
    }
    for (u8 i = 0u; i < ch->syncts_count; ++i) {
        void *s = ch->syncts[i];
        if (s != NULL) {
            (void)sound_pcm_enter_update_frame(s);
            (void)sound_pcm_update_frame_num(s, frames);
            (void)sound_pcm_exit_update_frame(s);
        }
    }
}

static void mixer_syncts_trigger(struct phon_mixer_iport *ch, u32 ts)
{
    for (u8 i = 0u; i < ch->syncts_count; ++i) {
        if (ch->syncts[i] != NULL) {
            (void)audio_syncts_set_trigger_timestamp(ch->syncts[i], ts, 1u);
        }
    }
}

static void mixer_set_main_port(struct stream_node *node, struct stream_iport *target, bool promote)
{
    struct phon_mixer_hdl *hdl = (struct phon_mixer_hdl *)node->private_data;
    if (promote) {
        for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
            struct phon_mixer_iport *c = (struct phon_mixer_iport *)p->private_data;
            if (p == target) {
                c->ts_state = PHON_MIX_TS_MAIN;
            } else if (c->ts_state == PHON_MIX_TS_MAIN) {
                c->ts_state = PHON_MIX_TS_FOLLOW;
            }
        }
    } else {
        struct phon_mixer_iport *c = (struct phon_mixer_iport *)target->private_data;
        const bool was_main = (c->ts_state == PHON_MIX_TS_MAIN);
        c->ts_state = PHON_MIX_TS_NONE;
        if (was_main) {
            hdl->ts_valid = 0u;
            for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
                struct phon_mixer_iport *o = (struct phon_mixer_iport *)p->private_data;
                if (o->active != 0u && o->paused == 0u && o->ts_state == PHON_MIX_TS_FOLLOW) {
                    o->ts_state = PHON_MIX_TS_MAIN;
                    break;
                }
            }
        }
    }
}

static int mixer_adapter_bind(struct stream_node *node, u16 uuid)
{
    (void)uuid;
    struct phon_mixer_hdl *hdl = (struct phon_mixer_hdl *)node->private_data;
    memset(hdl, 0, sizeof(*hdl));
    memset(hdl->ch_syncts_en, 1, sizeof(hdl->ch_syncts_en));
    return 0;
}

static void mixer_adapter_release(struct stream_node *node)
{
    if (node == NULL) {
        return;
    }
    for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
        struct phon_mixer_iport *ch = (struct phon_mixer_iport *)p->private_data;
        if (ch->cur_frame != NULL) {
            jlstream_free_frame(ch->cur_frame);
            ch->cur_frame = NULL;
        }
        ch->syncts_count = 0u;
    }
}

static int mixer_adapter_ioctl(struct stream_iport *iport, int cmd, int arg)
{
    struct stream_node *node = iport->node;
    struct phon_mixer_hdl *hdl = (struct phon_mixer_hdl *)node->private_data;
    struct phon_mixer_iport *ch = (struct phon_mixer_iport *)iport->private_data;

    switch (cmd) {
    case NODE_IOC_OPEN_IPORT:
        memset(ch, 0, sizeof(*ch));
        return 0;

    case NODE_IOC_NEGOTIATE:
        if (node->oport != NULL) {
            const u8 nch = (u8)(node->oport->fmt.channel_mode >> 4u);
            hdl->nch = (nch != 0u) ? nch : 2u;
            hdl->sample_rate = node->oport->fmt.sample_rate;
            hdl->bit_wide = node->oport->fmt.bit_wide;
        }
        return 0;

    case NODE_IOC_SYNCTS: {
        struct audio_syncts_ioc_params *p = (struct audio_syncts_ioc_params *)(uintptr_t)arg;
        if (p == NULL) {
            return 0;
        }
        if (p->cmd == AUDIO_SYNCTS_MOUNT_ON_SNDPCM) {
            const u8 en = (iport->id < PHON_MIXER_MAX_PORTS) ? hdl->ch_syncts_en[iport->id] : 1u;
            void *syncts = (void *)(uintptr_t)p->data[0];
            if (en != 0u && syncts != NULL) {
                bool exists = false;
                for (u8 i = 0u; i < ch->syncts_count; ++i) {
                    if (ch->syncts[i] == syncts) {
                        exists = true;
                        break;
                    }
                }
                if (!exists && ch->syncts_count < PHON_MIXER_MAX_SYNCTS) {
                    ch->syncts[ch->syncts_count++] = syncts;
                    (void)audio_syncts_set_trigger_timestamp(syncts, 0u, 0u);
                }
            }
        } else if (p->cmd == AUDIO_SYNCTS_UMOUNT_ON_SNDPCM) {
            void *syncts = (void *)(uintptr_t)p->data[0];
            for (u8 i = 0u; i < ch->syncts_count; ++i) {
                if (ch->syncts[i] == syncts) {
                    for (u8 j = i; (u8)(j + 1u) < ch->syncts_count; ++j) {
                        ch->syncts[j] = ch->syncts[j + 1u];
                    }
                    ch->syncts_count--;
                    ch->syncts[ch->syncts_count] = NULL;
                    break;
                }
            }
        } else if (p->cmd == AUDIO_SYNCTS_GET_TIMESTAMP) {
            p->data[0] = hdl->timestamp;
            p->data[1] = hdl->ts_valid;
        }
        return 0;
    }

    case NODE_IOC_SET_PRIV_FMT:
        hdl->priv_frame_point = (u32)arg;
        return 0;

    case NODE_IOC_SET_PARAM: {
        u8 active_num = 0u;
        (void)mixer_count_ports(node, &active_num);
        if (active_num >= 2u && arg != 0) {
            const u8 target_id = *(const u8 *)(uintptr_t)arg;
            for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
                if (p->id == target_id) {
                    struct phon_mixer_iport *tc = (struct phon_mixer_iport *)p->private_data;
                    tc->paused = 1u;
                    if (tc->cur_frame != NULL) {
                        jlstream_free_frame(tc->cur_frame);
                        tc->cur_frame = NULL;
                    }
                    return 0;
                }
            }
        }
        return 0;
    }

    case NODE_IOC_GET_MIXER_INFO:
        if (arg != 0) {
            u8 active_num = 0u;
            const u8 ch_num = mixer_count_ports(node, &active_num);
            u8 *out = (u8 *)(uintptr_t)arg;
            out[0] = ch_num;
            out[1] = active_num;
        }
        return 1;

    case NODE_IOC_START:
        if (hdl->param_loaded == 0u) {
            struct phon_mixer_cfg_blob blob;
            char name_buf[16];
            memset(name_buf, 0, sizeof(name_buf));
            const int rlen = jlstream_read_node_data_new(node->uuid, node->subid, &blob, name_buf);
            if (rlen >= (int)sizeof(blob)) {
                memcpy(hdl->ch_syncts_en, blob.ch_syncts_en, sizeof(hdl->ch_syncts_en));
                hdl->cfg_frame_point = blob.frame_point;
            } else {
                memset(hdl->ch_syncts_en, 1, sizeof(hdl->ch_syncts_en));
                hdl->cfg_frame_point = 0u;
            }
            hdl->param_loaded = 1u;
        }
        if (node->oport != NULL) {
            hdl->bit_wide = node->oport->fmt.bit_wide;
            if (node->oport->fmt.sample_rate > 0u) {
                hdl->sample_rate = node->oport->fmt.sample_rate;
            }
            const u8 nch = (u8)(node->oport->fmt.channel_mode >> 4u);
            if (nch != 0u) {
                hdl->nch = nch;
            }
        }
        if (ch->started == 0u) {
            ch->started = 1u;
            ch->paused = 0u;
        }
        return 0;

    case NODE_IOC_SUSPEND:
    case NODE_IOC_STOP:
        if (ch->started != 0u || ch->active != 0u) {
            ch->started = 0u;
            ch->active = 0u;
            ch->paused = 0u;
            if (ch->cur_frame != NULL) {
                jlstream_free_frame(ch->cur_frame);
                ch->cur_frame = NULL;
            }
            mixer_set_main_port(node, iport, false);
            /* Always return 0 so jlstream continues propagating NODE_IOC_STOP/SUSPEND
             * downstream to DAC2 (otherwise audio_dac_channel_close() is skipped and
             * dac_fifo.head keeps a dangling entry after jlstream_release()). */
            return 0;
        }
        return 0;

    default:
        return 0;
    }
}

static void mixer_handle_port_timestamp(struct stream_node *node, struct stream_iport *p,
                                        struct stream_frame *f)
{
    struct phon_mixer_hdl *hdl = (struct phon_mixer_hdl *)node->private_data;
    struct phon_mixer_iport *ch = (struct phon_mixer_iport *)p->private_data;
    if ((f->flags & FRAME_FLAG_TIMESTAMP_ENABLE) == 0u) {
        return;
    }
    const u32 ts = mixer_frame_timestamp(hdl, f);
    const u8 syncts_en = (p->id < PHON_MIXER_MAX_PORTS) ? hdl->ch_syncts_en[p->id] : 1u;

    if (ch->ts_state == PHON_MIX_TS_NONE) {
        if (syncts_en != 0u) {
            mixer_syncts_trigger(ch, ts);
        }
        mixer_set_main_port(node, p, true);
    }
    if (ch->ts_state == PHON_MIX_TS_MAIN) {
        hdl->timestamp = ts;
        hdl->d_sample_rate = f->d_sample_rate;
        hdl->ts_valid = 1u;
    }
}

static void mixer_ch_handle_frame(struct stream_iport *iport, struct stream_note *note)
{
    struct stream_node *node = iport->node;
    struct phon_mixer_hdl *hdl = (struct phon_mixer_hdl *)node->private_data;
    struct phon_mixer_iport *this_ch = (struct phon_mixer_iport *)iport->private_data;

    if (node->oport == NULL) {
        struct stream_frame *drop = jlstream_pull_frame(iport, note);
        if (drop != NULL) {
            jlstream_free_frame(drop);
        }
        return;
    }

    if (this_ch->started != 0u && this_ch->active == 0u) {
        this_ch->active = 1u;
        this_ch->paused = 0u;
    }

    u8 active_num = 0u;
    (void)mixer_count_ports(node, &active_num);

    /* Fast path: 1 active channel -> zero-copy direct pass-through (A2DP / UAC / Line-In) */
    if (active_num <= 1u) {
        if (this_ch->cur_frame == NULL) {
            this_ch->cur_frame = jlstream_pull_frame(iport, note);
            if (this_ch->cur_frame == NULL) {
                return;
            }
        }
        struct stream_frame *f = this_ch->cur_frame;
        this_ch->cur_frame = NULL;
        mixer_handle_port_timestamp(node, iport, f);
        jlstream_push_frame(node->oport, f);
        return;
    }

    /* Multi-channel saturating mix path (2+ active ports simultaneously) */
    const u32 sb = (hdl->bit_wide != 0u) ? 4u : 2u;
    const u32 nch = (hdl->nch != 0u) ? (u32)hdl->nch : 2u;
    const u32 frame_stride = sb * nch;
    u32 target_pts = (hdl->cfg_frame_point != 0u) ? hdl->cfg_frame_point
                   : (hdl->priv_frame_point != 0u) ? hdl->priv_frame_point
                   : ((hdl->sample_rate > 0u) ? (hdl->sample_rate / 250u) : 192u);
    if (target_pts < 16u) {
        target_pts = 16u;
    }
    u32 min_bytes = target_pts * frame_stride;
    bool have_any = false;

    for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
        struct phon_mixer_iport *c = (struct phon_mixer_iport *)p->private_data;
        if (c->active == 0u || c->paused != 0u) {
            continue;
        }
        while (c->cur_frame == NULL) {
            struct stream_frame *pulled = jlstream_pull_frame(p, (p == iport) ? note : NULL);
            if (pulled == NULL) {
                break;
            }
            const u8 syncts_en = (p->id < PHON_MIXER_MAX_PORTS) ? hdl->ch_syncts_en[p->id] : 1u;
            if (syncts_en != 0u && c->ts_state == PHON_MIX_TS_NONE && hdl->ts_valid != 0u &&
                (pulled->flags & FRAME_FLAG_TIMESTAMP_ENABLE) != 0u) {
                const u32 fts = mixer_frame_timestamp(hdl, pulled);
                if ((int32_t)(fts - hdl->timestamp) < 0) {
                    const int dropped_frames = (int)(pulled->len / frame_stride);
                    mixer_syncts_update_frames(c, dropped_frames);
                    jlstream_free_frame(pulled);
                    continue;
                }
            }
            c->cur_frame = pulled;
        }
        if (c->cur_frame != NULL) {
            const u32 avail = (u32)(c->cur_frame->len - c->cur_frame->offset);
            if (avail > 0u) {
                have_any = true;
                if (avail < min_bytes) {
                    min_bytes = avail;
                }
            }
        }
    }

    min_bytes = (min_bytes / frame_stride) * frame_stride;
    if (!have_any || min_bytes == 0u) {
        return;
    }

    struct stream_frame *out = jlstream_get_frame(node->oport, (u16)min_bytes);
    if (out == NULL) {
        return;
    }
    memset(out->data, 0, min_bytes);
    out->len = (u16)min_bytes;
    out->offset = 0u;
    out->bit_wide = hdl->bit_wide;

    const size_t total_samples = (size_t)(min_bytes / sb);
    for (struct stream_iport *p = node->iport; p != NULL; p = p->sibling) {
        struct phon_mixer_iport *c = (struct phon_mixer_iport *)p->private_data;
        if (c->cur_frame == NULL || c->paused != 0u) {
            continue;
        }
        struct stream_frame *f = c->cur_frame;
        mixer_handle_port_timestamp(node, p, f);
        const u8 *src = f->data + f->offset;
        if (hdl->bit_wide != 0u) {
            phon_pcm_mix_accum_q23((int32_t *)out->data, (const int32_t *)src, total_samples);
        } else {
            phon_pcm_mix_accum_i16((int16_t *)out->data, (const int16_t *)src, total_samples);
        }
        f->offset = (u16)(f->offset + min_bytes);
        if (f->offset >= f->len) {
            jlstream_free_frame(f);
            c->cur_frame = NULL;
        }
    }

    if (hdl->ts_valid != 0u) {
        out->timestamp = hdl->timestamp;
        out->d_sample_rate = hdl->d_sample_rate;
        out->flags = (enum frame_flags)(FRAME_FLAG_TIMESTAMP_ENABLE |
                                        FRAME_FLAG_UPDATE_TIMESTAMP |
                                        FRAME_FLAG_UPDATE_DRIFT_SAMPLE_RATE);
    } else {
        out->flags = FRAME_FLAG_UPDATE_TIMESTAMP;
    }
    jlstream_push_frame(node->oport, out);
}

REGISTER_STREAM_NODE_ADAPTER(mixer_node_adapter) = {
    .uuid                    = NODE_UUID_MIXER,
    .hdl_size                = sizeof(struct phon_mixer_hdl),
    .iport_size              = sizeof(struct phon_mixer_iport),
    .ability_channel_in      = 0x07u,
    .ability_channel_out     = 0x07u,
    .ability_channel_convert = 0u,
    .ability_resample        = 0u,
    .ability_bit_wide        = 0u,
    .fixed_oport             = 0u,
    .bind                    = mixer_adapter_bind,
    .ioctl                   = mixer_adapter_ioctl,
    .release                 = mixer_adapter_release,
    .handle_frame            = mixer_ch_handle_frame,
};
