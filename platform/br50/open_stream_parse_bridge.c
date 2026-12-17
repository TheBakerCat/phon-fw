/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_stream_parse_bridge.c
 *
 * Wave 9C: Clean-room C11 BR50 replacement for media.a(jlstream_file_parse.c.o)
 * (all 20 symbols: plaintext stream.bin TLV reader via phon_stream_bin_* +
 * jlstream pipeline graph builder).
 */

#include "phon/util/stream_bin.h"
#include "phon/util/bits.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "generic/list.h"
#include "system/malloc.h"
#include "os/os_api.h"
#include "asm/cpu.h"
#include "fs/resfile.h"
#include "media/audio_def.h"
#include "media/effects/effects_adj.h"
#include "media/framework/include/jlstream.h"

#define PHON_STREAM_BIN_PATH       "flash/res/stream.bin"
#define PHON_UUID_SINK_TAG         0xEB56u
#define PHON_UUID_SOURCE_TAG       0x603Au

/* -------------------------------------------------------------------------
 * Exported graph-builder ABI from jlstream.c.o (phon_graph_lean_jlstream.o)
 * ------------------------------------------------------------------------- */

extern struct jlstream     *jlstream_create(void);
extern struct stream_node  *jlstream_create_s_node(struct jlstream *stream,
                                                   u16 pipeline, u16 uuid, u8 subid);
extern struct stream_node  *jlstream_create_node(u16 uuid, u8 subid);
extern struct stream_iport *jlstream_open_node_iport(struct stream_node *node, u8 port_id);
extern struct stream_oport *jlstream_open_node_oport(struct stream_node *node, u8 port_id);
extern int                  jlstream_link_port(struct stream_oport *oport,
                                               struct stream_iport *iport);
extern void                 jlstream_node_lock(void);
extern void                 jlstream_node_unlock(void);

/* -------------------------------------------------------------------------
 * resfile-backed phon_stream_bin_reader_t helper
 * ------------------------------------------------------------------------- */

struct resfile_reader_ctx {
    RESFILE *fp;
};

static int resfile_read_at(void *ctx, uint32_t offset, void *out, size_t len)
{
    struct resfile_reader_ctx *rc = (struct resfile_reader_ctx *)ctx;
    if (rc == NULL || rc->fp == NULL) {
        return -1;
    }
    resfile_seek(rc->fp, (int)offset, RESFILE_SEEK_SET);
    return resfile_read(rc->fp, out, (u32)len);
}

static bool open_stream_reader(struct resfile_reader_ctx *ctx, phon_stream_bin_reader_t *r)
{
    if (jlstream_global_locked()) {
        return false;
    }
    RESFILE *fp = resfile_open(PHON_STREAM_BIN_PATH);
    if (fp == NULL) {
        return false;
    }
    struct resfile_attrs attrs;
    memset(&attrs, 0, sizeof(attrs));
    resfile_get_attrs(fp, &attrs);
    ctx->fp = fp;
    r->read_at = resfile_read_at;
    r->ctx = ctx;
    r->file_size = attrs.fsize;
    if (!phon_stream_bin_is_plaintext(r)) {
        resfile_close(fp);
        ctx->fp = NULL;
        return false;
    }
    return true;
}

static void close_stream_reader(struct resfile_reader_ctx *ctx)
{
    if (ctx != NULL && ctx->fp != NULL) {
        resfile_close(ctx->fp);
        ctx->fp = NULL;
    }
}

/* -------------------------------------------------------------------------
 * 1. Protection / CRC / Bit-Width / Config Query APIs
 * ------------------------------------------------------------------------- */

bool jlstream_is_protected(void);
bool jlstream_is_protected(void)
{
    return false;
}

int jlstream_read_stream_crc(void)
{
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return -2;
    }
    const int crc = phon_stream_bin_read_crc(&r);
    close_stream_reader(&ctx);
    return crc;
}

int jlstream_read_node_data(u16 uuid, u8 subid, u8 *buf)
{
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return -2;
    }
    char tmp[PHON_STREAM_BIN_NAME_BYTES];
    const int rc = phon_stream_bin_find_node_name(&r, uuid, subid, tmp);
    close_stream_reader(&ctx);
    if (rc > 0 && buf != NULL) {
        const size_t n = ((size_t)rc < sizeof(tmp)) ? (size_t)rc : sizeof(tmp);
        memcpy(buf, tmp, n);
    }
    return rc;
}

int jlstream_read_node_port_data_wide(u16 uuid, u8 subid, u8 *buf)
{
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return -2;
    }
    uint8_t in_w = 0u, out_w = 0u;
    const int rc = phon_stream_bin_find_port_wide(&r, uuid, subid, &in_w, &out_w);
    close_stream_reader(&ctx);
    if (rc == 2 && buf != NULL) {
        buf[0] = in_w;
        buf[1] = out_w;
    }
    return rc;
}

int jlstream_read_bit_width(u16 uuid, u8 *buf)
{
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return -2;
    }
    uint8_t bw = 0u;
    const int rc = phon_stream_bin_find_bit_width(&r, uuid, &bw);
    close_stream_reader(&ctx);
    if (rc == 1 && buf != NULL) {
        buf[0] = bw;
    }
    return rc;
}

int jlstream_read_form_node_info_base(char mode_index, const char *name, char cfg_index,
                                      struct cfg_info *info)
{
    if (name == NULL || info == NULL) {
        return -22;
    }
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return -2;
    }
    phon_stream_bin_form_info_t fi;
    const int rc = phon_stream_bin_find_form(&r, (uint8_t)mode_index, name, (uint8_t)cfg_index, &fi);
    close_stream_reader(&ctx);
    if (rc == 0) {
        info->offset = (u16)fi.offset;
        info->size   = fi.size;
        info->uuid   = fi.uuid;
        info->subid  = fi.subid;
    }
    return rc;
}

int jlstream_read_form_cfg_data(struct cfg_info *info, void *data)
{
    if (info == NULL || data == NULL || info->size == 0u) {
        return 0;
    }
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return 0;
    }
    const int got = resfile_read_at(&ctx, (uint32_t)info->offset, data, (size_t)info->size);
    close_stream_reader(&ctx);
    return (got == (int)info->size) ? (int)info->size : 0;
}

int jlstream_read_form_data(char mode_index, const char *name, char cfg_index, void *data)
{
    struct cfg_info info;
    memset(&info, 0, sizeof(info));
    if (jlstream_read_form_node_info_base(mode_index, name, cfg_index, &info) != 0) {
        return 0;
    }
    return jlstream_read_form_cfg_data(&info, data);
}

int jlstream_read_node_data_by_cfg_index(u16 uuid, u8 subid, char cfg_index,
                                         void *data, char *node_name)
{
    char tmp[PHON_STREAM_BIN_NAME_BYTES + 1u];
    memset(tmp, 0, sizeof(tmp));
    if (jlstream_read_node_data(uuid, subid, (u8 *)tmp) != (int)PHON_STREAM_BIN_NAME_BYTES) {
        return 0;
    }
    if (node_name != NULL) {
        const size_t n = strlen(tmp);
        memcpy(node_name, tmp, (n < PHON_STREAM_BIN_NAME_BYTES) ? (n + 1u) : PHON_STREAM_BIN_NAME_BYTES);
    }
    if (data == NULL) {
        return (int)PHON_STREAM_BIN_NAME_BYTES;
    }
    return jlstream_read_form_data(0, tmp, cfg_index, data);
}

int jlstream_read_node_data_new(u16 uuid, u8 subid, void *data, char *node_name)
{
    return jlstream_read_node_data_by_cfg_index(uuid, subid, 0, data, node_name);
}

int jlstream_read_node_info_data(u16 uuid, u8 subid, char *node_name, struct cfg_info *info)
{
    char tmp[PHON_STREAM_BIN_NAME_BYTES + 1u];
    memset(tmp, 0, sizeof(tmp));
    if (jlstream_read_node_data(uuid, subid, (u8 *)tmp) != (int)PHON_STREAM_BIN_NAME_BYTES) {
        return 0;
    }
    if (node_name != NULL) {
        const size_t n = strlen(tmp);
        memcpy(node_name, tmp, (n < PHON_STREAM_BIN_NAME_BYTES) ? (n + 1u) : PHON_STREAM_BIN_NAME_BYTES);
    }
    return (jlstream_read_form_node_info_base(0, tmp, 0, info) == 0) ? 1 : 0;
}

int jlstream_read_info_data(char mode_index, const char *name, char cfg_index,
                            struct cfg_info *info)
{
    return jlstream_read_form_node_info_base(mode_index, name, cfg_index, info);
}

int jlstream_read_node_subid(const char *name);
int jlstream_read_node_subid(const char *name)
{
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return -2;
    }
    uint16_t uuid = 0u;
    uint8_t subid = 0u;
    const bool ok = phon_stream_bin_find_node_by_name(&r, name, &uuid, &subid);
    close_stream_reader(&ctx);
    return ok ? (int)subid : -1;
}

int jlstream_read_indicator_node_data(u16 uuid, u8 subid, u8 *param)
{
    (void)uuid; (void)subid; (void)param;
    return 0;
}

int jlstream_read_effects_online_param(u32 uuid, char *name, void *param, u16 len)
{
    (void)uuid; (void)name; (void)param; (void)len;
    return 0;
}

void jlstream_module_node_get_name(char *name_son, char *name_father, char *name_out)
{
    (void)name_son;
    if (name_father != NULL && name_out != NULL) {
        memcpy(name_out, name_father, PHON_STREAM_BIN_NAME_BYTES);
    }
}

int jlstream_read_pipeline_param_group_num(u16 pipeline_uuid, u8 *group_param_num)
{
    (void)pipeline_uuid;
    if (group_param_num != NULL) {
        *group_param_num = 1u;
    }
    return 0;
}

int jlstream_read_pipeline_data(u16 pipeline, u8 **pipeline_data)
{
    if (pipeline_data == NULL) {
        return 0;
    }
    *pipeline_data = NULL;
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return 0;
    }
    uint32_t eoff = 0u;
    uint16_t elen = 0u;
    if (!phon_stream_bin_find_pipeline(&r, pipeline, &eoff, &elen) || elen == 0u) {
        close_stream_reader(&ctx);
        return 0;
    }
    u8 *buf = (u8 *)malloc((size_t)elen);
    if (buf == NULL) {
        close_stream_reader(&ctx);
        return 0;
    }
    const int got = resfile_read_at(&ctx, eoff, buf, (size_t)elen);
    close_stream_reader(&ctx);
    if (got != (int)elen) {
        free(buf);
        return 0;
    }
    *pipeline_data = buf;
    return (int)elen;
}

/* -------------------------------------------------------------------------
 * 2. Pipeline Graph Builder (matches jlstream_file_parse.c.o exact ABI)
 * ------------------------------------------------------------------------- */

struct phon_edge_raw {
    u16 src_uuid;
    u8  src_subid;
    u8  src_port;
    u16 dst_uuid;
    u8  dst_subid;
    u8  dst_port;
} __attribute__((packed));

_Static_assert(sizeof(struct phon_edge_raw) == 8u, "stream.bin edge must be 8 bytes");

static struct phon_edge_raw *find_edge_matching(u8 *edges, int total_bytes, u16 uuid, u8 subid)
{
    int len = total_bytes;
    u8 *p = edges;
    while (len >= (int)sizeof(struct phon_edge_raw)) {
        struct phon_edge_raw *e = (struct phon_edge_raw *)p;
        if (e->src_uuid == uuid && (subid == 0xFFu || e->src_subid == subid)) {
            return e;
        }
        p += sizeof(struct phon_edge_raw);
        len -= (int)sizeof(struct phon_edge_raw);
    }
    return NULL;
}

static struct phon_edge_raw *resolve_sink_tag_bridge(u8 sink_subid, u8 **out_buf, int *out_total)
{
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return NULL;
    }
    uint16_t tgt_pipe = 0u;
    uint8_t src_sub = 0u;
    const bool found = phon_stream_bin_find_tag_bridge(&r, PHON_UUID_SINK_TAG, sink_subid,
                                                       &tgt_pipe, &src_sub);
    close_stream_reader(&ctx);
    if (!found) {
        return NULL;
    }
    u8 *buf = NULL;
    const int len = jlstream_read_pipeline_data(tgt_pipe, &buf);
    if (len <= 0 || buf == NULL) {
        return NULL;
    }
    struct phon_edge_raw *e = find_edge_matching(buf, len, PHON_UUID_SOURCE_TAG, src_sub);
    if (e == NULL) {
        free(buf);
        *out_buf = NULL;
        *out_total = 0;
        return NULL;
    }
    *out_buf = buf;
    *out_total = len;
    return e;
}

static int link_node_port_rec(struct stream_node *src_node, const struct phon_edge_raw *edge,
                              u8 *all_edges, int all_len, const struct phon_edge_raw *cursor);

static int link_next_out_ports(struct stream_node *src_node, const struct phon_edge_raw *prev_edge,
                               u8 *all_edges, int all_len, const struct phon_edge_raw *cursor)
{
    const u8 *end = all_edges + all_len;
    const u8 *p = (cursor != NULL) ? (const u8 *)(cursor + 1) : all_edges;
    while (p + sizeof(struct phon_edge_raw) <= end) {
        const struct phon_edge_raw *cand = (const struct phon_edge_raw *)p;
        if (cand->src_uuid == prev_edge->src_uuid &&
            cand->src_subid == prev_edge->src_subid &&
            cand->src_port != prev_edge->src_port) {
            return link_node_port_rec(src_node, cand, all_edges, all_len, cand);
        }
        p += sizeof(struct phon_edge_raw);
    }
    return 0;
}

static int link_next_node(struct stream_node *dst_node, u16 dst_uuid, u8 dst_subid,
                          u8 *all_edges, int all_len)
{
    for (int off = 0; off + (int)sizeof(struct phon_edge_raw) <= all_len;
         off += (int)sizeof(struct phon_edge_raw)) {
        const struct phon_edge_raw *cand = (const struct phon_edge_raw *)(all_edges + off);
        if (cand->src_uuid == dst_uuid && cand->src_subid == dst_subid) {
            return link_node_port_rec(dst_node, cand, all_edges, all_len, cand);
        }
    }
    return 0;
}

static int link_node_port_rec(struct stream_node *src_node, const struct phon_edge_raw *edge,
                              u8 *all_edges, int all_len, const struct phon_edge_raw *cursor)
{
    if (edge->dst_uuid == PHON_UUID_SINK_TAG) {
        u8 *bridge_buf = NULL;
        int bridge_len = 0;
        const struct phon_edge_raw *be =
            resolve_sink_tag_bridge(edge->dst_subid, &bridge_buf, &bridge_len);
        if (be == NULL) {
            return -22;
        }
        struct phon_edge_raw patched = *edge;
        patched.dst_uuid  = be->dst_uuid;
        patched.dst_subid = be->dst_subid;
        patched.dst_port  = be->dst_port;
        const int rc = link_node_port_rec(src_node, &patched, bridge_buf, bridge_len, be);
        free(bridge_buf);
        if (rc != 0) {
            return rc;
        }
        return link_next_out_ports(src_node, edge, all_edges, all_len, cursor);
    }

    if (edge->dst_uuid == 0u) {
        return link_next_out_ports(src_node, edge, all_edges, all_len, cursor);
    }

    struct stream_oport *op = jlstream_open_node_oport(src_node, edge->src_port);
    if (op == NULL) {
        return -12;
    }

    jlstream_node_lock();
    struct stream_node *dst_node = jlstream_create_node(edge->dst_uuid, edge->dst_subid);
    if (dst_node == NULL) {
        jlstream_node_unlock();
        return -14;
    }
    struct stream_iport *ip = jlstream_open_node_iport(dst_node, edge->dst_port);
    jlstream_node_unlock();
    if (ip == NULL) {
        return -12;
    }

    const int lrc = jlstream_link_port(op, ip);
    if (lrc == -17) {
        return 0; /* Already linked (shared downstream DAG) */
    }
    if (lrc != 0) {
        return lrc;
    }

    const int nrc = link_next_node(dst_node, edge->dst_uuid, edge->dst_subid, all_edges, all_len);
    if (nrc != 0) {
        return nrc;
    }
    return link_next_out_ports(src_node, edge, all_edges, all_len, cursor);
}

static struct jlstream *pipeline_create_impl(u16 pipeline, u16 source_uuid, u8 source_subid)
{
    u8 *edges_buf = NULL;
    const int total_len = jlstream_read_pipeline_data(pipeline, &edges_buf);
    if (total_len <= 0 || edges_buf == NULL) {
        return NULL;
    }

    const struct phon_edge_raw *first =
        find_edge_matching(edges_buf, total_len, source_uuid, source_subid);
    if (first == NULL) {
        free(edges_buf);
        return NULL;
    }

    struct jlstream *st = jlstream_create();
    if (st == NULL) {
        free(edges_buf);
        return NULL;
    }

    struct stream_node *snode =
        jlstream_create_s_node(st, pipeline, first->src_uuid, first->src_subid);
    if (snode == NULL) {
        jlstream_release(st);
        free(edges_buf);
        return NULL;
    }

    const int rc = link_node_port_rec(snode, first, edges_buf, total_len, first);
    free(edges_buf);
    if (rc != 0) {
        jlstream_release(st);
        return NULL;
    }
    return st;
}

struct jlstream *jlstream_pipeline_parse(u16 pipeline, u16 node_uuid)
{
    return pipeline_create_impl(pipeline, node_uuid, 0xFFu);
}

struct jlstream *jlstream_pipeline_parse_by_node_name(u16 pipeline, const char *node_name)
{
    if (node_name == NULL) {
        return NULL;
    }
    struct resfile_reader_ctx ctx;
    phon_stream_bin_reader_t r;
    if (!open_stream_reader(&ctx, &r)) {
        return NULL;
    }
    uint16_t uuid = 0u;
    uint8_t subid = 0u;
    const bool ok = phon_stream_bin_find_node_by_name(&r, node_name, &uuid, &subid);
    close_stream_reader(&ctx);
    if (!ok) {
        return NULL;
    }
    return pipeline_create_impl(pipeline, uuid, subid);
}
