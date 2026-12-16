/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/common_util/include/phon/util/stream_bin.h
 *
 * Portable freestanding C11 plaintext stream.bin TLV container parser
 * (zero heap, zero SDK headers, stack <= 512 B).
 */

#ifndef PHON_UTIL_STREAM_BIN_H
#define PHON_UTIL_STREAM_BIN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_STREAM_BIN_NAME_BYTES 16u

typedef int (*phon_stream_bin_read_at_fn)(void *ctx, uint32_t offset, void *out, size_t len);

typedef struct {
    phon_stream_bin_read_at_fn read_at;
    void                      *ctx;
    uint32_t                   file_size;
} phon_stream_bin_reader_t;

typedef struct {
    uint16_t src_uuid;
    uint8_t  src_subid;
    uint8_t  src_port;
    uint16_t dst_uuid;
    uint8_t  dst_subid;
    uint8_t  dst_port;
} phon_stream_bin_edge_t;

typedef struct {
    uint32_t offset;
    uint16_t size;
    uint16_t uuid;
    uint8_t  subid;
} phon_stream_bin_form_info_t;

/* Compute JieLi 16-bit djb2 hash (_JBHash, init 5381, h = h*33 + c). */
uint16_t phon_stream_bin_jbhash(const char *s);

/* Validate plaintext stream.bin header (rejects 0x534A 'JS' encrypted files). */
bool phon_stream_bin_is_plaintext(const phon_stream_bin_reader_t *r);

/* Locate a top-level TLV chunk by type (0..8). Returns true and sets payload
 * offset & byte length on success. */
bool phon_stream_bin_find_chunk(const phon_stream_bin_reader_t *r, uint8_t chunk_type,
                                uint32_t *out_payload_off, uint32_t *out_payload_len);

/* Chunk 0: find pipeline edge table (offset & byte length of 8-byte edges). */
bool phon_stream_bin_find_pipeline(const phon_stream_bin_reader_t *r, uint16_t pipe_uuid,
                                   uint32_t *out_edges_off, uint16_t *out_edges_len);

/* Chunk 2: look up 16-byte node name by (uuid, subid). Returns bytes copied (16)
 * on hit, 0 on miss, -5 if Chunk 2 missing. */
int phon_stream_bin_find_node_name(const phon_stream_bin_reader_t *r, uint16_t uuid,
                                   uint8_t subid, char out_name[PHON_STREAM_BIN_NAME_BYTES]);

/* Chunk 2: reverse lookup (uuid, subid) by exact ASCII node name. */
bool phon_stream_bin_find_node_by_name(const phon_stream_bin_reader_t *r, const char *name,
                                       uint16_t *out_uuid, uint8_t *out_subid);

/* Chunk 3: read 16-bit stream CRC. Returns >= 0 CRC value, or -5 if missing. */
int phon_stream_bin_read_crc(const phon_stream_bin_reader_t *r);

/* Chunk 4: read (iport_wide, oport_wide) for (uuid, subid). Returns 2 on hit,
 * 0 on miss, -5 if Chunk 4 missing. */
int phon_stream_bin_find_port_wide(const phon_stream_bin_reader_t *r, uint16_t uuid,
                                   uint8_t subid, uint8_t *out_in_wide, uint8_t *out_out_wide);

/* Chunk 5: find form/EQ config entry by (mode_index, name, cfg_index).
 * Returns 0 on hit, -22 on 0xFF sentinel miss, -5 if Chunk 5 missing/EOF. */
int phon_stream_bin_find_form(const phon_stream_bin_reader_t *r, uint8_t mode_index,
                              const char *name, uint8_t cfg_index,
                              phon_stream_bin_form_info_t *out_info);

/* Chunk 7: resolve SINK_TAG bridge (sink_uuid, sink_subid) -> (target_pipe, src_tag_subid). */
bool phon_stream_bin_find_tag_bridge(const phon_stream_bin_reader_t *r, uint16_t sink_uuid,
                                     uint8_t sink_subid, uint16_t *out_target_pipe,
                                     uint8_t *out_src_tag_subid);

/* Chunk 8: read 24-bit pipeline bit-width flag for pipe_uuid. Returns 1 on hit, 0 on miss. */
int phon_stream_bin_find_bit_width(const phon_stream_bin_reader_t *r, uint16_t pipe_uuid,
                                   uint8_t *out_bit_width);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_STREAM_BIN_H */
