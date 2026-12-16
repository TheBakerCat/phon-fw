/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/common_util/src/stream_bin.c
 *
 * Portable freestanding C11 plaintext stream.bin TLV container parser
 * (zero heap, zero SDK headers, stack <= 512 B).
 */

#include "phon/util/stream_bin.h"
#include "phon/util/bits.h"

#include <string.h>

static bool reader_read(const phon_stream_bin_reader_t *r, uint32_t off, void *buf, size_t len)
{
    if (r == NULL || r->read_at == NULL || buf == NULL) {
        return false;
    }
    if (len == 0u) {
        return true;
    }
    if (off > r->file_size || len > (size_t)(r->file_size - off)) {
        return false;
    }
    return r->read_at(r->ctx, off, buf, len) == (int)len;
}

uint16_t phon_stream_bin_jbhash(const char *s)
{
    uint32_t h = 5381u;
    if (s == NULL) {
        return (uint16_t)h;
    }
    while (*s != '\0') {
        h = (h * 33u) + (uint8_t)(*s);
        ++s;
    }
    return (uint16_t)h;
}

bool phon_stream_bin_is_plaintext(const phon_stream_bin_reader_t *r)
{
    if (r == NULL || r->file_size < 20u) {
        return false;
    }
    uint8_t hdr[2];
    if (!reader_read(r, 0u, hdr, sizeof(hdr))) {
        return false;
    }
    /* Reject 0x534A ('JS') encrypted stream.bin containers */
    return phon_le16_read(hdr) != 0x534Au;
}

bool phon_stream_bin_find_chunk(const phon_stream_bin_reader_t *r, uint8_t chunk_type,
                                uint32_t *out_payload_off, uint32_t *out_payload_len)
{
    if (!phon_stream_bin_is_plaintext(r)) {
        return false;
    }
    uint32_t pos = 0u;
    while (pos + 4u <= r->file_size) {
        uint8_t hdr[4];
        if (!reader_read(r, pos, hdr, sizeof(hdr))) {
            return false;
        }
        const uint8_t ctype = hdr[0];
        const uint8_t flags = hdr[1];
        const uint32_t plen = (((uint32_t)(flags & 0x03u)) << 16u) | (uint32_t)phon_le16_read(&hdr[2]);
        const uint32_t payload_off = pos + 4u;
        if (plen > r->file_size - payload_off) {
            return false;
        }
        if (ctype == chunk_type) {
            if (out_payload_off != NULL) { *out_payload_off = payload_off; }
            if (out_payload_len != NULL) { *out_payload_len = plen; }
            return true;
        }
        pos = payload_off + plen;
    }
    return false;
}

bool phon_stream_bin_find_pipeline(const phon_stream_bin_reader_t *r, uint16_t pipe_uuid,
                                   uint32_t *out_edges_off, uint16_t *out_edges_len)
{
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 0u, &c_off, &c_len)) {
        return false;
    }
    uint32_t rel = 0u;
    while (rel + 4u <= c_len) {
        uint8_t hdr[4];
        if (!reader_read(r, c_off + rel, hdr, sizeof(hdr))) {
            return false;
        }
        const uint16_t uuid = phon_le16_read(&hdr[0]);
        const uint16_t elen = phon_le16_read(&hdr[2]);
        if ((uint32_t)elen > c_len - (rel + 4u)) {
            return false;
        }
        if (uuid == pipe_uuid) {
            if (out_edges_off != NULL) { *out_edges_off = c_off + rel + 4u; }
            if (out_edges_len != NULL) { *out_edges_len = elen; }
            return true;
        }
        rel += 4u + (uint32_t)elen;
    }
    return false;
}

int phon_stream_bin_find_node_name(const phon_stream_bin_reader_t *r, uint16_t uuid,
                                   uint8_t subid, char out_name[PHON_STREAM_BIN_NAME_BYTES])
{
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 2u, &c_off, &c_len)) {
        return -5;
    }
    uint32_t rel = 0u;
    while (rel + 5u <= c_len) {
        uint8_t hdr[5];
        if (!reader_read(r, c_off + rel, hdr, sizeof(hdr))) {
            return -5;
        }
        const uint16_t elen = phon_le16_read(&hdr[0]);
        if (elen < 3u || (uint32_t)elen + 2u > c_len - rel) {
            return -5;
        }
        const uint16_t euuid = phon_le16_read(&hdr[2]);
        const uint8_t esubid = hdr[4];
        if (euuid == uuid && esubid == subid) {
            const uint16_t nlen = (uint16_t)(elen - 3u);
            if (out_name != NULL) {
                memset(out_name, 0, PHON_STREAM_BIN_NAME_BYTES);
                const size_t copy_n = (nlen < PHON_STREAM_BIN_NAME_BYTES)
                                        ? (size_t)nlen : PHON_STREAM_BIN_NAME_BYTES;
                if (!reader_read(r, c_off + rel + 5u, out_name, copy_n)) {
                    return -5;
                }
            }
            return (int)nlen;
        }
        rel += 2u + (uint32_t)elen;
    }
    return 0;
}

bool phon_stream_bin_find_node_by_name(const phon_stream_bin_reader_t *r, const char *name,
                                       uint16_t *out_uuid, uint8_t *out_subid)
{
    if (name == NULL || name[0] == '\0') {
        return false;
    }
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 2u, &c_off, &c_len)) {
        return false;
    }
    uint32_t rel = 0u;
    while (rel + 5u <= c_len) {
        uint8_t hdr[5];
        if (!reader_read(r, c_off + rel, hdr, sizeof(hdr))) {
            return false;
        }
        const uint16_t elen = phon_le16_read(&hdr[0]);
        if (elen < 3u || (uint32_t)elen + 2u > c_len - rel) {
            return false;
        }
        const uint16_t nlen = (uint16_t)(elen - 3u);
        char entry_name[PHON_STREAM_BIN_NAME_BYTES + 1u];
        memset(entry_name, 0, sizeof(entry_name));
        const size_t copy_n = (nlen < PHON_STREAM_BIN_NAME_BYTES)
                                ? (size_t)nlen : PHON_STREAM_BIN_NAME_BYTES;
        if (!reader_read(r, c_off + rel + 5u, entry_name, copy_n)) {
            return false;
        }
        if (strcmp(entry_name, name) == 0) {
            if (out_uuid != NULL)  { *out_uuid = phon_le16_read(&hdr[2]); }
            if (out_subid != NULL) { *out_subid = hdr[4]; }
            return true;
        }
        rel += 2u + (uint32_t)elen;
    }
    return false;
}

int phon_stream_bin_read_crc(const phon_stream_bin_reader_t *r)
{
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 3u, &c_off, &c_len) || c_len < 2u) {
        return -5;
    }
    uint8_t buf[2];
    if (!reader_read(r, c_off, buf, sizeof(buf))) {
        return -5;
    }
    return (int)phon_le16_read(buf);
}

int phon_stream_bin_find_port_wide(const phon_stream_bin_reader_t *r, uint16_t uuid,
                                   uint8_t subid, uint8_t *out_in_wide, uint8_t *out_out_wide)
{
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 4u, &c_off, &c_len)) {
        return -5;
    }
    uint32_t rel = 0u;
    while (rel + 5u <= c_len) {
        uint8_t hdr[5];
        if (!reader_read(r, c_off + rel, hdr, sizeof(hdr))) {
            return -5;
        }
        const uint16_t elen = phon_le16_read(&hdr[0]);
        if (elen < 3u || (uint32_t)elen + 2u > c_len - rel) {
            return -5;
        }
        if (phon_le16_read(&hdr[2]) == uuid && hdr[4] == subid && elen >= 5u) {
            uint8_t wide[2];
            if (!reader_read(r, c_off + rel + 5u, wide, sizeof(wide))) {
                return -5;
            }
            if (out_in_wide != NULL)  { *out_in_wide = wide[0]; }
            if (out_out_wide != NULL) { *out_out_wide = wide[1]; }
            return 2;
        }
        rel += 2u + (uint32_t)elen;
    }
    return 0;
}

int phon_stream_bin_find_form(const phon_stream_bin_reader_t *r, uint8_t mode_index,
                              const char *name, uint8_t cfg_index,
                              phon_stream_bin_form_info_t *out_info)
{
    if (name == NULL || out_info == NULL) {
        return -22;
    }
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 5u, &c_off, &c_len) || c_len < 17u) {
        return -5;
    }
    const uint16_t target_hash = phon_stream_bin_jbhash(name);
    uint32_t rel = 16u; /* Skip 16-byte node_file_head */
    while (rel < c_len) {
        uint8_t first_byte = 0xFFu;
        if (!reader_read(r, c_off + rel, &first_byte, 1u)) {
            return -5;
        }
        if (first_byte == 0xFFu) {
            return -22;
        }
        if (rel + 32u > c_len) {
            return -5;
        }
        uint8_t ent[32];
        if (!reader_read(r, c_off + rel, ent, sizeof(ent))) {
            return -5;
        }
        /* Packed 32B node_cfg_format:
         * +0: type, +1..2: uuid, +3: subid, +4: mode_index, +5..6: node_name_uuid,
         * +7..8: config_name_uuid, +9: config_index, +10..13: offset, +14..15: size */
        const uint8_t  ent_mode = ent[4];
        const uint16_t ent_hash = phon_le16_read(&ent[5]);
        const uint8_t  ent_cidx = ent[9];
        if (ent_mode == mode_index && ent_hash == target_hash && ent_cidx == cfg_index) {
            const uint32_t blob_rel = phon_le32_read(&ent[10]);
            const uint16_t blob_sz  = phon_le16_read(&ent[14]);
            if (blob_rel > c_len || (uint32_t)blob_sz > c_len - blob_rel) {
                return -5;
            }
            out_info->offset = c_off + blob_rel;
            out_info->size   = blob_sz;
            out_info->uuid   = phon_le16_read(&ent[1]);
            out_info->subid  = ent[3];
            return 0;
        }
        rel += 32u;
    }
    return -5;
}

bool phon_stream_bin_find_tag_bridge(const phon_stream_bin_reader_t *r, uint16_t sink_uuid,
                                     uint8_t sink_subid, uint16_t *out_target_pipe,
                                     uint8_t *out_src_tag_subid)
{
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 7u, &c_off, &c_len)) {
        return false;
    }
    uint32_t rel = 0u;
    while (rel + 8u <= c_len) {
        uint8_t ent[8];
        if (!reader_read(r, c_off + rel, ent, sizeof(ent))) {
            return false;
        }
        const uint16_t elen = phon_le16_read(&ent[0]);
        if (elen < 6u || (uint32_t)elen + 2u > c_len - rel) {
            return false;
        }
        if (phon_le16_read(&ent[2]) == sink_uuid && ent[4] == sink_subid) {
            if (out_target_pipe != NULL)   { *out_target_pipe = phon_le16_read(&ent[5]); }
            if (out_src_tag_subid != NULL) { *out_src_tag_subid = ent[7]; }
            return true;
        }
        rel += 2u + (uint32_t)elen;
    }
    return false;
}

int phon_stream_bin_find_bit_width(const phon_stream_bin_reader_t *r, uint16_t pipe_uuid,
                                   uint8_t *out_bit_width)
{
    uint32_t c_off = 0u, c_len = 0u;
    if (!phon_stream_bin_find_chunk(r, 8u, &c_off, &c_len)) {
        return -5;
    }
    uint32_t rel = 0u;
    while (rel + 5u <= c_len) {
        uint8_t ent[5];
        if (!reader_read(r, c_off + rel, ent, sizeof(ent))) {
            return -5;
        }
        if (phon_le16_read(&ent[0]) == pipe_uuid) {
            if (out_bit_width != NULL) { *out_bit_width = ent[4]; }
            return 1;
        }
        rel += 5u;
    }
    return 0;
}
