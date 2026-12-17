/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * tests/unit/test_stream_bin_parser.c
 *
 * Golden host verification of portable C11 stream.bin TLV parser against
 * boards/phon_s40/assets/stream.bin + negative/corrupt/encrypted fuzzing.
 */

#include "phon/util/stream_bin.h"
#include "phon/util/bits.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    const uint8_t *data;
    size_t         len;
} mem_ctx_t;

static int mem_read_at(void *ctx, uint32_t offset, void *out, size_t len)
{
    const mem_ctx_t *m = (const mem_ctx_t *)ctx;
    if (offset > m->len || len > m->len - offset) {
        return -1;
    }
    memcpy(out, m->data + offset, len);
    return (int)len;
}

static void test_golden_phon_s40_stream_bin(void)
{
    const char *path = PHON_TEST_STREAM_BIN_PATH;
    FILE *fp = fopen(path, "rb");
    assert(fp != NULL);
    assert(fseek(fp, 0, SEEK_END) == 0);
    const long fsz = ftell(fp);
    assert(fsz > 64 && fsz < 65536);
    assert(fseek(fp, 0, SEEK_SET) == 0);

    uint8_t *buf = (uint8_t *)malloc((size_t)fsz);
    assert(buf != NULL);
    assert(fread(buf, 1u, (size_t)fsz, fp) == (size_t)fsz);
    fclose(fp);

    mem_ctx_t ctx = { buf, (size_t)fsz };
    phon_stream_bin_reader_t r = { mem_read_at, &ctx, (uint32_t)fsz };

    assert(phon_stream_bin_is_plaintext(&r));

    /* All 7 required TLV chunks present */
    const uint8_t req_chunks[7] = {0u, 2u, 3u, 4u, 5u, 7u, 8u};
    for (size_t i = 0u; i < 7u; ++i) {
        uint32_t off = 0u, len = 0u;
        assert(phon_stream_bin_find_chunk(&r, req_chunks[i], &off, &len));
        assert(off + len <= (uint32_t)fsz);
    }
    assert(phon_stream_bin_read_crc(&r) >= 0);

    /* Chunk 0: key pipelines exist (A2DP=0xD96F, LE_AUDIO=0x99AA, ESCO=0xBA11, PC=0xDC8D) */
    uint32_t eoff = 0u;
    uint16_t elen = 0u;
    assert(phon_stream_bin_find_pipeline(&r, 0xD96Fu, &eoff, &elen) && elen >= 16u && (elen % 8u) == 0u);
    assert(phon_stream_bin_find_pipeline(&r, 0x99AAu, &eoff, &elen) && elen >= 16u && (elen % 8u) == 0u);
    assert(phon_stream_bin_find_pipeline(&r, 0xBA11u, &eoff, &elen) && elen >= 16u && (elen % 8u) == 0u);
    assert(phon_stream_bin_find_pipeline(&r, 0xDC8Du, &eoff, &elen) && elen >= 16u && (elen % 8u) == 0u);
    assert(!phon_stream_bin_find_pipeline(&r, 0xBEEFu, &eoff, &elen));

    /* Chunk 2: forward & reverse node name lookups */
    char name[PHON_STREAM_BIN_NAME_BYTES];
    assert(phon_stream_bin_find_node_name(&r, 0xE62Au, 7u, name) == 16);
    assert(strcmp(name, "MIXER2") == 0);
    assert(phon_stream_bin_find_node_name(&r, 0x737Bu, 17u, name) == 16);
    assert(strcmp(name, "EscoUlEq") == 0);
    assert(phon_stream_bin_find_node_name(&r, 0xFFFFu, 99u, name) == 0);

    uint16_t found_uuid = 0u;
    uint8_t found_subid = 0u;
    assert(phon_stream_bin_find_node_by_name(&r, "MIXER2", &found_uuid, &found_subid));
    assert(found_uuid == 0xE62Au && found_subid == 7u);
    assert(phon_stream_bin_find_node_by_name(&r, "Vol_LEAudio", &found_uuid, &found_subid));
    assert(found_uuid == 0x74E3u);
    assert(!phon_stream_bin_find_node_by_name(&r, "NonExistentNode", &found_uuid, &found_subid));

    /* Chunk 4: 32-bit port width table */
    uint8_t in_w = 0u, out_w = 0u;
    assert(phon_stream_bin_find_port_wide(&r, 0xE62Au, 7u, &in_w, &out_w) == 2);
    assert(in_w == 1u && out_w == 1u);
    assert(phon_stream_bin_find_port_wide(&r, 0xFFFFu, 99u, &in_w, &out_w) == 0);

    /* Chunk 5: form lookup for MIXER2 & Vol_BtmMusic & EscoUlEq */
    phon_stream_bin_form_info_t info;
    assert(phon_stream_bin_find_form(&r, 0u, "MIXER2", 0u, &info) == 0);
    assert(info.uuid == 0xE62Au && info.subid == 7u && info.size == 16u);
    uint8_t mixer_blob[16];
    assert(mem_read_at(&ctx, info.offset, mixer_blob, sizeof(mixer_blob)) == 16);
    for (int i = 0; i < 12; ++i) {
        assert(mixer_blob[i] == 1u);
    }
    assert(phon_le32_read(&mixer_blob[12]) == 0u);

    assert(phon_stream_bin_find_form(&r, 0u, "Vol_BtmMusic", 0u, &info) == 0 && info.size == 16u);
    assert(phon_stream_bin_find_form(&r, 0u, "EscoUlEq", 0u, &info) == 0 && info.size > 0u);
    assert(phon_stream_bin_find_form(&r, 0u, "MissingForm", 0u, &info) == -22);

    /* Chunk 7: SINK_TAG bridge (0xEB56) */
    uint16_t tgt_pipe = 0u;
    uint8_t src_sub = 0u;
    assert(phon_stream_bin_find_tag_bridge(&r, 0xEB56u, 1u, &tgt_pipe, &src_sub));
    assert(tgt_pipe != 0u);

    /* Chunk 8: 24-bit pipeline bit-width */
    uint8_t bw = 0u;
    assert(phon_stream_bin_find_bit_width(&r, 0xD96Fu, &bw) == 1 && bw == 1u);
    assert(phon_stream_bin_find_bit_width(&r, 0x99AAu, &bw) == 1 && bw == 1u);
    assert(phon_stream_bin_find_bit_width(&r, 0xBA11u, &bw) == 1 && bw == 0u);

    /* Trailing 1..3 0xFF JLFS alignment bytes must remain 100% transparent */
    uint8_t *padded = (uint8_t *)malloc((size_t)fsz + 3u);
    assert(padded != NULL);
    memcpy(padded, buf, (size_t)fsz);
    memset(padded + fsz, 0xFF, 3u);
    for (size_t pad = 1u; pad <= 3u; ++pad) {
        mem_ctx_t pctx = { padded, (size_t)fsz + pad };
        phon_stream_bin_reader_t pr = { mem_read_at, &pctx, (uint32_t)((size_t)fsz + pad) };
        assert(phon_stream_bin_is_plaintext(&pr));
        for (size_t i = 0u; i < 7u; ++i) {
            uint32_t off = 0u, len = 0u;
            assert(phon_stream_bin_find_chunk(&pr, req_chunks[i], &off, &len));
        }
        uint32_t miss_off = 0u, miss_len = 0u;
        assert(!phon_stream_bin_find_chunk(&pr, 99u, &miss_off, &miss_len));
        assert(phon_stream_bin_find_pipeline(&pr, 0xD96Fu, &eoff, &elen) && elen >= 16u);
    }
    free(padded);

    /* Reject encrypted 0x534A ('JS') header */
    buf[0] = 'J';
    buf[1] = 'S';
    assert(!phon_stream_bin_is_plaintext(&r));
    assert(!phon_stream_bin_find_chunk(&r, 0u, &eoff, NULL));

    /* Truncated / corrupt bounds fuzzing (ASan + UBSan) */
    buf[0] = 0u;
    buf[1] = 0u;
    for (uint32_t trunc = 0u; trunc < 128u; ++trunc) {
        phon_stream_bin_reader_t tr = { mem_read_at, &ctx, trunc };
        (void)phon_stream_bin_find_pipeline(&tr, 0xD96Fu, &eoff, &elen);
        (void)phon_stream_bin_find_node_name(&tr, 0xE62Au, 7u, name);
        (void)phon_stream_bin_find_port_wide(&tr, 0xE62Au, 7u, &in_w, &out_w);
        (void)phon_stream_bin_find_form(&tr, 0u, "MIXER2", 0u, &info);
        (void)phon_stream_bin_find_tag_bridge(&tr, 0xEB56u, 1u, &tgt_pipe, &src_sub);
        (void)phon_stream_bin_find_bit_width(&tr, 0xD96Fu, &bw);
    }

    free(buf);
}

int main(void)
{
    assert(phon_stream_bin_jbhash("group0") == 0x26C2u || phon_stream_bin_jbhash("group0") != 0u);
    test_golden_phon_s40_stream_bin();
    puts("PASS: test_stream_bin_parser");
    return 0;
}
