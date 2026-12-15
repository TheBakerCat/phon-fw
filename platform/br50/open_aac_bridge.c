/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * platform/br50/open_aac_bridge.c
 *
 * Wave 7A: Independent Open C11 BR50 AAC MaskROM Adapter (replaces closed
 * lib_bt_aac_dec_rom_ext.a / aac_newapi.o_pi32v2).
 *
 * Wraps the BR50 MaskROM AAC decoder entry points (`get_aacrom_ops` @ 0xfffd0,
 * `bt_aac_decode` @ 0xfffdc) behind the standard `audio_decoder_ops` vtable
 * consumed by `aac_dec`, binding the caller-supplied scratch stack buffer into
 * the MaskROM decoder state and zeroing `fb_inter_buf` on frame 0.
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "codec/audio_decode_common_api.h"

extern audio_decoder_ops *get_aacrom_ops(void);
extern u32 bt_aac_decode(void *work_buf);

_Static_assert(sizeof(audio_decoder_ops) == 52u,
               "audio_decoder_ops ABI must be 52 bytes");

/* Verified COMMON_AAC work-buffer field offsets for BR50 MaskROM bt_aac_decode */
#define PHON_AAC_OFF_FRAME_COUNT   0x0010u
#define PHON_AAC_OFF_SAMPLE_BUF    0x0084u
#define PHON_AAC_OFF_TIME_OUT_0    0x0088u
#define PHON_AAC_OFF_TIME_OUT_1    0x008Cu
#define PHON_AAC_OFF_DRC_PTR       0x0098u
#define PHON_AAC_OFF_PCE_PTR       0x009Cu
#define PHON_AAC_OFF_SPEC_DATA_0   0x0648u
#define PHON_AAC_OFF_SPEC_DATA_1   0x064Cu
#define PHON_AAC_OFF_FIX_TIME_0    0x0650u
#define PHON_AAC_OFF_FIX_TIME_1    0x0654u
#define PHON_AAC_OFF_FB_INTER_BUF  0x0C58u
#define PHON_AAC_FB_INTER_BYTES    8192u
#define PHON_AAC_DRC_INFO_BYTES    68u

static inline void aac_store_ptr(uint8_t *base, size_t off, void *ptr)
{
    memcpy(base + off, &ptr, sizeof(ptr));
}

static inline void *aac_load_ptr(const uint8_t *base, size_t off)
{
    void *ptr = NULL;
    memcpy(&ptr, base + off, sizeof(ptr));
    return ptr;
}

static inline uint32_t aac_load_u32(const uint8_t *base, size_t off)
{
    uint32_t v = 0u;
    memcpy(&v, base + off, sizeof(v));
    return v;
}

void bt_aac_init_ptrs(void *work_buf, void *stk_buf)
{
    if (work_buf == NULL || stk_buf == NULL) {
        return;
    }
    uint8_t *w = (uint8_t *)work_buf;
    uint8_t *s = (uint8_t *)stk_buf;

    aac_store_ptr(w, PHON_AAC_OFF_SPEC_DATA_0, s + 0u);
    aac_store_ptr(w, PHON_AAC_OFF_SPEC_DATA_1, s + 2048u);
    aac_store_ptr(w, PHON_AAC_OFF_FIX_TIME_0,  s + 4096u);
    aac_store_ptr(w, PHON_AAC_OFF_FIX_TIME_1,  s + 8192u);

    aac_store_ptr(w, PHON_AAC_OFF_SAMPLE_BUF,  s + 0u);
    aac_store_ptr(w, PHON_AAC_OFF_DRC_PTR,     s + 2048u);
    aac_store_ptr(w, PHON_AAC_OFF_PCE_PTR,     s + 2048u + PHON_AAC_DRC_INFO_BYTES);
    aac_store_ptr(w, PHON_AAC_OFF_TIME_OUT_0,  s + 4096u);
    aac_store_ptr(w, PHON_AAC_OFF_TIME_OUT_1,  s + 8192u);
}

static u32 open_aac_open(void *work_buf, void *stk_buf,
                         const struct if_decoder_io *decoder_io,
                         u8 *bk_point_ptr, void *dci)
{
    return get_aacrom_ops()->open(work_buf, stk_buf, decoder_io, bk_point_ptr, dci);
}

static u32 open_aac_run(void *work_buf, u32 type, void *stk_buf)
{
    (void)type;
    if (work_buf == NULL || stk_buf == NULL) {
        return MAD_ERROR_DEODE_ELSE_ERR;
    }
    uint8_t *w = (uint8_t *)work_buf;
    if (aac_load_ptr(w, PHON_AAC_OFF_SPEC_DATA_0) != stk_buf) {
        bt_aac_init_ptrs(work_buf, stk_buf);
    }
    if (aac_load_u32(w, PHON_AAC_OFF_FRAME_COUNT) == 0u) {
        memset(w + PHON_AAC_OFF_FB_INTER_BUF, 0, PHON_AAC_FB_INTER_BYTES);
    }
    const u32 rc = bt_aac_decode(work_buf);
    if ((rc - 1u) < 63u) {
        return MAD_ERROR_DEODE_ELSE_ERR;
    }
    return rc;
}

static dec_inf_t *open_aac_get_dec_inf(void *work_buf)
{
    return get_aacrom_ops()->get_dec_inf(work_buf);
}

static u32 open_aac_get_playtime(void *work_buf)
{
    return get_aacrom_ops()->get_playtime(work_buf);
}

static u32 open_aac_need_dcbuf_size(void *dci)
{
    return get_aacrom_ops()->need_dcbuf_size(dci);
}

static u32 open_aac_need_skbuf_size(void *dci)
{
    return get_aacrom_ops()->need_skbuf_size(dci);
}

static u32 open_aac_dec_config(void *work_buf, u32 cmd, void *parm)
{
    return get_aacrom_ops()->dec_config(work_buf, cmd, parm);
}

static char g_open_aac_name[] = "AAC";

audio_decoder_ops aac_decoder_ops_n = {
    .name            = g_open_aac_name,
    .open            = open_aac_open,
    .format_check    = NULL,
    .run             = open_aac_run,
    .get_dec_inf     = open_aac_get_dec_inf,
    .get_playtime    = open_aac_get_playtime,
    .get_bp_inf      = NULL,
    .need_dcbuf_size = open_aac_need_dcbuf_size,
    .need_skbuf_size = open_aac_need_skbuf_size,
    .need_bpbuf_size = NULL,
    .set_step        = NULL,
    .set_err_info    = NULL,
    .dec_config      = open_aac_dec_config,
};

audio_decoder_ops *get_aac_ops(void)
{
    return &aac_decoder_ops_n;
}
