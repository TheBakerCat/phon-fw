/*
 * platform/br50/open_r0b_util_bridge.c
 *
 * R0b Open C11 ABI drop-in replacements superseding closed SDK small utility
 * archives on br50:
 *   - ascii.a           (ASCII_lib.c.o)
 *   - math_fast_func.a  (math_fast_function.c.o: dB_Convert_Mag, log10_float)
 *   - lib_gain_mix.a    (gain_mix_float.o: GainProcess_16Bit/32Bit, SplitGainProcess_*)
 *   - cbuf.a            (circular_buf.c.o)
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/r0b_compat.h"
#include "app_config.h"
#include "generic/circular_buf.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

_Static_assert(sizeof(cbuffer_t) == sizeof(phon_r0b_cbuf_t),
               "cbuffer_t and phon_r0b_cbuf_t sizes must match");
_Static_assert(__builtin_offsetof(cbuffer_t, lock) == __builtin_offsetof(phon_r0b_cbuf_t, lock_slot),
               "cbuffer_t.lock offset must match phon_r0b_cbuf_t.lock_slot");
_Static_assert(__builtin_offsetof(cbuffer_t, total_len) == __builtin_offsetof(phon_r0b_cbuf_t, total_len),
               "cbuffer_t.total_len offset must match");

/* --- ascii.a replacements --- */

u32 JBHash(const void *data, int len)
{
    return phon_r0b_djb_hash(data, len);
}

void ASCII_ToLower(void *buf, u32 len)
{
    phon_r0b_ascii_to_lower(buf, len);
}

void ASCII_ToUpper(void *buf, u32 len)
{
    phon_r0b_ascii_to_upper(buf, len);
}

u32 ASCII_StrCmp(const char *src, const char *dst, u32 len)
{
    return phon_r0b_ascii_strcmp(src, dst, len);
}

int ASCII_StrCmpNoCase(const char *src, const char *dst, int len)
{
    return phon_r0b_ascii_strcmp_nocase(src, dst, len);
}

int ASCII_StrCmpNoCaseAll(const char *src, const char *dst, int len)
{
    return phon_r0b_ascii_strcmp_nocase_all(src, dst, len);
}

void ASCII_IntToStr(void *pStr, u32 intNum, u32 strLen, u32 bufLen)
{
    phon_r0b_ascii_int_to_str(pStr, intNum, strLen, bufLen);
}

u32 ASCII_StrToInt(const void *pStr, u32 *pRint, u32 strLen)
{
    return phon_r0b_ascii_str_to_int(pStr, pRint, strLen);
}

u32 ASCII_StrToHex(const char *pStr)
{
    return phon_r0b_ascii_str_to_hex(pStr);
}

u32 ASCII_StrLen(void *str, u32 len)
{
    return phon_r0b_ascii_strlen(str, len);
}

u32 ASCII_WStrLen(void *str, u32 len)
{
    return phon_r0b_ascii_wstrlen(str, len);
}

/* --- math_fast_func.a replacements --- */

float dB_Convert_Mag(float x)
{
    return phon_r0b_db_to_mag(x);
}

float log10_float(float x)
{
    return phon_r0b_log10f(x);
}

float sin_float(float x)
{
    return sinf(x);
}

float cos_float(float x)
{
    return cosf(x);
}

float root_float(float x)
{
    return (x > 0.0f) ? sqrtf(x) : 0.0f;
}

/* Satisfy pre-GC symbol resolution for TWS=0 dead code in btctrler(tws_data_trans.c);
 * --gc-sections removes both callers (data_frame_free / tws_data_trans_rx_handler). */
void *lbuf_alloc(void *head, u32 len)
{
    (void)head;
    (void)len;
    return NULL;
}

void lbuf_free(void *head)
{
    (void)head;
}

/* --- lib_gain_mix.a replacements --- */

void GainProcess_16Bit(short *in, short *out, float gain, int channel,
                       int IndataInc, int OutdataInc, int per_channel_npoint)
{
    phon_r0b_gain_process_16(in, out, gain, channel, IndataInc, OutdataInc, per_channel_npoint);
}

void GainProcess_32Bit(int *in, int *out, float gain, int channel,
                       int IndataInc, int OutdataInc, int per_channel_npoint)
{
    phon_r0b_gain_process_32(in, out, gain, channel, IndataInc, OutdataInc, per_channel_npoint);
}

void SplitGainProcess_16Bit(short *in, short *out, float *gain, int channel,
                            int IndataInc, int OutdataInc, int per_channel_npoint)
{
    phon_r0b_split_gain_process_16(in, out, gain, channel, IndataInc, OutdataInc, per_channel_npoint);
}

void SplitGainProcess_32Bit(int *in, int *out, float *gain, int channel,
                            int IndataInc, int OutdataInc, int per_channel_npoint)
{
    phon_r0b_split_gain_process_32(in, out, gain, channel, IndataInc, OutdataInc, per_channel_npoint);
}

/* --- cbuf.a replacements (spin_lock-guarded wrapper around r0b_compat core) --- */

static inline phon_r0b_cbuf_t *cb_view(cbuffer_t *c)
{
    return (phon_r0b_cbuf_t *)(void *)c;
}

static inline const phon_r0b_cbuf_t *cb_cview(const cbuffer_t *c)
{
    return (const phon_r0b_cbuf_t *)(const void *)c;
}

void cbuf_init(cbuffer_t *cbuffer, void *buf, u32 size)
{
    if (cbuffer == NULL) {
        return;
    }
    phon_r0b_cbuf_init(cb_view(cbuffer), buf, size);
    spin_lock_init(&cbuffer->lock);
}

void cbuf_clear(cbuffer_t *cbuffer)
{
    if (cbuffer == NULL) {
        return;
    }
    spin_lock(&cbuffer->lock);
    phon_r0b_cbuf_clear_locked(cb_view(cbuffer));
    spin_unlock(&cbuffer->lock);
}

u32 cbuf_read(cbuffer_t *cbuffer, void *buf, u32 len)
{
    if (cbuffer == NULL) {
        return 0u;
    }
    spin_lock(&cbuffer->lock);
    u32 r = phon_r0b_cbuf_read_locked(cb_view(cbuffer), buf, len);
    spin_unlock(&cbuffer->lock);
    return r;
}

u32 cbuf_write(cbuffer_t *cbuffer, void *buf, u32 len)
{
    if (cbuffer == NULL) {
        return 0u;
    }
    spin_lock(&cbuffer->lock);
    u32 w = phon_r0b_cbuf_write_locked(cb_view(cbuffer), buf, len);
    spin_unlock(&cbuffer->lock);
    return w;
}

u32 cbuf_is_write_able(cbuffer_t *cbuffer, u32 len)
{
    return phon_r0b_cbuf_is_write_able(cb_cview(cbuffer), len);
}

void *cbuf_write_alloc(cbuffer_t *cbuffer, u32 *len)
{
    if (cbuffer == NULL || len == NULL) {
        return NULL;
    }
    spin_lock(&cbuffer->lock);
    void *p = phon_r0b_cbuf_write_alloc_locked(cb_view(cbuffer), len);
    spin_unlock(&cbuffer->lock);
    return p;
}

void cbuf_write_updata(cbuffer_t *cbuffer, u32 len)
{
    if (cbuffer == NULL) {
        return;
    }
    spin_lock(&cbuffer->lock);
    phon_r0b_cbuf_write_updata_locked(cb_view(cbuffer), len);
    spin_unlock(&cbuffer->lock);
}

void *cbuf_read_alloc(cbuffer_t *cbuffer, u32 *len)
{
    if (cbuffer == NULL || len == NULL) {
        return NULL;
    }
    spin_lock(&cbuffer->lock);
    void *p = phon_r0b_cbuf_read_alloc_locked(cb_view(cbuffer), len);
    spin_unlock(&cbuffer->lock);
    return p;
}

void cbuf_read_updata(cbuffer_t *cbuffer, u32 len)
{
    if (cbuffer == NULL) {
        return;
    }
    spin_lock(&cbuffer->lock);
    phon_r0b_cbuf_read_updata_locked(cb_view(cbuffer), len);
    spin_unlock(&cbuffer->lock);
}

u32 cbuf_prewrite(cbuffer_t *cbuffer, void *buf, u32 len)
{
    if (cbuffer == NULL) {
        return 0u;
    }
    spin_lock(&cbuffer->lock);
    u32 r = phon_r0b_cbuf_prewrite_locked(cb_view(cbuffer), buf, len);
    spin_unlock(&cbuffer->lock);
    return r;
}

void cbuf_updata_prewrite(cbuffer_t *cbuffer)
{
    if (cbuffer == NULL) {
        return;
    }
    spin_lock(&cbuffer->lock);
    phon_r0b_cbuf_updata_prewrite_locked(cb_view(cbuffer));
    spin_unlock(&cbuffer->lock);
}

void cbuf_discard_prewrite(cbuffer_t *cbuffer)
{
    if (cbuffer == NULL) {
        return;
    }
    spin_lock(&cbuffer->lock);
    phon_r0b_cbuf_discard_prewrite_locked(cb_view(cbuffer));
    spin_unlock(&cbuffer->lock);
}

u32 cbuf_rewrite(cbuffer_t *cbuffer, void *begin, void *buf, u32 len)
{
    return phon_r0b_cbuf_rewrite_locked(cb_cview(cbuffer), begin, buf, len);
}

u32 cbuf_read_goback(cbuffer_t *cbuffer, u32 len)
{
    if (cbuffer == NULL || (cbuffer->data_len + len) > cbuffer->total_len) {
        return 0u;
    }
    spin_lock(&cbuffer->lock);
    u32 r = phon_r0b_cbuf_read_goback_locked(cb_view(cbuffer), len);
    spin_unlock(&cbuffer->lock);
    return r;
}

u32 cbuf_read_alloc_len(cbuffer_t *cbuffer, void *buf, u32 len)
{
    if (cbuffer == NULL) {
        return 0u;
    }
    spin_lock(&cbuffer->lock);
    u32 r = phon_r0b_cbuf_read_alloc_len_locked(cb_view(cbuffer), buf, len);
    spin_unlock(&cbuffer->lock);
    return r;
}

void cbuf_read_alloc_len_updata(cbuffer_t *cbuffer, u32 len)
{
    if (cbuffer == NULL) {
        return;
    }
    spin_lock(&cbuffer->lock);
    phon_r0b_cbuf_read_alloc_len_updata_locked(cb_view(cbuffer), len);
    spin_unlock(&cbuffer->lock);
}

void *cbuf_get_writeptr(cbuffer_t *cbuffer)
{
    return phon_r0b_cbuf_get_writeptr_locked(cb_view(cbuffer));
}

void *cbuf_get_readptr(cbuffer_t *cbuffer)
{
    return phon_r0b_cbuf_get_readptr_locked(cb_view(cbuffer));
}

u32 cbuf_get_data_size(cbuffer_t *cbuffer)
{
    return phon_r0b_cbuf_get_data_size(cb_cview(cbuffer));
}

u32 cbuf_get_data_len(cbuffer_t *cbuffer)
{
    return phon_r0b_cbuf_get_data_size(cb_cview(cbuffer));
}
