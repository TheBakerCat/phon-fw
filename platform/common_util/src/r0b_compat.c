/*
 * Clean-room C11 R0b utility replacements (ASCII, fast scalar math, GainProcess, cbuf)
 *
 * Preempts SDK small utility archives on br50 while remaining 100% testable
 * under Mode A ASan + UBSan without SDK headers or hardware dependencies.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/util/r0b_compat.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

uint32_t phon_r0b_djb_hash(const void *data, int len)
{
    if (data == NULL || len <= 0) {
        return 5381u;
    }
    const uint8_t *p = (const uint8_t *)data;
    uint32_t h = 5381u;
    for (int i = 0; i < len; i++) {
        h = h * 33u + (uint32_t)p[i];
    }
    return h;
}

void phon_r0b_ascii_to_lower(void *buf, uint32_t len)
{
    if (buf == NULL) {
        return;
    }
    uint8_t *p = (uint8_t *)buf;
    for (uint32_t i = 0u; i < len && p[i] != '\0'; i++) {
        if (p[i] >= 'A' && p[i] <= 'Z') {
            p[i] = (uint8_t)(p[i] + ('a' - 'A'));
        }
    }
}

void phon_r0b_ascii_to_upper(void *buf, uint32_t len)
{
    if (buf == NULL) {
        return;
    }
    uint8_t *p = (uint8_t *)buf;
    for (uint32_t i = 0u; i < len && p[i] != '\0'; i++) {
        if (p[i] >= 'a' && p[i] <= 'z') {
            p[i] = (uint8_t)(p[i] - ('a' - 'A'));
        }
    }
}

uint32_t phon_r0b_ascii_strcmp(const char *src, const char *dst, uint32_t len)
{
    if (src == NULL || dst == NULL) {
        return (src == dst) ? 0u : 1u;
    }
    uint32_t rem = len;
    while (rem != 0u) {
        const uint32_t dec = rem - 1u;
        const char a = *src;
        const char b = *dst;
        if (a == '\0' && b == '\0') {
            return 0u;
        }
        if (a == '\0' || b == '\0') {
            return len - dec;
        }
        if (a != b && b != '?' && b != '*' && a != '?' && a != '*') {
            return len - dec;
        }
        src++;
        dst++;
        rem = dec;
    }
    return 0u;
}

static int cmp_nocase_impl(const char *src, const char *dst, int len, bool wildcards)
{
    if (src == NULL || dst == NULL || len < 0) {
        return (src == dst) ? 0 : 1;
    }
    int rem = len;
    while (rem != 0) {
        const int dec = rem - 1;
        const char a = *src;
        const char b = *dst;
        if (a == '\0' && b == '\0') {
            return 0;
        }
        if (a == '\0' || b == '\0') {
            return len - dec;
        }
        if (a != b) {
            bool eq = false;
            if (a >= 'a' && a <= 'z') {
                eq = ((a - 32) == b);
            } else if (a >= 'A' && a <= 'Z') {
                eq = ((a + 32) == b);
            } else if (wildcards && (b == '?' || b == '*' || a == '?' || a == '*')) {
                eq = true;
            }
            if (!eq) {
                return len - dec;
            }
        }
        src++;
        dst++;
        rem = dec;
    }
    return 0;
}

int phon_r0b_ascii_strcmp_nocase(const char *src, const char *dst, int len)
{
    return cmp_nocase_impl(src, dst, len, true);
}

int phon_r0b_ascii_strcmp_nocase_all(const char *src, const char *dst, int len)
{
    return cmp_nocase_impl(src, dst, len, false);
}

void phon_r0b_ascii_int_to_str(void *p_str, uint32_t int_num, uint32_t str_len, uint32_t buf_len)
{
    if (p_str == NULL || buf_len == 0u) {
        return;
    }
    char *out = (char *)p_str;
    uint32_t len = str_len;
    if (len == 0u) {
        uint32_t t = int_num;
        do {
            len++;
            t /= 10u;
        } while (t != 0u);
    }
    uint32_t idx = len;
    uint32_t val = int_num;
    while (idx > 0u) {
        idx--;
        if (idx < buf_len) {
            out[idx] = (char)('0' + (val % 10u));
        }
        val /= 10u;
    }
    if (len < buf_len) {
        out[len] = '\0';
    }
}

uint32_t phon_r0b_ascii_str_to_int(const void *p_str, uint32_t *out_val, uint32_t str_len)
{
    if (out_val != NULL) {
        *out_val = 0u;
    }
    if (p_str == NULL || out_val == NULL) {
        return str_len;
    }
    const char *s = (const char *)p_str;
    uint32_t val = 0u;
    uint32_t mul = 1u;
    uint32_t rem = str_len;
    while (rem != 0u) {
        const uint32_t idx = rem - 1u;
        const uint8_t ch = (uint8_t)s[idx];
        if (ch < (uint8_t)'0' || ch > (uint8_t)'9') {
            return idx;
        }
        val += (uint32_t)(ch - (uint8_t)'0') * mul;
        *out_val = val;
        mul *= 10u;
        rem = idx;
    }
    return 0u;
}

uint32_t phon_r0b_ascii_str_to_hex(const char *p_str)
{
    if (p_str == NULL) {
        return 0u;
    }
    if (p_str[0] != '0' || (p_str[1] != 'x' && p_str[1] != 'X')) {
        return 0u;
    }
    uint32_t val = 0u;
    for (const char *s = p_str + 2; *s != '\0'; s++) {
        uint32_t d;
        if (*s >= '0' && *s <= '9') {
            d = (uint32_t)(*s - '0');
        } else if (*s >= 'a' && *s <= 'f') {
            d = 10u + (uint32_t)(*s - 'a');
        } else if (*s >= 'A' && *s <= 'F') {
            d = 10u + (uint32_t)(*s - 'A');
        } else {
            break;
        }
        val = (val << 4u) | d;
    }
    return val;
}

uint32_t phon_r0b_ascii_strlen(const void *str, uint32_t max_len)
{
    if (str == NULL) {
        return 0u;
    }
    const uint8_t *p = (const uint8_t *)str;
    uint32_t i = 0u;
    while (i < max_len && p[i] != 0u) {
        i++;
    }
    return i;
}

uint32_t phon_r0b_ascii_wstrlen(const void *str, uint32_t max_len)
{
    if (str == NULL) {
        return 0u;
    }
    const uint8_t *p = (const uint8_t *)str;
    uint32_t i = 0u;
    while (i + 1u < max_len) {
        if (p[i] == 0u && p[i + 1u] == 0u) {
            break;
        }
        i += 2u;
    }
    return i;
}

float phon_r0b_db_to_mag(float db)
{
    float v = (db / 20.0f) * 2.3025850929940457f;
    if (!(v >= -32.0f)) {
        v = -32.0f;
    }
    if (v > 31.0f) {
        v = 31.0f;
    }
    return expf(v);
}

float phon_r0b_log10f(float x)
{
    if (!(x >= 2.8913e-20f)) {
        x = 2.8913e-20f;
    }
    if (x > 9.1473e18f) {
        x = 9.1473e18f;
    }
    return logf(x) * 0.4342944819032518f;
}

static int16_t sat_f32_to_i16(float y)
{
    if (!(y >= -32768.0f)) {
        return -32768;
    }
    if (y >= 32767.0f) {
        return 32767;
    }
    return (int16_t)(int32_t)y;
}

static int32_t sat_f32_to_i32(float y)
{
    if (!(y >= -2147483648.0f)) {
        return INT32_MIN;
    }
    if (y >= 2147483520.0f) {
        return INT32_MAX;
    }
    return (int32_t)y;
}

void phon_r0b_split_gain_process_16(const int16_t *in, int16_t *out, const float *gains,
                                   int channels, int in_inc, int out_inc, int frames)
{
    if (in == NULL || out == NULL || gains == NULL || channels <= 0 || frames <= 0) {
        return;
    }
    const size_t in_ch_stride  = (in_inc == 1)  ? (size_t)frames : 1u;
    const size_t out_ch_stride = (out_inc == 1) ? (size_t)frames : 1u;
    for (int ch = 0; ch < channels; ch++) {
        const int16_t *src = in  + (size_t)ch * in_ch_stride;
        int16_t *dst       = out + (size_t)ch * out_ch_stride;
        const float g = gains[ch];
        for (int i = 0; i < frames; i++) {
            dst[(size_t)i * (size_t)out_inc] = sat_f32_to_i16((float)src[(size_t)i * (size_t)in_inc] * g);
        }
    }
}

void phon_r0b_gain_process_16(const int16_t *in, int16_t *out, float gain,
                             int channels, int in_inc, int out_inc, int frames)
{
    if (in == NULL || out == NULL || channels <= 0 || frames <= 0) {
        return;
    }
    const size_t in_ch_stride  = (in_inc == 1)  ? (size_t)frames : 1u;
    const size_t out_ch_stride = (out_inc == 1) ? (size_t)frames : 1u;
    for (int ch = 0; ch < channels; ch++) {
        const int16_t *src = in  + (size_t)ch * in_ch_stride;
        int16_t *dst       = out + (size_t)ch * out_ch_stride;
        for (int i = 0; i < frames; i++) {
            dst[(size_t)i * (size_t)out_inc] = sat_f32_to_i16((float)src[(size_t)i * (size_t)in_inc] * gain);
        }
    }
}

void phon_r0b_split_gain_process_32(const int32_t *in, int32_t *out, const float *gains,
                                   int channels, int in_inc, int out_inc, int frames)
{
    if (in == NULL || out == NULL || gains == NULL || channels <= 0 || frames <= 0) {
        return;
    }
    const size_t in_ch_stride  = (in_inc == 1)  ? (size_t)frames : 1u;
    const size_t out_ch_stride = (out_inc == 1) ? (size_t)frames : 1u;
    for (int ch = 0; ch < channels; ch++) {
        const int32_t *src = in  + (size_t)ch * in_ch_stride;
        int32_t *dst       = out + (size_t)ch * out_ch_stride;
        const float g = gains[ch];
        for (int i = 0; i < frames; i++) {
            dst[(size_t)i * (size_t)out_inc] = sat_f32_to_i32((float)src[(size_t)i * (size_t)in_inc] * g);
        }
    }
}

void phon_r0b_gain_process_32(const int32_t *in, int32_t *out, float gain,
                             int channels, int in_inc, int out_inc, int frames)
{
    if (in == NULL || out == NULL || channels <= 0 || frames <= 0) {
        return;
    }
    const size_t in_ch_stride  = (in_inc == 1)  ? (size_t)frames : 1u;
    const size_t out_ch_stride = (out_inc == 1) ? (size_t)frames : 1u;
    for (int ch = 0; ch < channels; ch++) {
        const int32_t *src = in  + (size_t)ch * in_ch_stride;
        int32_t *dst       = out + (size_t)ch * out_ch_stride;
        for (int i = 0; i < frames; i++) {
            dst[(size_t)i * (size_t)out_inc] = sat_f32_to_i32((float)src[(size_t)i * (size_t)in_inc] * gain);
        }
    }
}

void phon_r0b_cbuf_init(phon_r0b_cbuf_t *cb, void *buf, uint32_t size)
{
    if (cb == NULL) {
        return;
    }
    uint8_t *p = (uint8_t *)buf;
    cb->begin     = p;
    cb->end       = (p != NULL) ? (p + size) : NULL;
    cb->read_ptr  = p;
    cb->write_ptr = p;
    cb->tmp_ptr   = p;
    cb->tmp_len   = 0u;
    cb->data_len  = 0u;
    cb->total_len = size;
    cb->lock_slot = 0u;
}

void phon_r0b_cbuf_clear_locked(phon_r0b_cbuf_t *cb)
{
    if (cb == NULL) {
        return;
    }
    cb->read_ptr  = cb->begin;
    cb->write_ptr = cb->begin;
    cb->tmp_ptr   = cb->begin;
    cb->data_len  = 0u;
    cb->tmp_len   = 0u;
}

uint32_t phon_r0b_cbuf_read_locked(phon_r0b_cbuf_t *cb, void *buf, uint32_t len)
{
    if (cb == NULL || cb->begin == NULL || cb->end == NULL) {
        return 0u;
    }
    if (cb->read_ptr >= cb->end) {
        cb->read_ptr = cb->begin;
    }
    if (cb->data_len < len) {
        return 0u;
    }
    if (len == 0u) {
        return 0u;
    }
    const uint32_t tail = (uint32_t)(cb->end - cb->read_ptr);
    const uint32_t first = (tail > len) ? len : tail;
    const uint32_t rem = len - first;
    if (buf != NULL) {
        memcpy(buf, cb->read_ptr, first);
    }
    if (rem == 0u) {
        cb->read_ptr += first;
    } else {
        if (buf != NULL) {
            memcpy((uint8_t *)buf + first, cb->begin, rem);
        }
        cb->read_ptr = cb->begin + rem;
    }
    cb->data_len -= len;
    cb->tmp_len   = cb->data_len;
    return len;
}

uint32_t phon_r0b_cbuf_write_locked(phon_r0b_cbuf_t *cb, const void *buf, uint32_t len)
{
    if (cb == NULL || cb->begin == NULL || cb->end == NULL) {
        return 0u;
    }
    if ((cb->total_len - cb->data_len) < len) {
        return 0u;
    }
    if (len == 0u) {
        return 0u;
    }
    if (cb->write_ptr >= cb->end) {
        cb->write_ptr = cb->begin;
    }
    const uint32_t tail = (uint32_t)(cb->end - cb->write_ptr);
    if (tail >= len) {
        if (buf != NULL) {
            memcpy(cb->write_ptr, buf, len);
        }
        cb->write_ptr += len;
    } else {
        const uint32_t rem = len - tail;
        if (buf != NULL) {
            memcpy(cb->write_ptr, buf, tail);
            memcpy(cb->begin, (const uint8_t *)buf + tail, rem);
        }
        cb->write_ptr = cb->begin + rem;
    }
    cb->tmp_ptr   = cb->write_ptr;
    cb->data_len += len;
    cb->tmp_len   = cb->data_len;
    return len;
}

uint32_t phon_r0b_cbuf_is_write_able(const phon_r0b_cbuf_t *cb, uint32_t len)
{
    if (cb == NULL || cb->total_len < cb->data_len) {
        return 0u;
    }
    const uint32_t avail = cb->total_len - cb->data_len;
    return (avail < len) ? 0u : avail;
}

void *phon_r0b_cbuf_write_alloc_locked(phon_r0b_cbuf_t *cb, uint32_t *len)
{
    if (cb == NULL || len == NULL || cb->begin == NULL || cb->end == NULL) {
        return NULL;
    }
    uint32_t tail = (uint32_t)(cb->end - cb->write_ptr);
    const uint32_t avail = cb->total_len - cb->data_len;
    if (tail == 0u) {
        cb->write_ptr = cb->begin;
        tail = avail;
    } else if (tail > avail) {
        tail = avail;
    }
    *len = tail;
    return cb->write_ptr;
}

void phon_r0b_cbuf_write_updata_locked(phon_r0b_cbuf_t *cb, uint32_t len)
{
    if (cb == NULL) {
        return;
    }
    cb->write_ptr += len;
    if (cb->write_ptr >= cb->end) {
        cb->write_ptr = cb->begin;
    }
    cb->tmp_ptr   = cb->write_ptr;
    cb->data_len += len;
    cb->tmp_len   = cb->data_len;
}

void *phon_r0b_cbuf_read_alloc_locked(phon_r0b_cbuf_t *cb, uint32_t *len)
{
    if (cb == NULL || len == NULL || cb->begin == NULL || cb->end == NULL) {
        return NULL;
    }
    if (cb->read_ptr >= cb->end) {
        cb->read_ptr = cb->begin;
    }
    uint32_t tail = (uint32_t)(cb->end - cb->read_ptr);
    if (tail > cb->data_len) {
        tail = cb->data_len;
    }
    *len = tail;
    return cb->read_ptr;
}

void phon_r0b_cbuf_read_updata_locked(phon_r0b_cbuf_t *cb, uint32_t len)
{
    if (cb == NULL) {
        return;
    }
    cb->read_ptr += len;
    if (cb->read_ptr >= cb->end) {
        cb->read_ptr = cb->begin;
    }
    cb->tmp_len  -= len;
    cb->data_len -= len;
}

uint32_t phon_r0b_cbuf_prewrite_locked(phon_r0b_cbuf_t *cb, const void *buf, uint32_t len)
{
    if (cb == NULL || cb->begin == NULL || cb->end == NULL) {
        return 0u;
    }
    if ((cb->total_len - cb->tmp_len) < len) {
        return 0u;
    }
    const uint32_t tail = (uint32_t)(cb->end - cb->tmp_ptr);
    if (tail >= len) {
        if (buf != NULL) {
            memcpy(cb->tmp_ptr, buf, len);
        }
        cb->tmp_ptr += len;
    } else {
        const uint32_t rem = len - tail;
        if (buf != NULL) {
            memcpy(cb->tmp_ptr, buf, tail);
            memcpy(cb->begin, (const uint8_t *)buf + tail, rem);
        }
        cb->tmp_ptr = cb->begin + rem;
    }
    cb->tmp_len += len;
    return len;
}

void phon_r0b_cbuf_updata_prewrite_locked(phon_r0b_cbuf_t *cb)
{
    if (cb == NULL) {
        return;
    }
    cb->data_len  = cb->tmp_len;
    cb->write_ptr = cb->tmp_ptr;
}

void phon_r0b_cbuf_discard_prewrite_locked(phon_r0b_cbuf_t *cb)
{
    if (cb == NULL) {
        return;
    }
    cb->tmp_len = cb->data_len;
    cb->tmp_ptr = cb->write_ptr;
}

uint32_t phon_r0b_cbuf_rewrite_locked(const phon_r0b_cbuf_t *cb, void *begin, const void *buf, uint32_t len)
{
    if (cb == NULL || begin == NULL || buf == NULL || cb->end == NULL) {
        return 0u;
    }
    uint8_t *dst = (uint8_t *)begin;
    const uint32_t tail = (uint32_t)(cb->end - dst);
    if (tail >= len) {
        memcpy(dst, buf, len);
    } else {
        memcpy(dst, buf, tail);
        memcpy(cb->begin, (const uint8_t *)buf + tail, len - tail);
    }
    return len;
}

uint32_t phon_r0b_cbuf_read_goback_locked(phon_r0b_cbuf_t *cb, uint32_t len)
{
    if (cb == NULL || (cb->data_len + len) > cb->total_len) {
        return 0u;
    }
    if (cb->read_ptr >= cb->begin + len) {
        cb->read_ptr -= len;
    } else {
        const uint32_t deficit = len - (uint32_t)(cb->read_ptr - cb->begin);
        cb->read_ptr = cb->end - deficit;
    }
    cb->tmp_len  += len;
    cb->data_len += len;
    return len;
}

uint32_t phon_r0b_cbuf_read_alloc_len_locked(phon_r0b_cbuf_t *cb, void *buf, uint32_t len)
{
    if (cb == NULL || cb->begin == NULL || cb->end == NULL) {
        return 0u;
    }
    if (cb->read_ptr >= cb->end) {
        cb->read_ptr = cb->begin;
    }
    const uint32_t read_len = (cb->data_len < len) ? cb->data_len : len;
    if (read_len == 0u) {
        return 0u;
    }
    const uint32_t tail = (uint32_t)(cb->end - cb->read_ptr);
    if (tail >= read_len) {
        if (buf != NULL) {
            memcpy(buf, cb->read_ptr, read_len);
        }
    } else {
        if (buf != NULL) {
            memcpy(buf, cb->read_ptr, tail);
            memcpy((uint8_t *)buf + tail, cb->begin, read_len - tail);
        }
    }
    return read_len;
}

void phon_r0b_cbuf_read_alloc_len_updata_locked(phon_r0b_cbuf_t *cb, uint32_t len)
{
    if (cb == NULL || cb->begin == NULL || cb->end == NULL) {
        return;
    }
    cb->read_ptr += len;
    if (cb->read_ptr >= cb->end) {
        cb->read_ptr = cb->begin + (size_t)(cb->read_ptr - cb->end);
    }
    cb->data_len -= len;
    cb->tmp_len   = cb->data_len;
}

void *phon_r0b_cbuf_get_writeptr_locked(phon_r0b_cbuf_t *cb)
{
    if (cb == NULL) {
        return NULL;
    }
    if (cb->write_ptr >= cb->end) {
        cb->write_ptr = cb->begin;
    }
    return cb->write_ptr;
}

void *phon_r0b_cbuf_get_readptr_locked(phon_r0b_cbuf_t *cb)
{
    if (cb == NULL) {
        return NULL;
    }
    if (cb->read_ptr >= cb->end) {
        cb->read_ptr = cb->begin;
    }
    return cb->read_ptr;
}

uint32_t phon_r0b_cbuf_get_data_size(const phon_r0b_cbuf_t *cb)
{
    return (cb != NULL) ? cb->data_len : 0u;
}
