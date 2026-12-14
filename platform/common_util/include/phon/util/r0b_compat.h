#ifndef PHON_UTIL_R0B_COMPAT_H
#define PHON_UTIL_R0B_COMPAT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Portable SDK-compatible cbuffer layout (lock_slot mirrors spinlock_t on br50) */
typedef struct {
    uint8_t *begin;
    uint8_t *end;
    uint8_t *read_ptr;
    uint8_t *write_ptr;
    uint8_t *tmp_ptr;
    uint32_t tmp_len;
    uint32_t data_len;
    uint32_t total_len;
    uint32_t lock_slot;
} phon_r0b_cbuf_t;

/* ascii.a clean-room equivalents */
uint32_t phon_r0b_djb_hash(const void *data, int len);
void     phon_r0b_ascii_to_lower(void *buf, uint32_t len);
void     phon_r0b_ascii_to_upper(void *buf, uint32_t len);
uint32_t phon_r0b_ascii_strcmp(const char *src, const char *dst, uint32_t len);
int      phon_r0b_ascii_strcmp_nocase(const char *src, const char *dst, int len);
int      phon_r0b_ascii_strcmp_nocase_all(const char *src, const char *dst, int len);
void     phon_r0b_ascii_int_to_str(void *p_str, uint32_t int_num, uint32_t str_len, uint32_t buf_len);
uint32_t phon_r0b_ascii_str_to_int(const void *p_str, uint32_t *out_val, uint32_t str_len);
uint32_t phon_r0b_ascii_str_to_hex(const char *p_str);
uint32_t phon_r0b_ascii_strlen(const void *str, uint32_t max_len);
uint32_t phon_r0b_ascii_wstrlen(const void *str, uint32_t max_len);

/* math_fast_func.a clean-room single-precision equivalents */
float phon_r0b_db_to_mag(float db);
float phon_r0b_log10f(float x);

/* lib_gain_mix.a clean-room float/fixed-width channel gain helpers */
void phon_r0b_gain_process_16(const int16_t *in, int16_t *out, float gain,
                             int channels, int in_inc, int out_inc, int frames);
void phon_r0b_gain_process_32(const int32_t *in, int32_t *out, float gain,
                             int channels, int in_inc, int out_inc, int frames);
void phon_r0b_split_gain_process_16(const int16_t *in, int16_t *out, const float *gains,
                                   int channels, int in_inc, int out_inc, int frames);
void phon_r0b_split_gain_process_32(const int32_t *in, int32_t *out, const float *gains,
                                   int channels, int in_inc, int out_inc, int frames);

/* cbuf.a unlocked core operations (br50 wrapper takes spin_lock around each) */
void     phon_r0b_cbuf_init(phon_r0b_cbuf_t *cb, void *buf, uint32_t size);
void     phon_r0b_cbuf_clear_locked(phon_r0b_cbuf_t *cb);
uint32_t phon_r0b_cbuf_read_locked(phon_r0b_cbuf_t *cb, void *buf, uint32_t len);
uint32_t phon_r0b_cbuf_write_locked(phon_r0b_cbuf_t *cb, const void *buf, uint32_t len);
uint32_t phon_r0b_cbuf_is_write_able(const phon_r0b_cbuf_t *cb, uint32_t len);
void    *phon_r0b_cbuf_write_alloc_locked(phon_r0b_cbuf_t *cb, uint32_t *len);
void     phon_r0b_cbuf_write_updata_locked(phon_r0b_cbuf_t *cb, uint32_t len);
void    *phon_r0b_cbuf_read_alloc_locked(phon_r0b_cbuf_t *cb, uint32_t *len);
void     phon_r0b_cbuf_read_updata_locked(phon_r0b_cbuf_t *cb, uint32_t len);
uint32_t phon_r0b_cbuf_prewrite_locked(phon_r0b_cbuf_t *cb, const void *buf, uint32_t len);
void     phon_r0b_cbuf_updata_prewrite_locked(phon_r0b_cbuf_t *cb);
void     phon_r0b_cbuf_discard_prewrite_locked(phon_r0b_cbuf_t *cb);
uint32_t phon_r0b_cbuf_rewrite_locked(const phon_r0b_cbuf_t *cb, void *begin, const void *buf, uint32_t len);
uint32_t phon_r0b_cbuf_read_goback_locked(phon_r0b_cbuf_t *cb, uint32_t len);
uint32_t phon_r0b_cbuf_read_alloc_len_locked(phon_r0b_cbuf_t *cb, void *buf, uint32_t len);
void     phon_r0b_cbuf_read_alloc_len_updata_locked(phon_r0b_cbuf_t *cb, uint32_t len);
void    *phon_r0b_cbuf_get_writeptr_locked(phon_r0b_cbuf_t *cb);
void    *phon_r0b_cbuf_get_readptr_locked(phon_r0b_cbuf_t *cb);
uint32_t phon_r0b_cbuf_get_data_size(const phon_r0b_cbuf_t *cb);

#ifdef __cplusplus
}
#endif

#endif
