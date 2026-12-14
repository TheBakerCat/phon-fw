#ifndef S40_UTIL_RINGBUF_H
#define S40_UTIL_RINGBUF_H

/*
 * Portable pure-C11 fixed-storage byte ring buffer (caller-owned backing array).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t *storage;
    size_t   capacity;
    size_t   head;
    size_t   tail;
    size_t   count;
} s40_ringbuf_t;

bool   s40_ringbuf_init(s40_ringbuf_t *rb, uint8_t *storage, size_t capacity);
void   s40_ringbuf_reset(s40_ringbuf_t *rb);
size_t s40_ringbuf_used(const s40_ringbuf_t *rb);
size_t s40_ringbuf_free(const s40_ringbuf_t *rb);
size_t s40_ringbuf_write(s40_ringbuf_t *rb, const uint8_t *data, size_t len);
size_t s40_ringbuf_read(s40_ringbuf_t *rb, uint8_t *out, size_t max_len);
size_t s40_ringbuf_peek(const s40_ringbuf_t *rb, uint8_t *out, size_t max_len);
size_t s40_ringbuf_discard(s40_ringbuf_t *rb, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* S40_UTIL_RINGBUF_H */
