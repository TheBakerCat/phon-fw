#ifndef PHON_UTIL_RINGBUF_H
#define PHON_UTIL_RINGBUF_H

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
} phon_ringbuf_t;

bool   phon_ringbuf_init(phon_ringbuf_t *rb, uint8_t *storage, size_t capacity);
void   phon_ringbuf_reset(phon_ringbuf_t *rb);
size_t phon_ringbuf_used(const phon_ringbuf_t *rb);
size_t phon_ringbuf_free(const phon_ringbuf_t *rb);
size_t phon_ringbuf_write(phon_ringbuf_t *rb, const uint8_t *data, size_t len);
size_t phon_ringbuf_read(phon_ringbuf_t *rb, uint8_t *out, size_t max_len);
size_t phon_ringbuf_peek(const phon_ringbuf_t *rb, uint8_t *out, size_t max_len);
size_t phon_ringbuf_discard(phon_ringbuf_t *rb, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PHON_UTIL_RINGBUF_H */
