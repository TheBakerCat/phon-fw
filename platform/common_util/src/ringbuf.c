/*
 * Portable pure-C11 fixed-storage byte ring buffer.
 */

#include "s40/util/ringbuf.h"

#include <string.h>

bool s40_ringbuf_init(s40_ringbuf_t *rb, uint8_t *storage, size_t capacity)
{
    if (rb == NULL || storage == NULL || capacity == 0u) {
        return false;
    }
    rb->storage  = storage;
    rb->capacity = capacity;
    rb->head     = 0u;
    rb->tail     = 0u;
    rb->count    = 0u;
    return true;
}

void s40_ringbuf_reset(s40_ringbuf_t *rb)
{
    if (rb == NULL) {
        return;
    }
    rb->head  = 0u;
    rb->tail  = 0u;
    rb->count = 0u;
}

size_t s40_ringbuf_used(const s40_ringbuf_t *rb)
{
    return (rb != NULL) ? rb->count : 0u;
}

size_t s40_ringbuf_free(const s40_ringbuf_t *rb)
{
    if (rb == NULL || rb->capacity < rb->count) {
        return 0u;
    }
    return rb->capacity - rb->count;
}

size_t s40_ringbuf_write(s40_ringbuf_t *rb, const uint8_t *data, size_t len)
{
    if (rb == NULL || rb->storage == NULL || data == NULL || len == 0u) {
        return 0u;
    }
    const size_t space = s40_ringbuf_free(rb);
    const size_t n     = (len < space) ? len : space;
    if (n == 0u) {
        return 0u;
    }

    const size_t first = rb->capacity - rb->head;
    if (n <= first) {
        memcpy(&rb->storage[rb->head], data, n);
    } else {
        memcpy(&rb->storage[rb->head], data, first);
        memcpy(&rb->storage[0], data + first, n - first);
    }

    rb->head  = (rb->head + n) % rb->capacity;
    rb->count += n;
    return n;
}

size_t s40_ringbuf_peek(const s40_ringbuf_t *rb, uint8_t *out, size_t max_len)
{
    if (rb == NULL || rb->storage == NULL || out == NULL || max_len == 0u || rb->count == 0u) {
        return 0u;
    }
    const size_t n     = (max_len < rb->count) ? max_len : rb->count;
    const size_t first = rb->capacity - rb->tail;
    if (n <= first) {
        memcpy(out, &rb->storage[rb->tail], n);
    } else {
        memcpy(out, &rb->storage[rb->tail], first);
        memcpy(out + first, &rb->storage[0], n - first);
    }
    return n;
}

size_t s40_ringbuf_discard(s40_ringbuf_t *rb, size_t len)
{
    if (rb == NULL || rb->capacity == 0u || len == 0u || rb->count == 0u) {
        return 0u;
    }
    const size_t n = (len < rb->count) ? len : rb->count;
    rb->tail  = (rb->tail + n) % rb->capacity;
    rb->count -= n;
    return n;
}

size_t s40_ringbuf_read(s40_ringbuf_t *rb, uint8_t *out, size_t max_len)
{
    const size_t n = s40_ringbuf_peek(rb, out, max_len);
    if (n > 0u) {
        (void)s40_ringbuf_discard(rb, n);
    }
    return n;
}
