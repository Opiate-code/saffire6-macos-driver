#ifndef SAFFIRE_RING_BUFFER_H
#define SAFFIRE_RING_BUFFER_H

#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/*
 * Lock-free Single-Producer Single-Consumer (SPSC) ring buffer for float samples.
 * Capacity in floats MUST be a power of two.
 */
typedef struct {
    float *data;
    uint32_t capacity;      /* in float samples (power of 2) */
    uint32_t mask;          /* capacity - 1 */
    _Atomic uint32_t write_idx;
    _Atomic uint32_t read_idx;
} SaffireRingBuffer;

static inline int saffire_rb_init(SaffireRingBuffer *rb, uint32_t capacity_pow2) {
    if (!rb || capacity_pow2 == 0 || (capacity_pow2 & (capacity_pow2 - 1)) != 0) {
        return -1;
    }
    rb->data = (float *)calloc(capacity_pow2, sizeof(float));
    if (!rb->data) {
        return -1;
    }
    rb->capacity = capacity_pow2;
    rb->mask = capacity_pow2 - 1;
    atomic_init(&rb->write_idx, 0);
    atomic_init(&rb->read_idx, 0);
    return 0;
}

static inline void saffire_rb_destroy(SaffireRingBuffer *rb) {
    if (rb && rb->data) {
        free(rb->data);
        rb->data = NULL;
    }
}

static inline void saffire_rb_reset(SaffireRingBuffer *rb) {
    atomic_store_explicit(&rb->read_idx, 0, memory_order_relaxed);
    atomic_store_explicit(&rb->write_idx, 0, memory_order_release);
}

static inline uint32_t saffire_rb_available_read(const SaffireRingBuffer *rb) {
    uint32_t w = atomic_load_explicit(&rb->write_idx, memory_order_acquire);
    uint32_t r = atomic_load_explicit(&rb->read_idx, memory_order_relaxed);
    return w - r;
}

static inline uint32_t saffire_rb_available_write(const SaffireRingBuffer *rb) {
    uint32_t w = atomic_load_explicit(&rb->write_idx, memory_order_relaxed);
    uint32_t r = atomic_load_explicit(&rb->read_idx, memory_order_acquire);
    return rb->capacity - (w - r);
}

static inline uint32_t saffire_rb_write(SaffireRingBuffer *rb, const float *src, uint32_t count) {
    uint32_t w = atomic_load_explicit(&rb->write_idx, memory_order_relaxed);
    uint32_t r = atomic_load_explicit(&rb->read_idx, memory_order_acquire);
    uint32_t avail = rb->capacity - (w - r);
    if (count > avail) {
        count = avail;
    }
    if (count == 0) {
        return 0;
    }

    uint32_t idx = w & rb->mask;
    uint32_t first = rb->capacity - idx;
    if (first > count) {
        first = count;
    }
    memcpy(rb->data + idx, src, first * sizeof(float));
    if (count > first) {
        memcpy(rb->data, src + first, (count - first) * sizeof(float));
    }

    atomic_store_explicit(&rb->write_idx, w + count, memory_order_release);
    return count;
}

static inline uint32_t saffire_rb_read(SaffireRingBuffer *rb, float *dst, uint32_t count) {
    uint32_t w = atomic_load_explicit(&rb->write_idx, memory_order_acquire);
    uint32_t r = atomic_load_explicit(&rb->read_idx, memory_order_relaxed);
    uint32_t avail = w - r;
    if (count > avail) {
        count = avail;
    }
    if (count == 0) {
        return 0;
    }

    uint32_t idx = r & rb->mask;
    uint32_t first = rb->capacity - idx;
    if (first > count) {
        first = count;
    }
    memcpy(dst, rb->data + idx, first * sizeof(float));
    if (count > first) {
        memcpy(dst + first, rb->data, (count - first) * sizeof(float));
    }

    atomic_store_explicit(&rb->read_idx, r + count, memory_order_release);
    return count;
}

#endif /* SAFFIRE_RING_BUFFER_H */
