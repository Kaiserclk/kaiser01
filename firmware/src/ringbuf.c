/**
 * @file ringbuf.c
 */
#include "ringbuf.h"

void rb_init(ringbuf_t *rb, uint8_t *storage, uint16_t size)
{
    rb->buf = storage;
    rb->size = size;
    rb->head = 0;
    rb->tail = 0;
}

void rb_reset(ringbuf_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
}

uint16_t rb_count(const ringbuf_t *rb)
{
    return (uint16_t)((rb->head - rb->tail) & (rb->size - 1U));
}

uint16_t rb_space(const ringbuf_t *rb)
{
    return (uint16_t)(rb->size - 1U - rb_count(rb));
}

bool rb_put(ringbuf_t *rb, uint8_t byte)
{
    uint16_t next = (uint16_t)((rb->head + 1U) & (rb->size - 1U));
    if (next == rb->tail) {
        return false;   /* full */
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return true;
}

bool rb_get(ringbuf_t *rb, uint8_t *byte)
{
    if (rb->head == rb->tail) {
        return false;
    }
    *byte = rb->buf[rb->tail];
    rb->tail = (uint16_t)((rb->tail + 1U) & (rb->size - 1U));
    return true;
}

uint16_t rb_write(ringbuf_t *rb, const uint8_t *data, uint16_t len)
{
    uint16_t n = 0;
    while (n < len && rb_put(rb, data[n])) {
        n++;
    }
    return n;
}

uint16_t rb_read(ringbuf_t *rb, uint8_t *data, uint16_t len)
{
    uint16_t n = 0;
    while (n < len && rb_get(rb, &data[n])) {
        n++;
    }
    return n;
}