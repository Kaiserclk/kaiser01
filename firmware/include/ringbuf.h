/**
 * @file ringbuf.h
 * @brief 单生产者/单消费者 无锁环形缓冲(中断与主循环之间传递数据)
 */
#ifndef RINGBUF_H
#define RINGBUF_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t *buf;
    uint16_t size;      /* 必须是 2 的幂 */
    volatile uint16_t head;   /* 写指针(中断) */
    volatile uint16_t tail;   /* 读指针(主循环) */
} ringbuf_t;

void     rb_init(ringbuf_t *rb, uint8_t *storage, uint16_t size);
void     rb_reset(ringbuf_t *rb);
uint16_t rb_count(const ringbuf_t *rb);
uint16_t rb_space(const ringbuf_t *rb);
bool     rb_put(ringbuf_t *rb, uint8_t byte);
bool     rb_get(ringbuf_t *rb, uint8_t *byte);
uint16_t rb_write(ringbuf_t *rb, const uint8_t *data, uint16_t len);
uint16_t rb_read(ringbuf_t *rb, uint8_t *data, uint16_t len);

#endif /* RINGBUF_H */