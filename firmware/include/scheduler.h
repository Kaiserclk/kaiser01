/**
 * @file scheduler.h
 * @brief 极简合作式调度器: 1 ms SysTick 计数 + 周期任务判定
 *
 * 不使用 RTOS: 所有任务都是"到点执行、不阻塞"的短函数。
 * 电机 PID 放在 SysTick 中断里(1 kHz), 保证时序不被显示/串口影响。
 */
#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t period;
    uint32_t next;
} task_timer_t;

void     sched_init(void);
uint32_t sched_ms(void);
uint32_t sched_us(void);

/** 1 ms 中断里调用, 由 SysTick_Handler 触发 */
void     sched_tick_isr(void);

/** 判断是否到点, 到点则自动顺延到下一个周期。首次调用立即返回 true */
bool     sched_due(task_timer_t *t, uint32_t period_ms);

/** 记录周期任务的最大执行时间, 用于性能分析 */
typedef struct {
    const char *name;
    uint32_t   max_us;
    uint32_t   last_us;
} sched_prof_t;

void     sched_prof_begin(void);
void     sched_prof_end(sched_prof_t *p);

#endif /* SCHEDULER_H */