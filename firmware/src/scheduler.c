/**
 * @file scheduler.c
 * @brief 时间基座(FreeRTOS 版): sched_ms 走 HAL 时基, sched_us 走 DWT 周期计数
 *
 * 以前这里是个 1 ms 的裸机节拍器(sched_init 里直接配 SysTick)。改用 FreeRTOS 后:
 *   - SysTick 归内核, 不能再被 HAL_SYSTICK_Config 抢走, 所以 sched_init 不再碰它;
 *   - HAL 的 uwTick 改由 TIM7 的 1 kHz 中断推进(见 board.c 的 HAL_InitTick);
 *     这个中断同时也是电机速度环, 所以 sched_ms() 的精度始终是 1 ms。
 *
 * 保留这套 API 是为了不惊动 app_servo / app_safety / app_comm 里已有的调用;
 * 中断上下文里也能安全调用(只是读一个 volatile 变量)。
 */
#include "scheduler.h"
#include "board.h"

static uint32_t s_prof_start;

/* DWT 周期计数器, 用于微秒级计时/性能分析 */
void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t dwt_cycles(void)
{
    return DWT->CYCCNT;
}

void sched_init(void)
{
    dwt_init();
    SystemCoreClockUpdate();
}

uint32_t sched_ms(void)
{
    return HAL_GetTick();
}

uint32_t sched_us(void)
{
    /* CYCCNT 在 168 MHz 下 25.6 s 溢出一次, 只用于短时间测量 */
    return dwt_cycles() / (SystemCoreClock / 1000000U);
}

/* 兼容旧接口: FreeRTOS 版本里周期调度由各任务自己负责, 这两个成了空实现 */
void sched_tick_isr(void)
{
}

bool sched_due(task_timer_t *t, uint32_t period_ms)
{
    uint32_t now = sched_ms();
    if (t->period != period_ms) {
        t->period = period_ms;
        t->next = now;
    }
    if ((int32_t)(now - t->next) >= 0) {
        t->next += period_ms;
        if ((int32_t)(now - t->next) > (int32_t)period_ms) {
            t->next = now + period_ms;
        }
        return true;
    }
    return false;
}

void sched_prof_begin(void)
{
    s_prof_start = dwt_cycles();
}

void sched_prof_end(sched_prof_t *p)
{
    uint32_t d = dwt_cycles() - s_prof_start;
    uint32_t us = d / (SystemCoreClock / 1000000U);
    p->last_us = us;
    if (us > p->max_us) {
        p->max_us = us;
    }
}