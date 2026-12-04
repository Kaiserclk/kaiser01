/**
 * @file fault.c
 * @brief 硬件故障捕获: 保存 HardFault/MemManage/BusFault/UsageFault 现场
 *
 * 现场保存在 .noinit 段(复位不清零), 复位后仍可读, 便于定位偶发崩溃。
 * 崩溃后 LED 快闪, 不再喂狗 -> 看门狗会复位, 但现场还在。
 */
#include "board.h"
#include "config.h"
#include <string.h>

typedef struct {
    uint32_t magic;
    uint32_t count;
    uint32_t pc;
    uint32_t lr;
    uint32_t psr;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t exc_return;
} fault_info_t;

#define FAULT_MAGIC 0xFA017001U

/* 放到 .noinit 段: 链接脚本保证它不参与启动清零 */
__attribute__((section(".noinit"))) volatile fault_info_t g_fault;

void fault_record(uint32_t *stack, uint32_t exc_return)
{
    g_fault.magic = FAULT_MAGIC;
    g_fault.count++;
    g_fault.exc_return = exc_return;
    g_fault.cfsr  = SCB->CFSR;
    g_fault.hfsr  = SCB->HFSR;
    g_fault.mmfar = SCB->MMFAR;
    g_fault.bfar  = SCB->BFAR;

    if (stack) {
        /* 标准异常栈帧: r0 r1 r2 r3 r12 lr pc xpsr */
        g_fault.pc  = stack[6];
        g_fault.lr  = stack[5];
        g_fault.psr = stack[7];
    }
}

static void fault_spin(void)
{
    /* 快闪, 不再喂狗; 现场已保存, 复位后仍可读 */
    while (1) {
        HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN);
        for (volatile uint32_t i = 0; i < 400000U; i++) {
            __NOP();
        }
    }
}

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile (
        "tst   lr, #4            \n"
        "ite   eq                \n"
        "mrseq r0, msp           \n"
        "mrsne r0, psp           \n"
        "mov   r1, lr            \n"
        "b     hard_fault_c     \n"
    );
}

void hard_fault_c(uint32_t *stack, uint32_t exc_return)
{
    fault_record(stack, exc_return);
    fault_spin();
}

void MemManage_Handler(void)  { fault_record(NULL, 0); fault_spin(); }
void BusFault_Handler(void)   { fault_record(NULL, 0); fault_spin(); }
void UsageFault_Handler(void) { fault_record(NULL, 0); fault_spin(); }

/** 读出上一次崩溃信息(供协议/调试使用) */
const volatile fault_info_t *fault_get(void)
{
    return &g_fault;
}

void fault_clear(void)
{
    memset((void *)&g_fault, 0, sizeof(g_fault));
}
