/**
 * @file FreeRTOSConfig.h
 * @brief FreeRTOS 内核配置 (STM32F407VET6 / Cortex-M4F / 168 MHz)
 *
 * 关键决定:
 *  - SysTick 交给 FreeRTOS 做 1 kHz 系统节拍; HAL 的 uwTick 改由 TIM7 驱动,
 *    和 1 kHz 电机速度环共用同一个中断(见 board.c 的 HAL_InitTick 覆盖)。
 *  - configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5:
 *    优先级号 0~4 的中断不会被 FreeRTOS 临界区屏蔽, 因此**不能**在里面调 RTOS API。
 *    TIM7(电机环) 故意放在 1 —— 它绝不能因为任何临界区被延迟。
 *  - heap_4: 带合并的首次适配, 适合长期运行、反复创建删除对象的场景。
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*======================= 调度器 =======================*/
#define configUSE_PREEMPTION                       1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION    1   /* Cortex-M4 有 CLZ 指令 */
#define configUSE_TICKLESS_IDLE                    0
#define configCPU_CLOCK_HZ                         (168000000UL)
#define configTICK_RATE_HZ                         ((TickType_t)1000)
#define configMAX_PRIORITIES                       8
#define configMINIMAL_STACK_SIZE                   ((uint16_t)128)
#define configMAX_TASK_NAME_LEN                    12
#define configUSE_16_BIT_TICKS                     0
#define configIDLE_SHOULD_YIELD                    1
#define configUSE_TASK_NOTIFICATIONS               1
#define configUSE_TIME_SLICING                     1
#define configUSE_NEWLIB_REENTRANT                 0
#define configENABLE_BACKWARD_COMPATIBILITY        1
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS    0
#define configSTACK_DEPTH_TYPE                     uint16_t
#define configMESSAGE_BUFFER_LENGTH_TYPE           size_t

/*======================= 内存 =======================*/
#define configSUPPORT_STATIC_ALLOCATION            0
#define configSUPPORT_DYNAMIC_ALLOCATION           1
#define configTOTAL_HEAP_SIZE                      ((size_t)(32 * 1024))
#define configAPPLICATION_ALLOCATED_HEAP           0

/*======================= 同步对象 =======================*/
#define configUSE_MUTEXES                          1
#define configUSE_RECURSIVE_MUTEXES                1
#define configUSE_COUNTING_SEMAPHORES              1
#define configQUEUE_REGISTRY_SIZE                  4
#define configUSE_QUEUE_SETS                       0

/*======================= 钩子 / 检查 =======================*/
#define configUSE_IDLE_HOOK                        0
#define configUSE_TICK_HOOK                        0
#define configUSE_MALLOC_FAILED_HOOK               1
#define configCHECK_FOR_STACK_OVERFLOW             2
#define configUSE_DAEMON_TASK_STARTUP_HOOK         0
#define configUSE_TRACE_FACILITY                   1
#define configUSE_STATS_FORMATTING_FUNCTIONS       0
#define configGENERATE_RUN_TIME_STATS              0

/*======================= 软件定时器 =======================*/
#define configUSE_TIMERS                           1
#define configTIMER_TASK_PRIORITY                  2
#define configTIMER_QUEUE_LENGTH                   8
#define configTIMER_TASK_STACK_DEPTH               192

/*======================= 协程(不用) =======================*/
#define configUSE_CO_ROUTINES                      0
#define configMAX_CO_ROUTINE_PRIORITIES            1

/*======================= 中断优先级 =======================*/
/* STM32F4 用 4 位优先级; HAL 里设的是 NVIC_PRIORITYGROUP_4 (4 位抢占) */
#define configPRIO_BITS                            4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY    15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* CMSIS 里的异常处理函数名(Vector 表已由 startup 文件提供) */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

/*======================= 可选 API =======================*/
#define INCLUDE_vTaskPrioritySet                   1
#define INCLUDE_uxTaskPriorityGet                  1
#define INCLUDE_vTaskDelete                        1
#define INCLUDE_vTaskSuspend                       1
#define INCLUDE_vTaskDelayUntil                    1
#define INCLUDE_vTaskDelay                         1
#define INCLUDE_xTaskGetSchedulerState              1
#define INCLUDE_xTaskGetCurrentTaskHandle          1
#define INCLUDE_uxTaskGetStackHighWaterMark         1
#define INCLUDE_xTaskGetIdleTaskHandle             1
#define INCLUDE_eTaskGetState                      1
#define INCLUDE_xTimerPendFunctionCall             1
#define INCLUDE_xTaskGetHandle                     1
#define INCLUDE_xQueueGetMutexHolder               1

#endif /* FREERTOS_CONFIG_H */