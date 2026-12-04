/**
 * @file app_tasks.h
 * @brief FreeRTOS 任务划分
 *
 * 优先级(数字越大越高, 上限 configMAX_PRIORITIES-1 = 7):
 *
 *   任务            优先级  周期      职责
 *   --------------  ------  --------  ----------------------------------------
 *   TIM7 中断       硬件 1  1 kHz     电机速度环 PID + HAL 时基(不是任务)
 *   task_control      5     200 Hz     IMU 采样 / 麦轮解算 / 里程计 / 流式上报
 *   task_comm         4     事件+1 ms  协议解析、应答、舵机异步结果回帧
 *   task_servo        3     1 kHz      总线舵机状态机 + 机械臂关节层
 *   task_safety       3     50 Hz      安全监控、LED、任务心跳检查、喂狗
 *   task_ui           1     50 Hz      电池 / OLED 分页刷新
 *   task_idle         0     空闲       FreeRTOS 自带
 *
 * 为什么电机环留在中断里而不做成任务:
 *   任务是可抢占的, 任何临界区/更高优先级任务都会给控制周期加抖动; 而速度环
 *   需要严格的 1 kHz。所以它保持在"优先级高于 configMAX_SYSCALL"的中断里,
 *   连 FreeRTOS 关中断都屏蔽不了它。
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/** 创建所有任务并启动调度器(正常不返回) */
void app_tasks_start(void);

/** 供 UART 中断用: 通信任务句柄; 为 NULL 表示调度器还没启动 */
extern TaskHandle_t g_comm_task_handle;

/* 心跳索引 */
enum {
    BEAT_CONTROL = 0,
    BEAT_COMM,
    BEAT_SERVO,
    BEAT_SAFETY,
    BEAT_UI,
    BEAT_COUNT,
};

/** 各任务心跳计数(每次循环 +1), 用于存活检查 */
uint32_t app_tasks_heartbeat(uint8_t idx);

/**
 * 把任务运行状态写进 payload(给 0x05 GET_TASKS 用):
 *   u8 status(0=OK), u8 n, 然后 n 组 { char[8] name, u16 剩余栈(字), u8 状态 }
 * @return 写入的字节数
 */
uint8_t app_tasks_snapshot(uint8_t *buf, uint8_t max_len);

#endif /* APP_TASKS_H */