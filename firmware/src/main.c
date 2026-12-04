/**
 * @file main.c
 * @brief 入口: 初始化 + 启动 FreeRTOS 调度器
 *
 * 时序分配(详见 app_tasks.h):
 *   1 kHz  TIM7 中断 : 电机速度环 PID + 编码器采样 + HAL 毫秒时基
 *   200 Hz task_control : IMU 采样 / 运动学解算 / 里程计 / 流式上报
 *   事件   task_comm    : 协议解析 + 应答 + 舵机异步结果回帧
 *   1 kHz  task_servo   : 总线舵机状态机 + 机械臂关节层
 *    50 Hz task_safety  : 安全监控 / LED / 任务心跳检查 / 喂狗
 *    50 Hz task_ui      : 电池采样 / OLED 分页刷新
 *
 * 初始化顺序不能随便动: 电机 PWM+编码器必须早于 PID 中断打开, 否则速度环会
 * 在定时器还没配置好的时候去读写 CCR。
 */
#include "board.h"
#include "config.h"
#include "app.h"
#include "app_arm.h"
#include "app_tasks.h"
#include "bsp_uart.h"
#include "bsp_motor.h"
#include "scheduler.h"

int main(void)
{
    board_init();            /* HAL + 时钟 + TIM7(HAL 时基) + 各外设 */
    board_boot_info_init();  /* 开机计数 + 复位原因(0x84 上报给上位机) */
    sched_init();
    bsp_uart_init();
    log_init();

    bsp_motor_init();        /* PWM + 编码器 */
    app_motor_init();
    board_motor_isr_enable(1);   /* 到这里才允许 1 kHz 速度环动起来 */

    bsp_adc_init();
    app_chassis_init();
    app_imu_init();
    app_servo_init();
    app_arm_init();
    app_comm_init();
    app_safety_init();
    app_ui_init();           /* 含 LCD 初始化, 约 300 ms */
    app_led_set_mode(4);     /* 心跳灯 */

    log_printf("[boot] init complete, FreeRTOS %s\r\n", tskKERNEL_VERSION_NUMBER);
    log_printf("[boot] imu=%s, lcd=%s, batt=%u mV\r\n",
               app_imu_ok() ? "OK" : "FAIL",
               app_oled_ok() ? "OK" : "FAIL",
               app_battery_mv());

    app_buzzer_tone(3000, 60);   /* 上电提示音 */

    board_iwdg_init();
    app_tasks_start();           /* 创建任务 + vTaskStartScheduler(), 不返回 */

    for (;;) {
    }
}