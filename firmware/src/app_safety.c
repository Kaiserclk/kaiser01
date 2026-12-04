/**
 * @file app_safety.c
 * @brief 安全层: 通信超时保护 / 急停 / 故障标志
 *
 * 规则:
 *  - 上电即使能电机(无需上位机先发使能指令); 收到首个主机帧后布防通信超时:
 *    若 SAFETY_MOTOR_TIMEOUT_MS 内没有再收到任何有效协议帧, 自动停车并清使能
 *    (防止上位机崩溃/线掉了之后小车继续跑)。首帧前不计时, 避免上位机开机慢误触发。
 *    2026-12-03: SAFETY_COMM_WATCHDOG_ENABLED=0, 此看门狗整体禁用(config.h 可恢复)。
 *  - 急停: 立即断开 PWM 输出, 必须 CLEAR_FAULT 才能再次使能
 *  - 低压停车/低压告警已取消: 电池电压只上报, 不再影响电机输出
 *    (2026-11-22 按用户要求去掉; 之前它与通信超时共用 s_comm_fault,
 *     会把低压停车误报成 FLAG_COMM_TIMEOUT)
 */
#include "config.h"
#include "app.h"
#include "scheduler.h"
#include "board.h"

static uint32_t s_host_last_ms;
#if SAFETY_COMM_WATCHDOG_ENABLED
static uint32_t s_timeout_ms = SAFETY_MOTOR_TIMEOUT_MS;
#else
/* 看门狗禁用: s_timeout_ms 恒 0(编译期), 超时分支被整体优化掉; 上位机的
 * set_timeout 请求也会被忽略 —— 电机不再因串口断链/主机停发而自动关闭。 */
#define s_timeout_ms 0
#endif
static bool     s_estop;
static bool     s_comm_fault;
static bool     s_runaway_fault;
static bool     s_runaway_logged;
static bool     s_host_seen;      /* 收到过主机帧才布防通信超时(避免开机竞态) */

void app_safety_init(void)
{
    s_host_last_ms = sched_ms();
#if SAFETY_COMM_WATCHDOG_ENABLED
    s_timeout_ms = SAFETY_MOTOR_TIMEOUT_MS;
#endif
    s_estop = false;
    s_comm_fault = false;
    s_runaway_fault = false;
    s_runaway_logged = false;
    s_host_seen = false;
    app_motor_enable(true);       /* 上电即使能, 运动不再需要先发使能指令 */
}

void app_safety_note_host_frame(void)
{
    s_host_seen = true;
    s_host_last_ms = sched_ms();
    /* 注意: 这里不清 s_comm_fault。超时属于已经发生的故障, 要锁存,
     * 由上位机显式 CLEAR_FAULT 或重新 ENABLE 电机时才清除。 */
}

void app_safety_set_timeout(uint16_t ms)
{
#if SAFETY_COMM_WATCHDOG_ENABLED
    s_timeout_ms = (ms == 0) ? 0 : ms;
#else
    (void)ms;   /* 看门狗已禁用: 忽略上位机设置 */
#endif
}

void app_safety_estop(void)
{
    s_estop = true;
    app_motor_estop();
    app_chassis_stop();
    log_printf("[safety] EMERGENCY STOP\r\n");
}

void app_safety_on_enable(void)
{
    /* 重新使能电机时允许复位超时故障(急停需单独清除) */
    s_comm_fault = false;
    s_host_last_ms = sched_ms();
}

void app_safety_clear_fault(void)
{
    s_estop = false;
    s_comm_fault = false;
    s_runaway_fault = false;
    s_runaway_logged = false;
    app_motor_clear_runaway();
    s_host_last_ms = sched_ms();
    log_printf("[safety] faults cleared\r\n");
}

bool app_safety_estop_active(void)
{
    return s_estop;
}

void app_safety_update(void)
{
    uint32_t now = sched_ms();

    /* 通信超时: 仅在收到过主机帧后布防, 避免上位机开机慢于固件时误停车 */
    if (s_timeout_ms > 0 && app_motor_is_enabled() && s_host_seen) {
        if ((uint32_t)(now - s_host_last_ms) > s_timeout_ms) {
            app_motor_estop();
            app_chassis_stop();
            s_comm_fault = true;
            log_printf("[safety] host timeout %lu ms -> motors off\r\n", (unsigned long)s_timeout_ms);
        }
    }

    /* 飞车保护(编码器极性与驱动方向矛盾): 电机层已经自己急停, 这里只负责锁存+上报 */
    if (app_motor_runaway_detected()) {
        s_runaway_fault = true;
        if (!s_runaway_logged) {
            s_runaway_logged = true;
            log_printf("[safety] RUNAWAY: motor duty saturated but encoder reads backwards\r\n");
            log_printf("[safety] -> check MOTOR_ENCODER_INVERT_x matches MOTOR_DIR_INVERT_x\r\n");
        }
    }

    /* 低压停车已取消(2026-11-22): 电池电压只上报(0x11 / 0x82 / OLED), 不再影响电机输出。
     * 原来这里一旦低于 9.8V 就 estop 并置 s_comm_fault, 结果被上位机当成"通信超时"。 */
}

uint32_t app_safety_get_flags(void)
{
    uint32_t f = 0;

    if (app_motor_is_enabled())       f |= FLAG_MOTOR_ENABLED;
    if (s_comm_fault)                 f |= FLAG_MOTOR_FAULT | FLAG_COMM_TIMEOUT;
    if (s_estop)                      f |= FLAG_EMERGENCY;
    if (s_runaway_fault)              f |= FLAG_MOTOR_FAULT;
    if (app_imu_ok())                 f |= FLAG_IMU_OK;
    if (app_imu_is_calibrated())      f |= FLAG_IMU_CALIBRATED;
    if (app_motor_enable_switch_closed()) f |= FLAG_HW_EN_SWITCH;
    /* FLAG_BATT_LOW / FLAG_BATT_CRITICAL 不再置位: 低压停车已取消, 避免上位机误判。
     * 这两位的宏留在 protocol.h 里只为保持位定义兼容, 目前恒为 0。 */
    if (app_oled_ok())                f |= FLAG_LCD_OK;
    if (app_imu_dmp_ok())             f |= FLAG_IMU_DMP;

    return f;
}