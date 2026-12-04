/**
 * @file app.h
 * @brief 应用层接口(电机 / 底盘 / IMU / 舵机 / 通信 / 界面 / 安全)
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"   /* FLAG_xxx / SERVO_READ_xxx */

/* ============================ 电机(速度闭环) ============================ */
void  app_motor_init(void);
void  app_motor_tick_isr(void);              /* 1 kHz, SysTick 里调用 */
void  app_motor_enable(bool en);
bool  app_motor_is_enabled(void);
void  app_motor_estop(void);
void  app_motor_set_wheel_target_rps(uint8_t idx, float rps);
void  app_motor_set_wheel_target_mm_s(uint8_t idx, float mm_s);
void  app_motor_set_open_duty(uint8_t idx, float duty);   /* 开环, 调试 */
void  app_motor_disable_open_loop(void);
float app_motor_get_rps(uint8_t idx);
float app_motor_get_mm_s(uint8_t idx);
float app_motor_get_duty(uint8_t idx);
/** 原子快照: 4 轮累计编码器计数 + 当前速度(mm/s), 用于 0x84 上报 */
void  app_motor_snapshot(int32_t ticks[4], float mm_s[4]);
void  app_motor_set_pid(float kp, float ki, float kd);
void  app_motor_get_pid(float *kp, float *ki, float *kd);
bool  app_motor_output_allowed(void);
bool  app_motor_runaway_detected(void);   /* 编码器极性反了导致的飞车 */
void  app_motor_clear_runaway(void);

/* ============================ 底盘(麦轮) ============================ */
void  app_chassis_init(void);
void  app_chassis_set_velocity(float vx_mm_s, float vy_mm_s, float wz_mrad_s);
void  app_chassis_update(void);              /* 200 Hz */
void  app_chassis_stop(void);
void  app_chassis_get_pose(float *x_mm, float *y_mm, float *yaw_rad);
void  app_chassis_get_velocity(float *vx_mm_s, float *vy_mm_s, float *wz_mrad_s);
void  app_chassis_reset_odom(void);

/* ============================ IMU ============================ */
void  app_imu_init(void);
bool  app_imu_update(void);                  /* 200 Hz, 返回是否拿到新数据 */
bool  app_imu_ok(void);
void  app_imu_get_gyro(float *gx, float *gy, float *gz);
void  app_imu_get_accel(float *ax, float *ay, float *az);
void  app_imu_start_calibration(void);
/* DMP 四元数接口 */
bool  app_imu_dmp_ok(void);
void  app_imu_get_quat(float q[4]);
uint32_t app_imu_dmp_bad_norm(void);
float app_imu_gravity_dot(void);
void  app_imu_quat_info(uint8_t *order, uint32_t *samples, float *score0, float *score1);
/* 标定诊断: 写入的偏移 / 芯片回读的偏移 / 本轮测得的零偏(dps) */
void  app_imu_cal_info(int16_t written[3], int16_t readback[3], float bias[3]);
bool  app_imu_is_calibrated(void);

/* ============================ 总线舵机 ============================ */
typedef enum {
    SERVO_JOB_MOVE = 0,
    SERVO_JOB_TORQUE,
    SERVO_JOB_READ,
    SERVO_JOB_MOVE_WAIT,    /* cmd 7: 预设目标/时长, 不立即动 */
    SERVO_JOB_START_ALL,    /* cmd 11: 广播启动所有预设 */
    SERVO_JOB_STOP_ALL,     /* cmd 12: 广播立即停止 */
} servo_job_type_t;

void  app_servo_init(void);
void  app_servo_poll(void);                  /* 1 ms */
bool  app_servo_busy(void);
/** 队列还能放多少 job(供多关节预设+启动原子预留) */
uint8_t app_servo_queue_space(void);
/** 开始一批"预设+启动": 清掉上一批的发送失败标志 */
void  app_servo_sync_begin(void);
int   app_servo_queue_move(uint8_t id, uint16_t pos, uint16_t time_ms);
/** cmd 7: 只预设, 不动作; 必须再 app_servo_queue_start_all() 才启动 */
int   app_servo_queue_move_wait(uint8_t id, uint16_t pos, uint16_t time_ms);
/** cmd 11: 广播 254, 启动所有舵机的预设 */
int   app_servo_queue_start_all(void);
/** cmd 11: 只启动指定 ID(调试用; 254 = 广播) */
int   app_servo_queue_start(uint8_t id);
/** cmd 12: 广播 254, 所有舵机立即停在当前角度 */
int   app_servo_queue_stop_all(void);
int   app_servo_queue_move_multi(uint8_t n, const uint8_t *ids, const uint16_t *pos, const uint16_t *times);
int   app_servo_queue_read(uint8_t id, uint8_t what, uint8_t seq);
/** internal=true: 固件内部使用(后台扫描), 结果不回 0x42 帧 */
int   app_servo_queue_read_ex(uint8_t id, uint8_t what, uint8_t seq, bool internal);
int   app_servo_queue_torque(uint8_t id, bool on);
/** 取走一条读结果, 供通信层回复 */
bool  app_servo_take_result(uint8_t *id, uint8_t *what, int16_t *value, uint8_t *seq,
                            bool *ok, bool *internal);
/** 缓存最近一次读到的位置(用于界面显示) */
bool  app_servo_last_pos(uint8_t id, int16_t *pos);

/* ============================ 通信 ============================ */
void  app_comm_init(void);
void  app_comm_poll(void);                   /* 主循环里一直调用 */
void  app_comm_stream_tick(void);            /* 200 Hz 触发, 内部按配置限流 */
uint32_t app_comm_get_flags(void);
void  app_comm_note_host_activity(void);
uint32_t app_comm_stats(uint32_t *crc_err, uint32_t *tx);

/* ============================ 界面 ============================ */
void  app_ui_init(void);
void  app_ui_update(void);                   /* 5 Hz */
void  app_ui_flush_poll(void);               /* 主循环: 每轮送一页 */
void  app_ui_set_page(uint8_t page);
uint8_t app_ui_get_page(void);
/* 上位机 IP(由 0x13 写入), 显示在 OLED 首页; 空串表示还没收到 */
void  app_ui_set_host_ip(const char *ip);
const char *app_ui_host_ip(void);

/* ============================ 安全 ============================ */
void  app_safety_init(void);
void  app_safety_update(void);               /* 50 Hz */
void  app_safety_estop(void);
void  app_safety_clear_fault(void);
bool  app_safety_estop_active(void);
void  app_safety_note_host_frame(void);
void  app_safety_set_timeout(uint16_t ms);
void  app_safety_on_enable(void);
uint32_t app_safety_get_flags(void);

/* ============================ 系统状态 ============================ */
uint16_t app_battery_mv(void);
uint8_t  app_battery_percent(void);
int8_t   app_battery_supply_is_pack(void);   /* -1 未判定 / 0 5V 供电 / 1 3S 电池组 */
void     app_battery_update(void);           /* 10 Hz */
void     app_buzzer_tone(uint16_t freq_hz, uint16_t duration_ms);
void     app_buzzer_off(void);
void     app_led_set_mode(uint8_t mode);
void     app_led_set(bool on);
void     app_led_poll(uint32_t now_ms);
bool     app_key_pressed(uint8_t idx);
bool     app_motor_enable_switch_closed(void);
bool     app_oled_ok(void);
void     bsp_adc_init(void);

/* 总线舵机: 由 bsp_uart 的 TC 回调驱动 */
void     app_servo_register_callbacks(void);

#endif /* APP_H */