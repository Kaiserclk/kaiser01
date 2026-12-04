/**
 * @file app_arm.h
 * @brief 机械臂关节层: 角度 <-> 总线舵机原始位置, 限位, 同步插补, 标定存储
 *
 * 这一层跑在 app_servo(总线收发状态机)之上, 只做"关节语义":
 *
 *   关节号(0..ARM_MAX_JOINTS-1)   --cfg-->   总线舵机 ID
 *   关节角度(度)                  --映射-->  原始位置(0..1000)
 *
 * 标定归固件所有: 关节的 raw 量程 / 角度量程存在 Flash 最后一个扇区,
 * 上电自动加载, 用 0x47 ARM_CONFIG 修改后立即持久化。上位机只发角度(0x45)、
 * 读角度(0x46), 不需要再自己维护 zero/min/max。
 *
 * 插补交给舵机自己做: 幻尔协议的 MOVE 指令带 time_ms 参数, 舵机内部按时间
 * 线性插补到位。所以"多关节同步"= 把同一 time_ms 发给所有关节, 不需要在 MCU
 * 里逐点算轨迹 —— 舵机之间也不会出现累积相位差。
 *
 * 后台扫描: task_servo 每 1 ms 推进一次, 按 ARM_SCAN_DEFAULT_HZ 轮流读一个
 * 关节的实际位置(一次只读一个, 不会把总线占死), 结果进缓存; 0x83 直接推缓存。
 */
#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>
#include <stdbool.h>

#define ARM_MAX_JOINTS      8
#define ARM_DEFAULT_JOINTS  6       /* 实测在位: ID 1,2,3,4,5,10 */

/* 默认机械量程: 原始 0..1000 <-> 0..240 度 (幻尔总线舵机的常见出厂量程)。
 * 具体机械臂如果是 180 度, 用 0x47 ARM_CONFIG 改成 0..180, 会自动存 Flash。 */
#define ARM_DEFAULT_DEG_SPAN 240.0f

typedef struct {
    uint8_t  servo_id;   /* 0 = 该关节未配置 */
    int16_t  raw_min;
    int16_t  raw_max;
    float    deg_min;
    float    deg_max;
} arm_cfg_view_t;

typedef struct {
    uint8_t joint;
    float   deg_cmd;        /* 最近一次下发的目标角度 */
    float   deg_act;        /* 舵机回读的实际角度 */
    int16_t raw_cmd;
    int16_t raw_act;
    bool    act_valid;      /* 是否至少成功回读过一次 */
} arm_joint_state_t;

void     app_arm_init(void);                  /* 加载 Flash 标定, 失败则用默认 */
void     app_arm_poll(void);                  /* 1 ms: 后台扫描 + 回读刷新 + 指令同步 */

uint8_t  app_arm_joint_count(void);
bool     app_arm_joint_cfg(uint8_t joint, arm_cfg_view_t *cfg);
bool     app_arm_joint_state(uint8_t joint, arm_joint_state_t *st);
bool     app_arm_any_state(arm_joint_state_t *out, uint8_t max, uint8_t *n_out);

/* 单关节: 目标角度(度) + 速度(度/秒)。返回 0 成功, <0 失败 */
int      app_arm_move_deg(uint8_t joint, float deg, float speed_dps);
/* 多关节同步: 所有关节用同一条 time_ms, 同时到达 */
int      app_arm_move_deg_multi(uint8_t n, const uint8_t *joints,
                                const float *degs, float speed_dps);
/* 原样透传原始位置(调试/校准用), 给 0 时间表示最快速 */
int      app_arm_move_raw(uint8_t joint, uint16_t raw, uint16_t time_ms);
/* 调试用: 只把某个关节的目标角度排成 cmd 7 预设, 不启动、不更新指令角。
 * 之后用 app_servo_queue_start_all() 广播启动。 */
int      app_arm_queue_preset_deg(uint8_t joint, float deg, uint16_t time_ms);

/* 排队向舵机读一次实际位置; 结果异步回到状态缓存(约 30 ms 后) */
int      app_arm_request_read(uint8_t joint);

/* 全部关节上/掉扭矩。舵机复位后默认是掉扭矩的, 机械臂会自由下垂,
 * 所以上电后需要上位机主动发一次"上扭矩"才能保持姿态(不自动做, 怕带电夹人)。 */
int      app_arm_set_torque(bool on);

/* 修改关节标定; 成功即写入 Flash(掉电不丢) */
int      app_arm_set_cfg(uint8_t joint, uint8_t servo_id,
                         int16_t raw_min, int16_t raw_max,
                         float deg_min, float deg_max);
/* 恢复出厂默认(6 关节 0..240 度)并写入 Flash */
int      app_arm_restore_defaults(void);

/* 后台扫描频率(Hz), 0 = 关闭; 默认 ARM_SCAN_DEFAULT_HZ */
void     app_arm_set_scan_hz(uint8_t hz);
uint8_t  app_arm_scan_hz(void);

bool     app_arm_busy(void);

/** Flash 写入进行中(此时 CPU 会被擦除操作阻塞 ~1 s) */
bool     app_arm_is_saving(void);
/** 标定改动是否还在等待写 Flash */
bool     app_arm_commit_pending(void);
/** 最近一次 Flash 写入结果: 0=成功, <0=失败 */
int      app_arm_last_save_result(void);

/** 最近一次运动指令算出的插补时间(ms), 给协议应答用 */
uint16_t app_arm_last_time_ms(void);

#endif /* APP_ARM_H */