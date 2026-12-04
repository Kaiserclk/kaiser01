/**
 * @file app_motor.c
 * @brief 4 路电机速度闭环(前馈 + 抗积分饱和 PI, 1 kHz)
 *
 * 节拍(都在 TIM7 的 1 kHz 中断里):
 *   - 每 1 ms: 采一次编码器增量, 推进 5 ms 滑动窗口, 更新一次速度环并写 PWM
 *   - 5 ms 窗口只决定"分辨率", 不决定"控制频率": 每 1 ms 都有一份新的窗口和,
 *     控制延迟从旧版的 5 ms 降到 1 ms, 这是压超调的关键。
 *
 * 控制律:
 *   ff   = 前馈查表(target)                 // 目标 -> 占空比, 按实测曲线折线插值
 *   duty = ff + kp*e + i_term + kd*Δe
 *   i_term 只在"没有朝饱和方向推"时累加(条件积分), 限幅 ±MOTOR_PID_I_LIMIT
 *
 * 测速: 3960 计数/圈, 5 ms 窗口 1 个计数 = 15.3 mm/s。
 *   1 ms 窗口虽然更新快, 但 1 个计数 = 76 mm/s, 低速完全不可用; 5 ms 是
 *   "分辨率 / 延迟"在当前编码器线数下的折中。
 */
#include "board.h"
#include "config.h"
#include "app.h"
#include "bsp_motor.h"
#include <math.h>

#define MOTOR_FF_GAIN 1.0f
#define MOTOR_FF_N    (sizeof(k_ff_speed) / sizeof(k_ff_speed[0]))

static const float k_ff_speed[] = MOTOR_FF_SPEED_MM_S;
static const float k_ff_duty[]  = MOTOR_FF_DUTY;
_Static_assert(sizeof(k_ff_speed) == sizeof(k_ff_duty),
               "MOTOR_FF_SPEED_MM_S / MOTOR_FF_DUTY 点数必须一致");

typedef struct {
    float target_rps;
    float rps;
    float duty;
    float integ;
    float prev_err;
    bool  open_loop;
    float open_duty;
} motor_ctrl_t;

static motor_ctrl_t ctrl[4];
/* 5 ms 滑动窗口: 每路保存最近 5 个 1 ms 增量, 只维护"和"和"最老值" */
static int16_t  s_win[4][MOTOR_SPEED_WIN_MS];
static int32_t  s_win_sum[4];
static uint8_t  s_win_idx;
static uint8_t  s_win_fill;

static float s_kp = MOTOR_PID_KP;
static float s_ki = MOTOR_PID_KI;
static float s_kd = MOTOR_PID_KD;
static volatile bool s_enabled;
static volatile bool s_runaway;          /* 飞车保护: 编码器极性与驱动方向矛盾 */
static uint16_t     s_wrong_dir_ms[4];

static inline float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/** 目标轮速(rps) -> 前馈占空比, 按实测折线表插值, 带符号 */
static float feedforward(float target_rps)
{
    const float mm = fabsf(target_rps) * 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM;

    if (mm <= k_ff_speed[0]) {
        return 0.0f;
    }
    if (mm >= k_ff_speed[MOTOR_FF_N - 1]) {
        return (target_rps >= 0.0f) ? MOTOR_FF_GAIN : -MOTOR_FF_GAIN;
    }
    for (uint8_t i = 1; i < (uint8_t)MOTOR_FF_N; i++) {
        if (mm <= k_ff_speed[i]) {
            const float span = k_ff_speed[i] - k_ff_speed[i - 1];
            const float t = (span > 0.0f) ? (mm - k_ff_speed[i - 1]) / span : 0.0f;
            const float duty = k_ff_duty[i - 1] + t * (k_ff_duty[i] - k_ff_duty[i - 1]);
            return (target_rps >= 0.0f) ? duty : -duty;
        }
    }
    return 0.0f;
}

void app_motor_init(void)
{
    for (uint8_t i = 0; i < 4; i++) {
        ctrl[i] = (motor_ctrl_t){0};
        s_win_sum[i] = 0;
        s_wrong_dir_ms[i] = 0;
        for (uint8_t k = 0; k < MOTOR_SPEED_WIN_MS; k++) {
            s_win[i][k] = 0;
        }
        bsp_encoder_take_delta(i);     /* 清掉上电时的不确定计数 */
        __HAL_TIM_SET_COUNTER(
            (i == 0) ? &htim5 : (i == 1) ? &htim2 : (i == 2) ? &htim4 : &htim3, 0);
        bsp_encoder_reset_total(i);
    }
    s_win_idx = 0;
    s_win_fill = 0;
    s_runaway = false;
    bsp_motor_brake_all();
    /* 上电即使能: 去掉"必须先使能才能运动"的门控。目标速度初始为 0,
     * 1 kHz 环走死区分支输出 0, 电机保持静止, 收到速度指令即可运动。
     * 通信超时/急停/飞车仍会把 s_enabled 拉低并锁存(见 app_safety)。 */
    s_enabled = true;
}

void app_motor_enable(bool en)
{
    if (!en) {
        for (uint8_t i = 0; i < 4; i++) {
            ctrl[i].target_rps = 0.0f;
            ctrl[i].integ = 0.0f;
            ctrl[i].open_loop = false;
        }
        bsp_motor_brake_all();
    }
    s_enabled = en;
}

bool app_motor_is_enabled(void)
{
    return s_enabled;
}

void app_motor_estop(void)
{
    s_enabled = false;
    for (uint8_t i = 0; i < 4; i++) {
        ctrl[i].target_rps = 0.0f;
        ctrl[i].integ = 0.0f;
        ctrl[i].duty = 0.0f;
        ctrl[i].open_loop = false;
    }
    bsp_motor_brake_all();
}

void app_motor_set_wheel_target_rps(uint8_t idx, float rps)
{
    if (idx > 3) {
        return;
    }
    if (rps > MOTOR_MAX_RPS) {
        rps = MOTOR_MAX_RPS;
    } else if (rps < -MOTOR_MAX_RPS) {
        rps = -MOTOR_MAX_RPS;
    }
    /* 换向时清积分, 否则旧方向的积分会拖慢反向起动 */
    if ((rps > 0.0f && ctrl[idx].target_rps < 0.0f) ||
        (rps < 0.0f && ctrl[idx].target_rps > 0.0f)) {
        ctrl[idx].integ = 0.0f;
    }
    ctrl[idx].open_loop = false;
    ctrl[idx].target_rps = rps;
}

void app_motor_set_wheel_target_mm_s(uint8_t idx, float mm_s)
{
    /* v = rps * π * D  ->  rps = v / (π*D) */
    float circumference = 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM;
    app_motor_set_wheel_target_rps(idx, mm_s / circumference);
}

void app_motor_set_open_duty(uint8_t idx, float duty)
{
    if (idx > 3) {
        return;
    }
    ctrl[idx].open_loop = true;
    ctrl[idx].open_duty = clampf(duty, -1.0f, 1.0f);
}

void app_motor_disable_open_loop(void)
{
    for (uint8_t i = 0; i < 4; i++) {
        ctrl[i].open_loop = false;
    }
}

float app_motor_get_rps(uint8_t idx)
{
    return (idx > 3) ? 0.0f : ctrl[idx].rps;
}

float app_motor_get_mm_s(uint8_t idx)
{
    return (idx > 3) ? 0.0f : ctrl[idx].rps * 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM;
}

/* 一次性原子读出 4 轮的累计计数和当前速度。
 * 累计计数在 1 kHz 中断里更新, 分 4 次读会被插中断, 高速转弯时四轮数据
 * 不是同一时刻的 -> ROS 侧差分会出现虚假的 yaw 抖动, 所以这里短暂关中断。 */
void app_motor_snapshot(int32_t ticks[4], float mm_s[4])
{
    const float mm_per_rps = 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (uint8_t i = 0; i < 4; i++) {
        if (ticks) {
            ticks[i] = bsp_encoder_total(i);
        }
        if (mm_s) {
            mm_s[i] = ctrl[i].rps * mm_per_rps;
        }
    }
    if (!primask) {
        __enable_irq();
    }
}

float app_motor_get_duty(uint8_t idx)
{
    return (idx > 3) ? 0.0f : ctrl[idx].duty;
}

void app_motor_set_pid(float kp, float ki, float kd)
{
    s_kp = kp;
    s_ki = ki;
    s_kd = kd;
}

void app_motor_get_pid(float *kp, float *ki, float *kd)
{
    if (kp) *kp = s_kp;
    if (ki) *ki = s_ki;
    if (kd) *kd = s_kd;
}

bool app_motor_output_allowed(void)
{
    return s_enabled;
}

bool app_motor_runaway_detected(void)
{
    return s_runaway;
}

void app_motor_clear_runaway(void)
{
    s_runaway = false;
    for (uint8_t i = 0; i < 4; i++) {
        s_wrong_dir_ms[i] = 0;
    }
}

/* ============================ 1 kHz 控制中断 ============================ */
void app_motor_tick_isr(void)
{
    /* ---- 1 kHz: 取增量, 推进 5 ms 滑动窗口 ---- */
    const uint8_t slot = s_win_idx;
    for (uint8_t i = 0; i < 4; i++) {
        const int16_t d = (int16_t)bsp_encoder_take_delta(i);
        s_win_sum[i] += d - s_win[i][slot];
        s_win[i][slot] = d;
    }
    s_win_idx = (uint8_t)((s_win_idx + 1U) % MOTOR_SPEED_WIN_MS);
    if (s_win_fill < MOTOR_SPEED_WIN_MS) {
        s_win_fill++;
    }

    /* 窗口没填满时用已有样本数做分母, 避免起动瞬间读数被压低 */
    const float inv_ticks =
        1000.0f / ((float)((s_win_fill > 0U) ? s_win_fill : 1U) * MOTOR_TICKS_PER_REV);

    for (uint8_t i = 0; i < 4; i++) {
        ctrl[i].rps = (float)s_win_sum[i] * inv_ticks;

        if (!s_enabled) {
            ctrl[i].duty = 0.0f;
            ctrl[i].integ = 0.0f;
            ctrl[i].prev_err = 0.0f;
            bsp_motor_set_duty(i, 0.0f);
            continue;
        }

        if (ctrl[i].open_loop) {
            ctrl[i].duty = ctrl[i].open_duty;
            ctrl[i].integ = 0.0f;
            bsp_motor_set_duty(i, ctrl[i].duty);
            continue;
        }

        float target = ctrl[i].target_rps;
        float err = target - ctrl[i].rps;

        /* 静止 + 目标为 0 时彻底断开, 避免积分把电机推着抖 */
        if (fabsf(target) < 1e-4f && fabsf(ctrl[i].rps) < MOTOR_PID_DEADBAND_RPS) {
            ctrl[i].integ = 0.0f;
            ctrl[i].prev_err = 0.0f;
            ctrl[i].duty = 0.0f;
            bsp_motor_set_duty(i, 0.0f);
            continue;
        }

        if (fabsf(err) < MOTOR_PID_DEADBAND_RPS) {
            err = 0.0f;
        }

        const float ff = feedforward(target);
        const float p  = s_kp * err;
        const float i_next = ctrl[i].integ + s_ki * err;   /* 1 ms 积分一次 */
        const float d = (s_kd > 0.0f) ? (s_kd * (err - ctrl[i].prev_err)) : 0.0f;
        const float unsat = ff + p + i_next + d;

        /* 条件积分: 输出已经顶到限幅、误差还在往同方向推时, 停止累加。
         * 这是压"起动冲过头"的关键——旧版积分限幅 ±1.0, 起动 25 ms 内
         * 就能积到 0.35 以上, 等测速追上时 duty 已经过大。 */
        /* 两层防饱和:
         *   1) 积分分离: |e| 还很大时先不积分, 让前馈+P 把转速拉进目标带;
         *   2) 条件积分: 输出顶到限幅且误差还在往同方向推时停止累加。 */
        const bool integ_band_ok = (fabsf(err) < MOTOR_PID_I_BAND_RPS);
        if (integ_band_ok &&
            !((unsat > MOTOR_DUTY_LIMIT && err > 0.0f) ||
              (unsat < -MOTOR_DUTY_LIMIT && err < 0.0f))) {
            ctrl[i].integ = clampf(i_next, -MOTOR_PID_I_LIMIT, MOTOR_PID_I_LIMIT);
        }
        ctrl[i].prev_err = err;

        ctrl[i].duty = clampf(unsat, -MOTOR_DUTY_LIMIT, MOTOR_DUTY_LIMIT);
        bsp_motor_set_duty(i, ctrl[i].duty);

        /* ---- 飞车保护 ----
         * 占空比已经打满却还在朝反方向加速, 说明编码器极性和真实转向相反,
         * 环变成了正反馈。300 ms 内不自行纠正就急停, 否则轮子会冲到最高速。
         * 计时单位是毫秒, 1 kHz 下每周期 +1。 */
        float wrong = (ctrl[i].duty > 0.95f && ctrl[i].rps < -0.4f * MOTOR_MAX_RPS)
                   || (ctrl[i].duty < -0.95f && ctrl[i].rps >  0.4f * MOTOR_MAX_RPS);
        if (wrong) {
            if (s_wrong_dir_ms[i] < 0xFFFFU) {
                s_wrong_dir_ms[i]++;
            }
            if (s_wrong_dir_ms[i] > 300U && !s_runaway) {
                s_runaway = true;
                app_motor_estop();
                return;
            }
        } else {
            s_wrong_dir_ms[i] = 0;
        }
    }
}