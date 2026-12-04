/**
 * @file bsp_motor.c
 * @brief 4 路直流电机 PWM(IN1/IN2 方向 + PWM 调速) 与 4 路硬件正交编码器
 *
 * 驱动方式: 每个电机两个 PWM 通道, 正转 = IN1 输出 PWM / IN2 = 0,
 *           反转 = IN1 = 0 / IN2 输出 PWM。频率 20 kHz。
 */
#include "board.h"
#include "config.h"
#include "bsp_motor.h"

typedef struct {
    TIM_HandleTypeDef *in1_tim;
    uint32_t           in1_ch;
    TIM_HandleTypeDef *in2_tim;
    uint32_t           in2_ch;
    TIM_HandleTypeDef *enc_tim;
    uint8_t            dir_invert;
    uint8_t            enc_invert;
    int16_t            last_cnt;
    int32_t            total;
    int32_t            delta;
} motor_t;

static motor_t motors[4];

void bsp_motor_init(void)
{
    motors[0] = (motor_t){ &M1_IN1_TIM, M1_IN1_CH, &M1_IN2_TIM, M1_IN2_CH, &M1_ENC_TIM,
                           M1_DIR_INVERT, M1_ENC_INVERT, 0, 0, 0 };
    motors[1] = (motor_t){ &M2_IN1_TIM, M2_IN1_CH, &M2_IN2_TIM, M2_IN2_CH, &M2_ENC_TIM,
                           M2_DIR_INVERT, M2_ENC_INVERT, 0, 0, 0 };
    motors[2] = (motor_t){ &M3_IN1_TIM, M3_IN1_CH, &M3_IN2_TIM, M3_IN2_CH, &M3_ENC_TIM,
                           M3_DIR_INVERT, M3_ENC_INVERT, 0, 0, 0 };
    motors[3] = (motor_t){ &M4_IN1_TIM, M4_IN1_CH, &M4_IN2_TIM, M4_IN2_CH, &M4_ENC_TIM,
                           M4_DIR_INVERT, M4_ENC_INVERT, 0, 0, 0 };

    for (uint8_t i = 0; i < 4; i++) {
        __HAL_TIM_SET_COMPARE(motors[i].in1_tim, motors[i].in1_ch, 0);
        __HAL_TIM_SET_COMPARE(motors[i].in2_tim, motors[i].in2_ch, 0);
        motors[i].last_cnt = (int16_t)__HAL_TIM_GET_COUNTER(motors[i].enc_tim);
    }
}

void bsp_motor_set_duty(uint8_t idx, float duty)
{
    if (idx > 3) {
        return;
    }
    motor_t *m = &motors[idx];

    if (duty > MOTOR_DUTY_LIMIT)  duty = MOTOR_DUTY_LIMIT;
    if (duty < -MOTOR_DUTY_LIMIT) duty = -MOTOR_DUTY_LIMIT;

    int32_t pwm = (int32_t)(duty * (float)MOTOR_PWM_ARR + (duty >= 0.0f ? 0.5f : -0.5f));
    if (pwm > (int32_t)MOTOR_PWM_ARR)  pwm = (int32_t)MOTOR_PWM_ARR;
    if (pwm < -(int32_t)MOTOR_PWM_ARR) pwm = -(int32_t)MOTOR_PWM_ARR;

    if (m->dir_invert) {
        pwm = -pwm;
    }

    if (pwm > 0) {
        __HAL_TIM_SET_COMPARE(m->in1_tim, m->in1_ch, (uint32_t)pwm);
        __HAL_TIM_SET_COMPARE(m->in2_tim, m->in2_ch, 0);
    } else if (pwm < 0) {
        __HAL_TIM_SET_COMPARE(m->in1_tim, m->in1_ch, 0);
        __HAL_TIM_SET_COMPARE(m->in2_tim, m->in2_ch, (uint32_t)(-pwm));
    } else {
        __HAL_TIM_SET_COMPARE(m->in1_tim, m->in1_ch, 0);
        __HAL_TIM_SET_COMPARE(m->in2_tim, m->in2_ch, 0);
    }
}

void bsp_motor_brake(uint8_t idx)
{
    if (idx > 3) {
        return;
    }
    __HAL_TIM_SET_COMPARE(motors[idx].in1_tim, motors[idx].in1_ch, 0);
    __HAL_TIM_SET_COMPARE(motors[idx].in2_tim, motors[idx].in2_ch, 0);
}

void bsp_motor_brake_all(void)
{
    for (uint8_t i = 0; i < 4; i++) {
        bsp_motor_brake(i);
    }
}

int32_t bsp_encoder_take_delta(uint8_t idx)
{
    if (idx > 3) {
        return 0;
    }
    motor_t *m = &motors[idx];
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(m->enc_tim);
    int16_t d = (int16_t)(cnt - m->last_cnt);
    m->last_cnt = cnt;
    if (m->enc_invert) {
        d = (int16_t)(-d);
    }
    m->delta = d;
    m->total += d;
    return (int32_t)d;
}

int32_t bsp_encoder_total(uint8_t idx)
{
    return (idx > 3) ? 0 : motors[idx].total;
}

void bsp_encoder_reset_total(uint8_t idx)
{
    if (idx <= 3) {
        motors[idx].total = 0;
    }
}