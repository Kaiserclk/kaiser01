/**
 * @file bsp_motor.h
 * @brief 电机 PWM + 编码器 BSP
 */
#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

void    bsp_motor_init(void);

/**
 * @brief 设置电机占空比
 * @param idx  0..3 (M1..M4)
 * @param duty -1.0 .. +1.0, 正值 = 正转
 */
void    bsp_motor_set_duty(uint8_t idx, float duty);

/** 立即刹车(PWM 全 0), 不改变方向引脚 */
void    bsp_motor_brake(uint8_t idx);
void    bsp_motor_brake_all(void);

/** 读取并清零自上次调用以来的编码器计数(有符号) */
int32_t bsp_encoder_take_delta(uint8_t idx);

/** 累计总计数(上电后) */
int32_t bsp_encoder_total(uint8_t idx);

/** 清零累计计数 */
void    bsp_encoder_reset_total(uint8_t idx);

#endif /* BSP_MOTOR_H */