/**
 * @file bsp_mpu6050_dmp.h
 * @brief MPU6050 DMP(内置运动处理器)接口: 直接输出四元数
 *
 * 与 bsp_mpu6050.c 的关系:
 *   - bsp_mpu6050.c   : 原始寄存器读取(加速度/陀螺), 一直可用
 *   - bsp_mpu6050_dmp : 下载 DMP 固件后, 由芯片自己算四元数
 *
 * 两者共用 I2C2 和同一个器件地址 0x68, 不能同时初始化两次(第二次复位会
 * 把 DMP 状态清掉)。上电流程: 先试 DMP, 成功就用 DMP; 失败再回退到原始读取。
 */
#ifndef BSP_MPU6050_DMP_H
#define BSP_MPU6050_DMP_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float   q[4];          /* 四元数 w, x, y, z (芯片坐标系) */
    int16_t gyro_raw[3];   /* 陀螺原始值, 16.4 LSB/(deg/s) */
    int16_t accel_raw[3];  /* 加速度原始值, 16384 LSB/g (±2g) */
} mpu_dmp_sample_t;

/** 下载 DMP 固件并配置 (约 150 ms)。返回 false 表示这颗片子不支持/连线有问题 */
bool bsp_dmp_init(void);
bool bsp_dmp_ready(void);

/** 读一包最新的 DMP 数据; 无新数据返回 false */
bool bsp_dmp_read(mpu_dmp_sample_t *out);

/** 调试: 取最近一包原始 42 字节 */
bool bsp_dmp_last_packet(uint8_t *out42);

/** 统计: 成功包数 / FIFO 溢出次数 / I2C 错误次数 */
void bsp_dmp_stats(uint16_t *packets, uint16_t *fifo_errors, uint16_t *i2c_errors);

#endif /* BSP_MPU6050_DMP_H */