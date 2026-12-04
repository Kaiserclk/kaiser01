/**
 * @file bsp_mpu6050.h
 * @brief MPU6050 六轴 IMU (I2C2) BSP
 */
#ifndef BSP_MPU6050_H
#define BSP_MPU6050_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 初始化 MPU6050(唤醒、配置量程/滤波/采样率)
 * @return true = WHO_AM_I 校验通过
 */
bool bsp_mpu6050_init(void);

/** 读取一次原始数据; 返回 false 表示 I2C 失败 */
bool bsp_mpu6050_read(int16_t acc[3], int16_t gyro[3], int16_t *temp);

/** 写硬件陀螺零偏寄存器(0x13~0x18), 单位 = 陀螺原始 LSB(16.4/dps)。
 * DMP 直接使用芯片内部数据, 所以 DMP 模式下必须用硬件零偏, 软件扣偏无效。 */
bool bsp_mpu6050_write_gyro_offsets(int16_t x, int16_t y, int16_t z);

/** 读回硬件陀螺零偏寄存器(诊断用), 单位 = 陀螺原始 LSB */
bool bsp_mpu6050_read_gyro_offsets(int16_t o[3]);

/** 读 WHO_AM_I(应为 0x68) */
uint8_t bsp_mpu6050_whoami(void);

/** I2C 通信错误计数 */
uint32_t bsp_mpu6050_error_count(void);

#endif /* BSP_MPU6050_H */