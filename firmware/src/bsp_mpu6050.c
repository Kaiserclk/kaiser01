/**
 * @file bsp_mpu6050.c
 * @brief MPU6050 驱动(I2C2, 400 kHz, 地址 0x68)
 *
 * 寄存器速查:
 *   0x75 WHO_AM_I     固定 0x68
 *   0x6B PWR_MGMT_1   0x01 = 解除睡眠 + 选 X 轴陀螺 PLL
 *   0x19 SMPLRT_DIV   采样率 = 1kHz / (1+div)
 *   0x1A CONFIG       DLPF 配置
 *   0x1B GYRO_CONFIG  bit4:3 满量程
 *   0x1C ACCEL_CONFIG bit4:3 满量程
 *   0x3B 起 14 字节: 加速度 XYZ(6) 温度(2) 陀螺 XYZ(6)
 */
#include "board.h"
#include "config.h"
#include "bsp_mpu6050.h"

#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

#define I2C_TIMEOUT_MS    10

static uint8_t s_whoami;
static uint32_t s_errors;

static bool write_reg(uint8_t reg, uint8_t val)
{
    board_i2c_lock();
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(&hi2c2, MPU6050_I2C_ADDR << 1, reg,
                                             I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
    board_i2c_unlock();
    if (st != HAL_OK) {
        s_errors++;
        return false;
    }
    return true;
}

static bool read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    board_i2c_lock();
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c2, MPU6050_I2C_ADDR << 1, reg,
                                            I2C_MEMADD_SIZE_8BIT, buf, len, I2C_TIMEOUT_MS);
    board_i2c_unlock();
    if (st != HAL_OK) {
        s_errors++;
        return false;
    }
    return true;
}

uint8_t bsp_mpu6050_whoami(void)
{
    uint8_t id = 0;
    if (!read_regs(REG_WHO_AM_I, &id, 1)) {
        return 0;
    }
    return id;
}

/* 写硬件陀螺零偏寄存器(0x13~0x18), 单位 = 陀螺原始 LSB。
 * DMP 直接读芯片数据, 只靠软件扣零偏对 DMP 无效, 必须写进芯片。 */
bool bsp_mpu6050_write_gyro_offsets(int16_t x, int16_t y, int16_t z)
{
    int16_t v[3] = { x, y, z };
    bool ok = true;
    board_i2c_lock();
    for (uint8_t i = 0; i < 3; i++) {
        uint8_t b[2] = { (uint8_t)((uint16_t)v[i] >> 8), (uint8_t)(v[i] & 0xFF) };
        if (HAL_I2C_Mem_Write(&hi2c2, MPU6050_I2C_ADDR << 1, (uint8_t)(0x13 + i * 2),
                              I2C_MEMADD_SIZE_8BIT, b, 2, I2C_TIMEOUT_MS) != HAL_OK) {
            s_errors++;
            ok = false;
        }
    }
    board_i2c_unlock();
    return ok;
}

bool bsp_mpu6050_read_gyro_offsets(int16_t o[3])
{
    bool ok = true;
    board_i2c_lock();
    for (uint8_t i = 0; i < 3; i++) {
        uint8_t b[2] = { 0, 0 };
        if (HAL_I2C_Mem_Read(&hi2c2, MPU6050_I2C_ADDR << 1,
                             (uint8_t)(0x13 + i * 2), I2C_MEMADD_SIZE_8BIT,
                             b, 2, I2C_TIMEOUT_MS) != HAL_OK) {
            s_errors++;
            ok = false;
        } else {
            o[i] = (int16_t)((uint16_t)((b[0] << 8) | b[1]));
        }
    }
    board_i2c_unlock();
    return ok;
}

bool bsp_mpu6050_init(void)
{
    s_errors = 0;

    /* 先复位, 保证从干净状态开始 */
    write_reg(REG_PWR_MGMT_1, 0x80);
    board_delay_ms(50);

    s_whoami = bsp_mpu6050_whoami();
    if (s_whoami != 0x68) {
        return false;
    }

    write_reg(REG_PWR_MGMT_1, 0x01);              /* 解除睡眠, 时钟源 = X 轴陀螺 PLL */
    board_delay_ms(10);
    write_reg(REG_SMPLRT_DIV, MPU6050_SMPLRT_DIV);/* 200 Hz */
    write_reg(REG_CONFIG, MPU6050_DLPF_CFG);      /* DLPF 44 Hz */
    write_reg(REG_GYRO_CONFIG, MPU6050_GYRO_FS_SEL);
    write_reg(REG_ACCEL_CONFIG, MPU6050_ACCEL_FS_SEL);

    return (bsp_mpu6050_whoami() == 0x68);
}

bool bsp_mpu6050_read(int16_t acc[3], int16_t gyro[3], int16_t *temp)
{
    uint8_t buf[14];

    if (!read_regs(REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        return false;
    }

    acc[0]  = (int16_t)((buf[0]  << 8) | buf[1]);
    acc[1]  = (int16_t)((buf[2]  << 8) | buf[3]);
    acc[2]  = (int16_t)((buf[4]  << 8) | buf[5]);
    if (temp) {
        *temp = (int16_t)((buf[6] << 8) | buf[7]);
    }
    gyro[0] = (int16_t)((buf[8]  << 8) | buf[9]);
    gyro[1] = (int16_t)((buf[10] << 8) | buf[11]);
    gyro[2] = (int16_t)((buf[12] << 8) | buf[13]);
    return true;
}

uint32_t bsp_mpu6050_error_count(void)
{
    return s_errors;
}