/**
 * @file app_imu.c
 * @brief MPU6050 姿态解算: 互补滤波(加速度计 + 陀螺仪)
 *
 * - roll/pitch: 加速度计解算角度与陀螺积分做互补滤波, 长期不漂
 * - yaw: 没有磁力计, 只能陀螺积分, 会缓慢漂移(上电时清零)
 * - 静止时自动/手动零偏校准: 采 N 个样本求平均作为 gyro bias
 *
 * 单位: 角度 deg, 角速度 deg/s, 加速度 g
 */
#include "config.h"
#include "app.h"
#include "bsp_mpu6050.h"
#include "bsp_mpu6050_dmp.h"
#include "board.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

#define RAD2DEG (180.0f / M_PI)
#define DEG2RAD (M_PI / 180.0f)
#define IMU_DT  (PERIOD_IMU_MS * 0.001f)

/* 零偏标定: 冷启动时先静置再采样, 写完硬件偏移后回采残差并修正。
 * 只测一轮的话, 上电瞬态会让测得的零偏差出 2 dps 以上(实测)。 */
#define IMU_CAL_SETTLE_SAMPLES   120    /* 0.6 s @200 Hz */
#define IMU_CAL_VERIFY_SETTLE     60    /* 0.3 s */
#define IMU_CAL_VERIFY_SAMPLES   200    /* 1.0 s */
#define IMU_CAL_RESIDUAL_DPS     0.15f  /* 残差超过这个值就再修一次 */

enum {
    CAL_PHASE_IDLE = 0,
    CAL_PHASE_SETTLE,
    CAL_PHASE_COLLECT,
    CAL_PHASE_VERIFY_SETTLE,
    CAL_PHASE_VERIFY,
};

static bool  s_ok;
static bool  s_calibrated;
static uint8_t s_calibrating;
static uint8_t s_cal_phase;
static float s_gyro_bias[3];
static float s_gyro_sum[3];
static uint32_t s_cal_count;
static int16_t s_hw_off[3];      /* 已写入 0x13..0x18 的硬件偏移 */
static int16_t s_off_readback[3];/* 从芯片回读的偏移(诊断) */
static float   s_last_bias[3];   /* 本轮测得的零偏, dps */

static float s_acc[3];       /* g */
static float s_gyro[3];      /* deg/s, 已扣除零偏 */
static float s_roll, s_pitch, s_yaw;
static uint32_t s_read_errors;

/* DMP 路径: 芯片自己算四元数, MCU 只做坐标变换和单位换算 */
static bool  s_use_dmp;
static float s_quat[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
static uint32_t s_dmp_bad_norm;
static float s_gdot;          /* 四元数推算的重力 与 加速度计 的一致性 */

/* DMP 固件不同版本的四元数分量顺序不一样: 0=(w,x,y,z) 1=(x,y,z,w) */
static uint8_t s_q_order;
static uint32_t s_order_samples;
static float s_order_score[2];

/* 由四元数算出"重力方向"(机体系, 单位向量) */
static void quat_gravity(const float *q, float g[3])
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    g[0] = 2.0f * (x * z - w * y);
    g[1] = 2.0f * (y * z + w * x);
    g[2] = 1.0f - 2.0f * (x * x + y * y);
}

static void quat_to_euler(const float *q, float *roll, float *pitch, float *yaw)
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    *roll  = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD2DEG;
    float sp = 2.0f * (w * y - z * x);
    if (sp >  1.0f) sp =  1.0f;
    if (sp < -1.0f) sp = -1.0f;
    *pitch = asinf(sp) * RAD2DEG;
    *yaw   = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD2DEG;
}

void app_imu_init(void)
{
    memset(&s_gyro_bias, 0, sizeof(s_gyro_bias));
    s_use_dmp = false;

    /* 上次运行可能把总线/MPU 留在锁死状态(看门狗复位打断 I2C 传输),
     * 先无条件恢复总线, 再多试几次初始化, 避免一次失败就永久掉线。 */
    bsp_i2c_recover();
    s_ok = bsp_mpu6050_init();
    for (uint8_t t = 0; !s_ok && t < 3; t++) {
        bsp_i2c_recover();
        board_delay_ms(20);
        s_ok = bsp_mpu6050_init();
    }

    /* 先试 DMP; 失败就把芯片恢复到原始读取模式, 走互补滤波回退 */
    if (s_ok) {
        if (bsp_dmp_init()) {
            s_use_dmp = true;
            app_imu_start_calibration();
            log_printf("[imu] DMP firmware loaded, quaternion mode\r\n");
        } else {
            log_printf("[imu] DMP init failed, fallback to complementary filter\r\n");
            bsp_i2c_recover();
            s_ok = bsp_mpu6050_init();
            app_imu_start_calibration();
        }
    }
}

bool app_imu_ok(void)
{
    return s_ok;
}

bool app_imu_is_calibrated(void)
{
    return s_calibrated;
}

void app_imu_start_calibration(void)
{
    s_calibrated = false;
    s_calibrating = 1;
    s_cal_phase = CAL_PHASE_SETTLE;
    s_cal_count = 0;
    s_gyro_sum[0] = s_gyro_sum[1] = s_gyro_sum[2] = 0.0f;
    s_hw_off[0] = s_hw_off[1] = s_hw_off[2] = 0;
    if (s_ok) {
        /* 从"偏移=0"开始测, 否则测到的是上次修正后的残差, 迭代基准就错了 */
        (void)bsp_mpu6050_write_gyro_offsets(0, 0, 0);
    }
}

/* 返回 true = 标定流程仍在进行, 调用方本轮不要更新姿态 */
static bool imu_calibration_step(float gx, float gy, float gz)
{
    if (!s_calibrating) {
        return false;
    }

    const float g[3] = { gx, gy, gz };
    const float sign[3] = { IMU_SIGN_X, IMU_SIGN_Y, IMU_SIGN_Z };

    switch (s_cal_phase) {
    case CAL_PHASE_SETTLE:
        if (++s_cal_count >= IMU_CAL_SETTLE_SAMPLES) {
            s_cal_count = 0;
            s_cal_phase = CAL_PHASE_COLLECT;
        }
        break;

    case CAL_PHASE_COLLECT:
        s_gyro_sum[0] += g[0];
        s_gyro_sum[1] += g[1];
        s_gyro_sum[2] += g[2];
        if (++s_cal_count >= IMU_CALIB_SAMPLES) {
            float bias[3];
            const float inv = 1.0f / (float)s_cal_count;
            for (uint8_t i = 0; i < 3; i++) {
                bias[i] = s_gyro_sum[i] * inv;
                s_last_bias[i] = bias[i];
                /* 0x13..0x18 按 ±1000 dps 刻度(32.8 LSB/dps)加到原始值上,
                 * 与输出刻度 16.4 不同; 抵消 signed bias 需 O = -b*SIGN*32.8。 */
                s_hw_off[i] = (int16_t)lroundf(
                    -bias[i] * sign[i] * MPU6050_GYRO_OFFSET_LSB_PER_DPS);
            }

            if (bsp_mpu6050_write_gyro_offsets(s_hw_off[0], s_hw_off[1], s_hw_off[2])) {
                /* 硬件已扣掉零偏, 软件不要再扣一次 */
                s_gyro_bias[0] = s_gyro_bias[1] = s_gyro_bias[2] = 0.0f;
            } else {
                /* 写失败就退回软件补偿 */
                s_gyro_bias[0] = bias[0];
                s_gyro_bias[1] = bias[1];
                s_gyro_bias[2] = bias[2];
                log_printf("[imu] hw offset write failed, use sw bias\r\n");
            }
            (void)bsp_mpu6050_read_gyro_offsets(s_off_readback);
            log_printf("[imu] cal bias %.2f %.2f %.2f dps, off %d %d %d rb %d %d %d\r\n",
                       bias[0], bias[1], bias[2],
                       s_hw_off[0], s_hw_off[1], s_hw_off[2],
                       s_off_readback[0], s_off_readback[1], s_off_readback[2]);

            s_cal_count = 0;
            s_gyro_sum[0] = s_gyro_sum[1] = s_gyro_sum[2] = 0.0f;
            s_cal_phase = CAL_PHASE_VERIFY_SETTLE;
        }
        break;

    case CAL_PHASE_VERIFY_SETTLE:
        if (++s_cal_count >= IMU_CAL_VERIFY_SETTLE) {
            s_cal_count = 0;
            s_gyro_sum[0] = s_gyro_sum[1] = s_gyro_sum[2] = 0.0f;
            s_cal_phase = CAL_PHASE_VERIFY;
        }
        break;

    case CAL_PHASE_VERIFY: {
        s_gyro_sum[0] += g[0];
        s_gyro_sum[1] += g[1];
        s_gyro_sum[2] += g[2];
        if (++s_cal_count >= IMU_CAL_VERIFY_SAMPLES) {
            const float inv = 1.0f / (float)s_cal_count;
            float r[3] = {
                s_gyro_sum[0] * inv, s_gyro_sum[1] * inv, s_gyro_sum[2] * inv
            };
            if (fabsf(r[0]) > IMU_CAL_RESIDUAL_DPS ||
                fabsf(r[1]) > IMU_CAL_RESIDUAL_DPS ||
                fabsf(r[2]) > IMU_CAL_RESIDUAL_DPS)
            {
                for (uint8_t i = 0; i < 3; i++) {
                    s_hw_off[i] = (int16_t)(s_hw_off[i] + lroundf(
                        -r[i] * sign[i] * MPU6050_GYRO_OFFSET_LSB_PER_DPS));
                }
                (void)bsp_mpu6050_write_gyro_offsets(
                    s_hw_off[0], s_hw_off[1], s_hw_off[2]);
                (void)bsp_mpu6050_read_gyro_offsets(s_off_readback);
                log_printf("[imu] cal refine %.2f %.2f %.2f -> off %d %d %d rb %d %d %d\r\n",
                           r[0], r[1], r[2],
                           s_hw_off[0], s_hw_off[1], s_hw_off[2],
                           s_off_readback[0], s_off_readback[1], s_off_readback[2]);
            }
            s_roll = 0.0f;
            s_pitch = 0.0f;
            s_yaw = 0.0f;
            s_calibrated = true;
            s_calibrating = 0;
            s_cal_phase = CAL_PHASE_IDLE;
            log_printf("[imu] calibrated\r\n");
        }
        break;
    }

    default:
        s_calibrating = 0;
        s_cal_phase = CAL_PHASE_IDLE;
        break;
    }

    return true;
}

bool app_imu_update(void)
{
    int16_t acc_raw[3], gyro_raw[3], temp;

    if (!s_ok) {
        /* 初始化失败后偶尔重试, 允许热插拔 */
        static uint32_t retry;
        if (++retry % 200 == 0) {
            bsp_i2c_recover();
            s_ok = bsp_mpu6050_init();
            if (s_ok) {
                /* 恢复后重新尝试 DMP; 失败则回退互补滤波, 不至于永久掉线 */
                if (bsp_dmp_init()) {
                    s_use_dmp = true;
                } else {
                    bsp_i2c_recover();
                    s_ok = bsp_mpu6050_init();
                    s_use_dmp = false;
                }
                app_imu_start_calibration();
            }
        }
        return false;
    }

    if (!bsp_mpu6050_read(acc_raw, gyro_raw, &temp)) {
        s_read_errors++;
        if (s_read_errors > 50) {
            s_ok = false;       /* 连续读失败, 标记掉线 */
            s_read_errors = 0;
        }
        return false;
    }
    s_read_errors = 0;

    /* 传感器坐标系 -> 板子坐标系(安装方向修正) */
    /* DMP 初始化时把加速度设为 ±2g(DMP 固件假定 1g = 16384) */
    const float acc_lsb = s_use_dmp ? 16384.0f : MPU6050_ACCEL_LSB_PER_G;
    float ax = (float)acc_raw[0] / acc_lsb * IMU_SIGN_X;
    float ay = (float)acc_raw[1] / acc_lsb * IMU_SIGN_Y;
    float az = (float)acc_raw[2] / acc_lsb * IMU_SIGN_Z;

    float gx = (float)gyro_raw[0] / MPU6050_GYRO_LSB_PER_DPS * IMU_SIGN_X;
    float gy = (float)gyro_raw[1] / MPU6050_GYRO_LSB_PER_DPS * IMU_SIGN_Y;
    float gz = (float)gyro_raw[2] / MPU6050_GYRO_LSB_PER_DPS * IMU_SIGN_Z;

    /* ---- 零偏校准(两种模式都用: DMP 模式下陀螺读数仍来自寄存器) ---- */
    if (imu_calibration_step(gx, gy, gz)) {
        if (s_use_dmp) {
            mpu_dmp_sample_t d;       /* 校准期间也把 DMP FIFO 读空, 防止溢出 */
            (void)bsp_dmp_read(&d);
        }
        return false;
    }

    gx -= s_gyro_bias[0];
    gy -= s_gyro_bias[1];
    gz -= s_gyro_bias[2];

    s_acc[0] = ax; s_acc[1] = ay; s_acc[2] = az;
    s_gyro[0] = gx; s_gyro[1] = gy; s_gyro[2] = gz;

    /* ---- DMP: 四元数来自芯片, 加速度/陀螺仍用寄存器(单位可信) ---- */
    if (s_use_dmp) {
        mpu_dmp_sample_t d;
        if (bsp_dmp_read(&d)) {
            float n = sqrtf(d.q[0] * d.q[0] + d.q[1] * d.q[1]
                            + d.q[2] * d.q[2] + d.q[3] * d.q[3]);
            if (n > 0.5f && n < 1.5f) {
                float qa[4] = { d.q[0] / n, d.q[1] / n, d.q[2] / n, d.q[3] / n };  /* w,x,y,z */

                /* 一致性检查: 四元数推算的重力(翻到板子坐标系) 与 加速度计 的夹角 */
                float g[3];
                quat_gravity(qa, g);
                float an = sqrtf(ax * ax + ay * ay + az * az);
                if (an > 0.3f) {
                    s_gdot = (g[0] * IMU_SIGN_X * ax
                              + g[1] * IMU_SIGN_Y * ay
                              + g[2] * IMU_SIGN_Z * az) / an;
                }

                const float *qs = qa;

                /* 安装方向: 芯片相对板子绕 X 轴转了 180°(Y/Z 反装),
                 * 对应旋转 q_R=(0,1,0,0), 左乘后 q_body = (-x, w, -z, y)。 */
                float w = qs[0], x = qs[1], y = qs[2], z = qs[3];
                if (IMU_SIGN_Y < 0 && IMU_SIGN_Z < 0 && IMU_SIGN_X > 0) {
                    s_quat[0] = -x;
                    s_quat[1] =  w;
                    s_quat[2] = -z;
                    s_quat[3] =  y;
                } else {
                    s_quat[0] = w; s_quat[1] = x; s_quat[2] = y; s_quat[3] = z;
                }
                quat_to_euler(s_quat, &s_roll, &s_pitch, &s_yaw);
            } else {
                s_dmp_bad_norm++;
            }
        }
        return true;
    }

    /* ---- 互补滤波(回退路径) ---- */
    float acc_roll  = atan2f(ay, az) * RAD2DEG;
    float acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;

    const float alpha = IMU_COMP_FILTER_ALPHA;
    s_roll  = alpha * (s_roll  + gx * IMU_DT) + (1.0f - alpha) * acc_roll;
    s_pitch = alpha * (s_pitch + gy * IMU_DT) + (1.0f - alpha) * acc_pitch;
    s_yaw  += gz * IMU_DT;

    if (s_yaw > 180.0f)  s_yaw -= 360.0f;
    if (s_yaw < -180.0f) s_yaw += 360.0f;

    /* 回退路径对外也只给四元数(0x80 的格式固定不变), 由欧拉角反算 */
    {
        float hr = s_roll  * DEG2RAD * 0.5f;
        float hp = s_pitch * DEG2RAD * 0.5f;
        float hy = s_yaw   * DEG2RAD * 0.5f;
        float cr = cosf(hr), sr = sinf(hr);
        float cp = cosf(hp), sp = sinf(hp);
        float cy = cosf(hy), sy = sinf(hy);
        s_quat[0] = cr * cp * cy + sr * sp * sy;
        s_quat[1] = sr * cp * cy - cr * sp * sy;
        s_quat[2] = cr * sp * cy + sr * cp * sy;
        s_quat[3] = cr * cp * sy - sr * sp * cy;
    }

    return true;
}

bool app_imu_dmp_ok(void)
{
    return s_use_dmp;
}

void app_imu_get_quat(float q[4])
{
    q[0] = s_quat[0]; q[1] = s_quat[1]; q[2] = s_quat[2]; q[3] = s_quat[3];
}

float app_imu_gravity_dot(void)
{
    return s_gdot;
}

void app_imu_quat_info(uint8_t *order, uint32_t *samples, float *score0, float *score1)
{
    if (order)   *order = s_q_order;
    if (samples) *samples = s_order_samples;
    if (score0)  *score0 = s_order_score[0];
    if (score1)  *score1 = s_order_score[1];
}

uint32_t app_imu_dmp_bad_norm(void)
{
    return s_dmp_bad_norm;
}

void app_imu_get_gyro(float *gx, float *gy, float *gz)
{
    if (gx) *gx = s_gyro[0];
    if (gy) *gy = s_gyro[1];
    if (gz) *gz = s_gyro[2];
}

void app_imu_get_accel(float *ax, float *ay, float *az)
{
    if (ax) *ax = s_acc[0];
    if (ay) *ay = s_acc[1];
    if (az) *az = s_acc[2];
}

void app_imu_cal_info(int16_t written[3], int16_t readback[3], float bias[3])
{
    for (uint8_t i = 0; i < 3; i++) {
        if (written)  written[i]  = s_hw_off[i];
        if (readback) readback[i] = s_off_readback[i];
        if (bias)     bias[i]     = s_last_bias[i];
    }
}
