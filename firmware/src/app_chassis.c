/**
 * @file app_chassis.c
 * @brief 麦轮底盘运动学解算 + 里程计
 *
 * 轮子编号与安装位置(默认, 与旧工程一致):
 *      M1 = 左前(FL)     M2 = 右前(FR)
 *      M4 = 左后(RL)     M3 = 右后(RR)
 *
 * 逆解(车体速度 -> 四轮线速度):
 *   v1 = vx - vy - k*w      v2 = vx + vy + k*w
 *   v3 = vx - vy + k*w      v4 = vx + vy - k*w
 *   k  = (轴距 + 轮距) / 2
 *
 * 正解(四轮 -> 车体速度), 用于里程计:
 *   vx = (v1+v2+v3+v4)/4
 *   vy = (v2+v4-v1-v3)/4
 *   w  = (v2+v3-v1-v4)/(4k)
 *
 * 若实测方向不对, 改 config.h 里的 CHASSIS_WHEEL_INVERT_x(单个轮子反向)
 * 或 CHASSIS_SWAP_xy(整机 vx/vy 互换), 不必改这里的公式。
 */
#include "config.h"
#include "app.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

#define WHEEL_CIRC_MM (M_PI * CHASSIS_WHEEL_DIAMETER_MM)
#define K_MM          (((CHASSIS_WHEELBASE_MM) + (CHASSIS_TRACK_MM)) * 0.5f)
#define DT_S          0.005f      /* 200 Hz */

static float s_target_vx, s_target_vy, s_target_wz;   /* mm/s, mrad/s */
static float s_vx, s_vy, s_wz;
static float s_x_mm, s_y_mm, s_yaw_rad;
static bool  s_moving_cmd;
static int8_t s_wheel_invert[4] = {
    CHASSIS_WHEEL_INVERT_0, CHASSIS_WHEEL_INVERT_1,
    CHASSIS_WHEEL_INVERT_2, CHASSIS_WHEEL_INVERT_3
};

/* 麦轮"角色" -> 板上电机接口下标 的置换表。
 *
 * 运动学公式是按角色写的, 顺序固定为  FL, FR, RR, RL  (下标 0..3)。
 * 但板上 4 个接口是按左右两列编的:
 *      M1(0) = 左前 FL      M2(1) = 左后 RL
 *      M3(2) = 右前 FR      M4(3) = 右后 RR
 * 所以角色下标 -> 电机下标 = {0, 2, 3, 1}。
 *
 * 这一层只解决"公式算出来的是哪个轮子", 转向补偿在 config.h 的
 * MOTOR_DIR_INVERT_x 里做, 两者互不干扰。 */
static const uint8_t k_role_motor[4] = { 0, 2, 3, 1 };

void app_chassis_init(void)
{
    s_target_vx = s_target_vy = s_target_wz = 0.0f;
    s_vx = s_vy = s_wz = 0.0f;
    s_x_mm = s_y_mm = s_yaw_rad = 0.0f;
    s_moving_cmd = false;
}

void app_chassis_set_velocity(float vx_mm_s, float vy_mm_s, float wz_mrad_s)
{
    if (vx_mm_s >  CHASSIS_MAX_VX_MM_S) vx_mm_s =  CHASSIS_MAX_VX_MM_S;
    if (vx_mm_s < -CHASSIS_MAX_VX_MM_S) vx_mm_s = -CHASSIS_MAX_VX_MM_S;
    if (vy_mm_s >  CHASSIS_MAX_VY_MM_S) vy_mm_s =  CHASSIS_MAX_VY_MM_S;
    if (vy_mm_s < -CHASSIS_MAX_VY_MM_S) vy_mm_s = -CHASSIS_MAX_VY_MM_S;
    if (wz_mrad_s >  CHASSIS_MAX_WZ_MRAD_S) wz_mrad_s =  CHASSIS_MAX_WZ_MRAD_S;
    if (wz_mrad_s < -CHASSIS_MAX_WZ_MRAD_S) wz_mrad_s = -CHASSIS_MAX_WZ_MRAD_S;

    s_target_vx = vx_mm_s;
    s_target_vy = vy_mm_s;
    s_target_wz = wz_mrad_s;
    s_moving_cmd = true;
}

void app_chassis_stop(void)
{
    s_target_vx = s_target_vy = s_target_wz = 0.0f;
    s_moving_cmd = false;
    for (uint8_t i = 0; i < 4; i++) {
        app_motor_set_wheel_target_mm_s(k_role_motor[i], 0.0f);
    }
}

void app_chassis_get_pose(float *x_mm, float *y_mm, float *yaw_rad)
{
    if (x_mm)   *x_mm = s_x_mm;
    if (y_mm)   *y_mm = s_y_mm;
    if (yaw_rad) *yaw_rad = s_yaw_rad;
}

void app_chassis_get_velocity(float *vx_mm_s, float *vy_mm_s, float *wz_mrad_s)
{
    if (vx_mm_s) *vx_mm_s = s_vx;
    if (vy_mm_s) *vy_mm_s = s_vy;
    if (wz_mrad_s) *wz_mrad_s = s_wz * 1000.0f;
}

void app_chassis_reset_odom(void)
{
    s_x_mm = s_y_mm = s_yaw_rad = 0.0f;
}

/* 200 Hz: 下发轮速目标 + 更新里程计 */
void app_chassis_update(void)
{
    /* ---- 逆解: 车体速度 -> 四轮线速度(mm/s) ---- */
    if (s_moving_cmd && app_motor_output_allowed()) {
        float vx = s_target_vx;
        float vy = s_target_vy;
        float w  = s_target_wz * 0.001f;        /* mrad/s -> rad/s */
        float vp = w * K_MM;

        float v[4];
        v[0] = vx - vy - vp;    /* FL */
        v[1] = vx + vy + vp;    /* FR */
        v[2] = vx - vy + vp;    /* RR */
        v[3] = vx + vy - vp;    /* RL */

        for (uint8_t i = 0; i < 4; i++) {
            if (s_wheel_invert[i]) {
                v[i] = -v[i];
            }
            app_motor_set_wheel_target_mm_s(k_role_motor[i], v[i]);
        }
    }

    /* ---- 正解: 四轮实测速度 -> 车体速度(里程计) ---- */
    float wm[4];
    for (uint8_t i = 0; i < 4; i++) {
        wm[i] = app_motor_get_mm_s(k_role_motor[i]);
        if (s_wheel_invert[i]) {
            wm[i] = -wm[i];          /* 逆解时取反过, 正解要还原 */
        }
    }
    float w1 = wm[0], w2 = wm[1], w3 = wm[2], w4 = wm[3];

    s_vx = (w1 + w2 + w3 + w4) * 0.25f;
    s_vy = (w2 + w4 - w1 - w3) * 0.25f;
    s_wz = (w2 + w3 - w1 - w4) / (4.0f * K_MM);   /* rad/s */

    /* ---- 位姿积分(车体坐标系 -> 世界坐标系) ---- */
    float yaw = s_yaw_rad;
    float cy = cosf(yaw), sy = sinf(yaw);
    float dx = (s_vx * cy - s_vy * sy) * DT_S * ODOM_LINEAR_SCALE;
    float dy = (s_vx * sy + s_vy * cy) * DT_S * ODOM_LINEAR_SCALE;

    s_x_mm += dx;
    s_y_mm += dy;
    s_yaw_rad += s_wz * DT_S;

    /* 归一化到 [-π, π] */
    while (s_yaw_rad >  M_PI) s_yaw_rad -= 2.0f * M_PI;
    while (s_yaw_rad < -M_PI) s_yaw_rad += 2.0f * M_PI;
}