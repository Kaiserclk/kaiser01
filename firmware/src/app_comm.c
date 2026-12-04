/**
 * @file app_comm.c
 * @brief 上位机协议解析与命令分发
 *
 * 主循环里反复调用 app_comm_poll():
 *   1. 把 USART3 收到的字节喂给解析器
 *   2. 收到完整帧就分发执行, 并回一帧应答(payload[0] = 状态码)
 *   3. 顺带把总线舵机的异步读结果回给上位机
 */
#include "config.h"
#include "app.h"
#include "protocol.h"
#include "bsp_uart.h"
#include "app_arm.h"
#include "app_tasks.h"
#include "bsp_mpu6050_dmp.h"
#include "bsp_mpu6050.h"
#include "scheduler.h"
#include "board.h"
#include <string.h>
#include "fault.h"

static proto_parser_t s_parser;
static uint8_t  s_tx_buf[COMM_FRAME_MAX_PAYLOAD + PROTO_OVERHEAD];
static uint8_t  s_rsp[COMM_FRAME_MAX_PAYLOAD];

static uint8_t  s_stream_imu_hz  = STREAM_IMU_DEFAULT_HZ;
static uint8_t  s_stream_odom_hz = STREAM_ODOM_DEFAULT_HZ;
static uint8_t  s_stream_stat_hz = STREAM_STATUS_DEFAULT_HZ;
static uint8_t  s_stream_arm_hz   = STREAM_ARM_DEFAULT_HZ;
static uint8_t  s_stream_wheel_hz = STREAM_WHEEL_DEFAULT_HZ;

static uint32_t s_next_imu_ms, s_next_odom_ms, s_next_stat_ms, s_next_arm_ms, s_next_wheel_ms;

static uint32_t s_rx_frames, s_tx_frames, s_crc_errors;

void app_comm_init(void)
{
    proto_parser_init(&s_parser);
    s_rx_frames = s_tx_frames = s_crc_errors = 0;

    uint32_t now = sched_ms();
    s_next_imu_ms  = now;
    s_next_odom_ms = now;
    s_next_stat_ms = now;
    s_next_arm_ms  = now;
    s_next_wheel_ms = now;

    /* 允许 USART6 的 TC 回调驱动舵机状态机 */
    extern void app_servo_register_callbacks(void);
    app_servo_register_callbacks();
}

static void send_frame(uint8_t msg_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
    uint32_t n = proto_encode(s_tx_buf, sizeof(s_tx_buf), msg_id, seq, payload, len);
    if (n) {
        comm_send(s_tx_buf, (uint16_t)n);
        s_tx_frames++;
    }
}

static void send_status(uint8_t msg_id, uint8_t seq, proto_status_t st)
{
    uint8_t p = (uint8_t)st;
    send_frame(msg_id, seq, &p, 1);
}

/* ============================ 命令处理 ============================ */
static void handle_frame(const proto_frame_t *f)
{
    const uint8_t *p = f->payload;
    uint16_t len = f->len;

    s_rx_frames++;

    switch (f->msg_id) {

    case MSG_PING: {
        s_rsp[0] = PROTO_OK;
        wr_u16(&s_rsp[1], FW_VERSION_WORD);
        s_rsp[3] = HW_VERSION;
        send_frame(f->msg_id, f->seq, s_rsp, 4);
        break;
    }

    case MSG_GET_INFO: {
        s_rsp[0] = PROTO_OK;
        wr_u16(&s_rsp[1], FW_VERSION_WORD);
        s_rsp[3] = HW_VERSION;
        const char *name = "RRC-V11";
        memcpy(&s_rsp[4], name, 7);
        s_rsp[11] = 0;
        send_frame(f->msg_id, f->seq, s_rsp, 12);
        break;
    }

    /* 负载 3~6 字节(向后兼容旧上位机):
     *   u8 imu_hz, u8 odom_hz, u8 stat_hz
     *   [u8 wheel_hz, u8 arm_hz, u8 arm_scan_hz]  -- 0x84/0x83/后台扫描 */
    case MSG_SET_STREAM: {
        if (len < 3 || len > 6) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        s_stream_imu_hz  = p[0];
        s_stream_odom_hz = p[1];
        s_stream_stat_hz = p[2];
        if (len >= 4) { s_stream_wheel_hz = p[3]; s_next_wheel_ms = sched_ms(); }
        if (len >= 5) { s_stream_arm_hz   = p[4]; s_next_arm_ms   = sched_ms(); }
        if (len >= 6) { app_arm_set_scan_hz(p[5]); }
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_GET_DEBUG: {
        const volatile fault_info_t *fi = fault_get();
        s_rsp[0] = PROTO_OK;
        wr_u32(&s_rsp[1], fi->count);
        wr_u32(&s_rsp[5], fi->pc);
        wr_u32(&s_rsp[9], fi->lr);
        wr_u32(&s_rsp[13], fi->cfsr);
        wr_u32(&s_rsp[17], fi->hfsr);
        wr_u32(&s_rsp[21], fi->mmfar);
        wr_u32(&s_rsp[25], fi->bfar);
        wr_u32(&s_rsp[29], fi->exc_return);
        send_frame(f->msg_id, f->seq, s_rsp, 33);
        break;
    }

    case MSG_GET_TASKS: {
        uint8_t n = app_tasks_snapshot(s_rsp, sizeof(s_rsp));
        send_frame(f->msg_id, f->seq, s_rsp, n);
        break;
    }

    case MSG_GET_STATUS: {
        uint32_t flags = app_safety_get_flags() | app_comm_get_flags();
        s_rsp[0] = PROTO_OK;
        wr_u16(&s_rsp[1], app_battery_mv());
        wr_u32(&s_rsp[3], flags);
        s_rsp[7] = app_imu_ok() ? 1 : 0;
        send_frame(f->msg_id, f->seq, s_rsp, 8);
        break;
    }

    case MSG_GET_BATTERY: {
        s_rsp[0] = PROTO_OK;
        wr_u16(&s_rsp[1], app_battery_mv());
        s_rsp[3] = app_battery_percent();
        send_frame(f->msg_id, f->seq, s_rsp, 4);
        break;
    }

    case MSG_SET_LED: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        app_led_set_mode(p[0]);
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* 负载: ASCII 字符串(不含结尾 0), 最长 15 字节 —— 上位机自己的 IP,
     * 显示在 OLED 首页第一行。上位机启动时发一次, 之后每分钟重发,
     * 固件不持久化(掉电丢, 重连后重发即可)。 */
    case MSG_SET_HOST_IP: {
        if (len < 1 || len > 15) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        char ip[16];
        memcpy(ip, p, len);
        ip[len] = 0;
        app_ui_set_host_ip(ip);
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* ---------------- 电机 / 底盘 ---------------- */
    case MSG_SET_WHEEL_SPEED: {
        if (len != 8) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        if (!app_motor_is_enabled()) { send_status(f->msg_id, f->seq, PROTO_ERR_MOTOR_DISABLED); break; }
        /* 先收回底盘层的控制权: 只要 s_moving_cmd 还是 true, 200 Hz 的
         * app_chassis_update() 每 5 ms 就会把四个轮速目标改回车体速度解算值,
         * 这里刚写进去的单轮目标会被立刻覆盖(表现为"wheel-set 返回 OK 但轮子不动")。 */
        app_chassis_stop();
        for (uint8_t i = 0; i < 4; i++) {
            app_motor_set_wheel_target_mm_s(i, (float)rd_i16(&p[i * 2]));
        }
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_GET_WHEEL_SPEED: {
        s_rsp[0] = PROTO_OK;
        for (uint8_t i = 0; i < 4; i++) {
            float v = app_motor_get_mm_s(i);
            if (v > 32767.0f) v = 32767.0f;
            if (v < -32768.0f) v = -32768.0f;
            wr_i16(&s_rsp[1 + i * 2], (int16_t)v);
        }
        send_frame(f->msg_id, f->seq, s_rsp, 9);
        break;
    }

    case MSG_SET_WHEEL_DUTY: {
        if (len != 8) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        if (!app_motor_is_enabled()) { send_status(f->msg_id, f->seq, PROTO_ERR_MOTOR_DISABLED); break; }
        /* 同上: 底盘层还会把 open_loop 标志清掉, 开环占空比根本进不去 */
        app_chassis_stop();
        for (uint8_t i = 0; i < 4; i++) {
            app_motor_set_open_duty(i, (float)rd_i16(&p[i * 2]) / 1000.0f);
        }
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_SET_PID: {
        if (len != 12) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        app_motor_set_pid(rd_f32(&p[0]), rd_f32(&p[4]), rd_f32(&p[8]));
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_GET_PID: {
        float kp, ki, kd;
        app_motor_get_pid(&kp, &ki, &kd);
        s_rsp[0] = PROTO_OK;
        wr_f32(&s_rsp[1], kp);
        wr_f32(&s_rsp[5], ki);
        wr_f32(&s_rsp[9], kd);
        send_frame(f->msg_id, f->seq, s_rsp, 13);
        break;
    }

    case MSG_SET_VELOCITY: {
        if (len != 6) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        if (!app_motor_is_enabled()) { send_status(f->msg_id, f->seq, PROTO_ERR_MOTOR_DISABLED); break; }
        app_chassis_set_velocity((float)rd_i16(&p[0]), (float)rd_i16(&p[2]), (float)rd_i16(&p[4]));
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_GET_ODOM: {
        float x, y, yaw, vx, vy, wz;
        app_chassis_get_pose(&x, &y, &yaw);
        app_chassis_get_velocity(&vx, &vy, &wz);
        s_rsp[0] = PROTO_OK;
        wr_i32(&s_rsp[1], (int32_t)x);
        wr_i32(&s_rsp[5], (int32_t)y);
        wr_i32(&s_rsp[9], (int32_t)(yaw * 1000.0f));
        wr_i16(&s_rsp[13], (int16_t)vx);
        wr_i16(&s_rsp[15], (int16_t)vy);
        wr_i16(&s_rsp[17], (int16_t)wz);
        send_frame(f->msg_id, f->seq, s_rsp, 19);
        break;
    }

    case MSG_RESET_ODOM: {
        app_chassis_reset_odom();
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* ---------------- 总线舵机 ---------------- */
    case MSG_SERVO_SET: {
        if (len != 5) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        uint8_t id = p[0];
        int16_t pos = rd_i16(&p[1]);
        uint16_t t = rd_u16(&p[3]);
        if (pos < 0 || pos > 1000 || id > SERVO_ID_MAX) {
            send_status(f->msg_id, f->seq, PROTO_ERR_BAD_PARAM);
            break;
        }
        int r = app_servo_queue_move(id, (uint16_t)pos, t);
        send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
        break;
    }

    case MSG_SERVO_SET_MULTI: {
        if (len < 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        uint8_t n = p[0];
        if (len != (uint16_t)(1 + n * 5) || n > 8) {
            send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH);
            break;
        }
        uint8_t  ids[8];
        uint16_t pos[8], tm[8];
        for (uint8_t i = 0; i < n; i++) {
            ids[i] = p[1 + i * 5];
            pos[i] = (uint16_t)rd_i16(&p[1 + i * 5 + 1]);
            tm[i]  = rd_u16(&p[1 + i * 5 + 3]);
        }
        int r = app_servo_queue_move_multi(n, ids, pos, tm);
        send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
        break;
    }

    case MSG_SERVO_READ: {
        if (len != 2) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        int r = app_servo_queue_read(p[0], p[1], f->seq);
        if (r != 0) {
            send_status(f->msg_id, f->seq, PROTO_ERR_BUSY);
        }
        /* 成功时结果异步到达, 在 poll 里回帧 */
        break;
    }

    case MSG_SERVO_TORQUE: {
        if (len != 2) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        int r = app_servo_queue_torque(p[0], p[1] != 0);
        send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
        break;
    }

    /* ---------------- 机械臂关节层(角度制) ---------------- */
    /* 请求: u8 n, 然后 n 组 { u8 joint, i16 deg×10, u16 speed×10 (度/秒) }
     * 应答: u8 status, u16 统一插补时间(ms) */
    case MSG_ARM_MOVE: {
        if (len < 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        uint8_t n = p[0];
        if (n == 0 || n > ARM_MAX_JOINTS || len != (uint16_t)(1 + n * 5)) {
            send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH);
            break;
        }
        uint8_t joints[ARM_MAX_JOINTS];
        float   degs[ARM_MAX_JOINTS];
        float   speed = 0.0f;
        bool    bad   = false;
        for (uint8_t i = 0; i < n; i++) {
            const uint8_t *q = &p[1 + i * 5];
            joints[i] = q[0];
            degs[i]   = (float)rd_i16(&q[1]) / 10.0f;
            uint16_t sp = rd_u16(&q[3]);
            if (sp != 0) {
                speed = (float)sp / 10.0f;
            }
            if (joints[i] >= ARM_MAX_JOINTS) {
                bad = true;
            }
        }
        if (bad) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_PARAM); break; }
        if (speed <= 0.0f) {
            speed = 60.0f;                 /* 没给速度就用 60 度/秒 */
        }
        int r = (n == 1) ? app_arm_move_deg(joints[0], degs[0], speed)
                         : app_arm_move_deg_multi(n, joints, degs, speed);
        if (r != 0) {
            send_status(f->msg_id, f->seq, (r == -2) ? PROTO_ERR_BUSY : PROTO_ERR_BAD_PARAM);
            break;
        }
        s_rsp[0] = PROTO_OK;
        wr_u16(&s_rsp[1], app_arm_last_time_ms());
        send_frame(f->msg_id, f->seq, s_rsp, 3);
        break;
    }

    /* 请求: u8 joint (0xFF = 全部)
     * 应答: u8 status, u8 n, 然后 n 组 { u8 joint, i16 deg×10, i16 raw, u8 flags }
     *       flags bit0 = 有过实际回读, bit1 = 该关节未配置 */
    case MSG_ARM_GET: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        uint8_t total = app_arm_joint_count();
        uint8_t j0 = 0, j1 = total;
        if (p[0] != 0xFFU) {
            if (p[0] >= total) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_PARAM); break; }
            j0 = p[0];
            j1 = (uint8_t)(p[0] + 1U);
        }
        s_rsp[0] = PROTO_OK;
        uint8_t k = 0;
        for (uint8_t i = j0; i < j1; i++) {
            arm_joint_state_t st;
            arm_cfg_view_t    cfg;
            if (!app_arm_joint_state(i, &st)) {
                continue;
            }
            uint8_t *o = &s_rsp[2 + k * 6];
            float deg  = st.act_valid ? st.deg_act : st.deg_cmd;
            int16_t raw = st.act_valid ? st.raw_act : st.raw_cmd;
            o[0] = i;
            wr_i16(&o[1], (int16_t)(deg * 10.0f));
            wr_i16(&o[3], raw);
            o[5] = (uint8_t)((st.act_valid ? 0x01U : 0U)
                             | (app_arm_joint_cfg(i, &cfg) ? 0U : 0x02U));
            k++;
        }
        s_rsp[1] = k;
        send_frame(f->msg_id, f->seq, s_rsp, (uint16_t)(2 + k * 6));
        break;
    }

    /* 请求: u8 joint, u8 servo_id, i16 raw_min, i16 raw_max, i16 deg_min×10, i16 deg_max×10
     * 立即生效; Flash 写入在后台完成(擦除 128 KB 扇区要 ~1 s, 不能挡住应答)。
     * 电机使能时返回 0x07 NOT_READY —— 擦除期间 CPU 停摆, 电机环会丢控制。 */
    case MSG_ARM_CONFIG: {
        if (len != 10) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        int r = app_arm_set_cfg(p[0], p[1], rd_i16(&p[2]), rd_i16(&p[4]),
                                (float)rd_i16(&p[6]) / 10.0f,
                                (float)rd_i16(&p[8]) / 10.0f);
        if (r == 0) {
            send_status(f->msg_id, f->seq, PROTO_OK);
        } else if (r == -3) {
            send_status(f->msg_id, f->seq, PROTO_ERR_NOT_READY);
        } else {
            send_status(f->msg_id, f->seq, PROTO_ERR_BAD_PARAM);
        }
        break;
    }

    /* 恢复出厂标定并写 Flash */
    case MSG_ARM_DEFAULTS: {
        int r = app_arm_restore_defaults();
        if (r == 0) {
            send_status(f->msg_id, f->seq, PROTO_OK);
        } else if (r == -3) {
            send_status(f->msg_id, f->seq, PROTO_ERR_NOT_READY);
        } else {
            send_status(f->msg_id, f->seq, PROTO_ERR_INTERNAL);
        }
        break;
    }

    /* 请求: u8 hz —— 后台回读扫描频率, 0 = 关闭 */
    case MSG_ARM_SCAN: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        app_arm_set_scan_hz(p[0]);
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* 标定存储状态: u8 pending, u8 last_save_rc, u8 scan_hz, u8 joint_count */
    case MSG_ARM_CFG_STATUS: {
        s_rsp[0] = PROTO_OK;
        s_rsp[1] = app_arm_commit_pending() ? 1U : 0U;
        s_rsp[2] = (uint8_t)(int8_t)app_arm_last_save_result();
        s_rsp[3] = app_arm_scan_hz();
        s_rsp[4] = app_arm_joint_count();
        send_frame(f->msg_id, f->seq, s_rsp, 5);
        break;
    }

    /* 读回全部关节标定: u8 status, u8 n,
     *                       n × { u8 joint, u8 servo_id, i16 raw_min, i16 raw_max,
     *                             i16 deg_min×10, i16 deg_max×10 }
     * 上位机拿它来同步限位(不然改完固件标定还得手改 yaml), 也算"当前中位"的依据。 */
    case MSG_ARM_GET_CONFIG: {
        uint8_t total = app_arm_joint_count();
        uint8_t k = 0;
        s_rsp[0] = PROTO_OK;
        for (uint8_t i = 0; i < total && k < ARM_MAX_JOINTS; i++) {
            arm_cfg_view_t cfg;
            if (!app_arm_joint_cfg(i, &cfg)) {
                continue;
            }
            uint8_t *o = &s_rsp[2 + k * 10];
            o[0] = i;
            o[1] = cfg.servo_id;
            wr_i16(&o[2], cfg.raw_min);
            wr_i16(&o[4], cfg.raw_max);
            wr_i16(&o[6], (int16_t)(cfg.deg_min * 10.0f));
            wr_i16(&o[8], (int16_t)(cfg.deg_max * 10.0f));
            k++;
        }
        s_rsp[1] = k;
        send_frame(f->msg_id, f->seq, s_rsp, (uint16_t)(2 + k * 10));
        break;
    }

    /* 调试/测试: u8 action
     *   0 = 仅预设(cmd 7): 后跟 u8 n + n×{u8 joint, i16 deg×10, u16 time_ms}
     *   1 = 广播启动(cmd 11)
     *   2 = 广播停止(cmd 12)
     *   3 = 队列状态
     * 应答: action 0 -> status + u16 最大 time_ms; action 3 -> status + busy + space */
    case MSG_ARM_SYNC: {
        if (len < 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        uint8_t action = p[0];

        if (action == 0) {
            if (len < 2) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
            uint8_t n = p[1];
            if (n == 0 || n > ARM_MAX_JOINTS || len != (uint16_t)(2 + n * 5)) {
                send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH);
                break;
            }
            uint16_t tmax = 0;
            bool bad = false;
            app_servo_sync_begin();
            for (uint8_t i = 0; i < n; i++) {
                const uint8_t *q = &p[2 + i * 5];
                float deg = (float)rd_i16(&q[1]) / 10.0f;
                uint16_t t = rd_u16(&q[3]);
                if (t > tmax) {
                    tmax = t;
                }
                int r = app_arm_queue_preset_deg(q[0], deg, t);
                if (r != 0) {
                    send_status(f->msg_id, f->seq,
                                (r == -2) ? PROTO_ERR_BUSY : PROTO_ERR_BAD_PARAM);
                    bad = true;
                    break;
                }
            }
            if (!bad) {
                s_rsp[0] = PROTO_OK;
                wr_u16(&s_rsp[1], tmax);
                send_frame(f->msg_id, f->seq, s_rsp, 3);
            }
            break;
        }

        if (action == 1) {
            /* 可选第二个字节 = 指定 ID; 不带则广播 254 */
            uint8_t sid = (len >= 2) ? p[1] : SERVO_ID_BROADCAST;
            int r = app_servo_queue_start(sid);
            send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
            break;
        }
        if (action == 2) {
            int r = app_servo_queue_stop_all();
            send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
            break;
        }
        if (action == 3) {
            s_rsp[0] = PROTO_OK;
            s_rsp[1] = app_servo_busy() ? 1U : 0U;
            s_rsp[2] = app_servo_queue_space();
            send_frame(f->msg_id, f->seq, s_rsp, 3);
            break;
        }
        send_status(f->msg_id, f->seq, PROTO_ERR_BAD_PARAM);
        break;
    }

    /* 请求: u8 joint (0xFF = 全部) —— 排队向舵机读实际位置, 结果进状态缓存 */
    case MSG_ARM_READ: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        int r = app_arm_request_read(p[0]);
        send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
        break;
    }

    /* 请求: u8 on —— 全部关节上扭矩(1)/掉扭矩(0) */
    case MSG_ARM_TORQUE: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        int r = app_arm_set_torque(p[0] != 0);
        send_status(f->msg_id, f->seq, (r == 0) ? PROTO_OK : PROTO_ERR_BUSY);
        break;
    }

    /* 请求: u8 hz (0 = 关) */
    case MSG_ARM_STREAM_CFG: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        s_stream_arm_hz = p[0];
        s_next_arm_ms = sched_ms();
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* ---------------- IMU 四元数(DMP) ---------------- */
    /* 应答: u8 status, u8 source(0=互补滤波 1=DMP), f32 w,x,y,z,
     *       f32 ax,ay,az [g], f32 gx,gy,gz [deg/s] */
    case MSG_IMU_QUAT: {
        float q[4], ax, ay, az, gx, gy, gz;
        app_imu_get_quat(q);
        app_imu_get_accel(&ax, &ay, &az);
        app_imu_get_gyro(&gx, &gy, &gz);
        s_rsp[0] = app_imu_ok() ? PROTO_OK : PROTO_ERR_NOT_READY;
        s_rsp[1] = app_imu_dmp_ok() ? 1U : 0U;
        for (uint8_t i = 0; i < 4; i++) {
            wr_f32(&s_rsp[2 + i * 4], q[i]);
        }
        wr_f32(&s_rsp[18], ax);
        wr_f32(&s_rsp[22], ay);
        wr_f32(&s_rsp[26], az);
        wr_f32(&s_rsp[30], gx);
        wr_f32(&s_rsp[34], gy);
        wr_f32(&s_rsp[38], gz);
        send_frame(f->msg_id, f->seq, s_rsp, 42);
        break;
    }

    /* 应答: status, dmp_ok(u8), bad_norm(u32), packets(u16), fifo_err(u16), i2c_err(u16),
     *       order(u8), samples(u32), score0(f32), score1(f32), gravity_dot(f32) */
    case MSG_IMU_DIAG: {
        uint16_t packets, fifo_err, i2c_err;
        uint8_t  order;
        uint32_t samples;
        float    sc0, sc1;
        bsp_dmp_stats(&packets, &fifo_err, &i2c_err);
        app_imu_quat_info(&order, &samples, &sc0, &sc1);
        s_rsp[0] = PROTO_OK;
        s_rsp[1] = app_imu_dmp_ok() ? 1U : 0U;
        wr_u32(&s_rsp[2], app_imu_dmp_bad_norm());
        wr_u16(&s_rsp[6], packets);
        wr_u16(&s_rsp[8], fifo_err);
        wr_u16(&s_rsp[10], i2c_err);
        s_rsp[12] = order;
        wr_u32(&s_rsp[13], samples);
        wr_f32(&s_rsp[17], sc0);
        wr_f32(&s_rsp[21], sc1);
        wr_f32(&s_rsp[25], app_imu_gravity_dot());
        {
            int16_t wo[3], ro[3];
            float b[3];
            app_imu_cal_info(wo, ro, b);
            for (uint8_t i = 0; i < 3; i++) {
                wr_i16(&s_rsp[29 + i * 2], wo[i]);
                wr_i16(&s_rsp[35 + i * 2], ro[i]);
                wr_f32(&s_rsp[41 + i * 4], b[i]);
            }
        }
        send_frame(f->msg_id, f->seq, s_rsp, 53);
        break;
    }

    /* 调试: u8 status, u8 ok, 42 字节原始包 */
    case MSG_IMU_RAWPKT: {
        s_rsp[0] = PROTO_OK;
        s_rsp[1] = bsp_dmp_last_packet(&s_rsp[2]) ? 1U : 0U;
        send_frame(f->msg_id, f->seq, s_rsp, 44);
        break;
    }

    /* 调试: u8 status, u8 whoami, u32 mpu_i2c_err, u8 scan_n, u8 addrs[scan_n] */
    case MSG_I2C_SCAN: {
        uint8_t addrs[16];
        uint8_t n = board_i2c_scan(addrs, sizeof(addrs));
        if (n > sizeof(addrs)) {
            n = sizeof(addrs);
        }
        s_rsp[0] = PROTO_OK;
        s_rsp[1] = bsp_mpu6050_whoami();
        wr_u32(&s_rsp[2], bsp_mpu6050_error_count());
        s_rsp[6] = n;
        for (uint8_t i = 0; i < n && i < sizeof(addrs); i++) {
            s_rsp[7 + i] = addrs[i];
        }
        send_frame(f->msg_id, f->seq, s_rsp, (uint16_t)(7 + n));
        break;
    }

    /* ---------------- IMU ---------------- */
    case MSG_IMU_CALIBRATE: {
        app_imu_start_calibration();
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* ---------------- 人机 ---------------- */
    case MSG_BUZZER: {
        if (len != 4) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        app_buzzer_tone(rd_u16(&p[0]), rd_u16(&p[2]));
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_LCD_PAGE: {
        if (len != 1) { send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH); break; }
        app_ui_set_page(p[0]);
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    /* ---------------- 安全 ---------------- */
    case MSG_MOTOR_ENABLE: {
        if (len == 1) {
            if (p[0]) app_safety_on_enable();
            app_motor_enable(p[0] != 0);
            send_status(f->msg_id, f->seq, PROTO_OK);
        } else if (len == 3) {
            if (p[0]) app_safety_on_enable();
            app_motor_enable(p[0] != 0);
            app_safety_set_timeout(rd_u16(&p[1]));
            send_status(f->msg_id, f->seq, PROTO_OK);
        } else {
            send_status(f->msg_id, f->seq, PROTO_ERR_BAD_LENGTH);
        }
        break;
    }

    case MSG_EMERGENCY_STOP: {
        app_safety_estop();
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    case MSG_CLEAR_FAULT: {
        app_safety_clear_fault();
        send_status(f->msg_id, f->seq, PROTO_OK);
        break;
    }

    default:
        send_status(f->msg_id, f->seq, PROTO_ERR_UNKNOWN_MSG);
        break;
    }
}

/* ============================ 主循环调用 ============================ */
void app_comm_poll(void)
{
    uint8_t buf[64];

    /* 1) 收字节并解析 */
    uint16_t n;
    while ((n = comm_rx_read(buf, sizeof(buf))) > 0) {
        for (uint16_t i = 0; i < n; i++) {
            if (proto_parser_feed(&s_parser, buf[i])) {
                app_safety_note_host_frame();
                handle_frame(&s_parser.frame);
            }
        }
    }
    s_crc_errors = s_parser.stat_crc_err;

    /* 2) 总线舵机的异步读结果 -> 回帧 */
    uint8_t id, what, seq;
    int16_t val;
    bool ok, internal;
    while (app_servo_take_result(&id, &what, &val, &seq, &ok, &internal)) {
        if (internal) {
            continue;          /* 后台扫描的结果只进缓存, 不主动回帧 */
        }
        s_rsp[0] = ok ? PROTO_OK : PROTO_ERR_TIMEOUT;
        s_rsp[1] = id;
        s_rsp[2] = what;
        wr_i16(&s_rsp[3], val);
        send_frame(MSG_SERVO_READ, seq, s_rsp, 5);
    }
}

/* ============================ 流式上报 ============================ */
void app_comm_stream_tick(void)
{
    uint32_t now = sched_ms();

    /* 0x80 IMU_STREAM: 四元数 + 线加速度(m/s²) + 角速度(rad/s)
     * 正好对应 ROS sensor_msgs/Imu 的 orientation / linear_acceleration /
     * angular_velocity, 上层不用再做欧拉角换算。 */
    if (s_stream_imu_hz && (int32_t)(now - s_next_imu_ms) >= 0) {
        float q[4], ax, ay, az, gx, gy, gz;
        const float G = 9.80665f;
        const float D2R = 0.017453292519943295f;
        app_imu_get_quat(q);
        app_imu_get_accel(&ax, &ay, &az);
        app_imu_get_gyro(&gx, &gy, &gz);
        wr_f32(&s_rsp[0],  q[0]);
        wr_f32(&s_rsp[4],  q[1]);
        wr_f32(&s_rsp[8],  q[2]);
        wr_f32(&s_rsp[12], q[3]);
        wr_f32(&s_rsp[16], ax * G);
        wr_f32(&s_rsp[20], ay * G);
        wr_f32(&s_rsp[24], az * G);
        wr_f32(&s_rsp[28], gx * D2R);
        wr_f32(&s_rsp[32], gy * D2R);
        wr_f32(&s_rsp[36], gz * D2R);
        send_frame(MSG_IMU_STREAM, 0, s_rsp, 40);
        s_next_imu_ms += (1000U / s_stream_imu_hz);
        if ((int32_t)(now - s_next_imu_ms) > 100) {
            s_next_imu_ms = now + (1000U / s_stream_imu_hz);
        }
    }

    if (s_stream_odom_hz && (int32_t)(now - s_next_odom_ms) >= 0) {
        float x, y, yaw, vx, vy, wz;
        app_chassis_get_pose(&x, &y, &yaw);
        app_chassis_get_velocity(&vx, &vy, &wz);
        wr_i32(&s_rsp[0], (int32_t)x);
        wr_i32(&s_rsp[4], (int32_t)y);
        wr_i32(&s_rsp[8], (int32_t)(yaw * 1000.0f));
        wr_i16(&s_rsp[12], (int16_t)vx);
        wr_i16(&s_rsp[14], (int16_t)vy);
        wr_i16(&s_rsp[16], (int16_t)wz);
        for (uint8_t i = 0; i < 4; i++) {
            wr_i16(&s_rsp[18 + i * 2], (int16_t)app_motor_get_mm_s(i));
        }
        send_frame(MSG_ODOM_STREAM, 0, s_rsp, 26);
        s_next_odom_ms += (1000U / s_stream_odom_hz);
        if ((int32_t)(now - s_next_odom_ms) > 100) {
            s_next_odom_ms = now + (1000U / s_stream_odom_hz);
        }
    }

    if (s_stream_stat_hz && (int32_t)(now - s_next_stat_ms) >= 0) {
        uint32_t flags = app_safety_get_flags() | app_comm_get_flags();
        wr_u16(&s_rsp[0], app_battery_mv());
        wr_u32(&s_rsp[2], flags);
        send_frame(MSG_STATUS_STREAM, 0, s_rsp, 6);
        s_next_stat_ms += (1000U / s_stream_stat_hz);
        if ((int32_t)(now - s_next_stat_ms) > 100) {
            s_next_stat_ms = now + (1000U / s_stream_stat_hz);
        }
    }

    /* 0x83: 机械臂关节角流 (u8 n, n 组 { u8 joint, i16 deg×10 }) */
    if (s_stream_arm_hz && (int32_t)(now - s_next_arm_ms) >= 0) {
        arm_joint_state_t st[ARM_MAX_JOINTS];
        uint8_t n = 0;
        app_arm_any_state(st, ARM_MAX_JOINTS, &n);
        s_rsp[0] = n;
        for (uint8_t i = 0; i < n; i++) {
            uint8_t *o = &s_rsp[1 + i * 3];
            float deg = st[i].act_valid ? st[i].deg_act : st[i].deg_cmd;
            o[0] = st[i].joint;
            wr_i16(&o[1], (int16_t)(deg * 10.0f));
        }
        send_frame(MSG_ARM_STREAM, 0, s_rsp, (uint16_t)(1 + n * 3));
        s_next_arm_ms += (1000U / s_stream_arm_hz);
        if ((int32_t)(now - s_next_arm_ms) > 100) {
            s_next_arm_ms = now + (1000U / s_stream_arm_hz);
        }
    }

    /* 0x84: 轮速 + 累计编码器计数(供上位机自己算里程计)
     *   u32 uptime_ms | u16 boot_id | u8 reset_cause | u8 flags
     *   i32 ticks[4]  | i16 mm_s[4]
     * 四路计数在 app_motor_snapshot() 里原子取出, 不会出现半新半旧的组合。 */
    if (s_stream_wheel_hz && (int32_t)(now - s_next_wheel_ms) >= 0) {
        int32_t ticks[4];
        float   mm[4];
        app_motor_snapshot(ticks, mm);

        wr_u32(&s_rsp[0], now);
        wr_u16(&s_rsp[4], board_boot_id());
        s_rsp[6] = board_reset_cause();
        s_rsp[7] = (uint8_t)((app_motor_is_enabled() ? 0x01U : 0U)
                             | (app_motor_runaway_detected() ? 0x02U : 0U));
        for (uint8_t i = 0; i < 4; i++) {
            wr_i32(&s_rsp[8 + i * 4], ticks[i]);
        }
        for (uint8_t i = 0; i < 4; i++) {
            wr_i16(&s_rsp[24 + i * 2], (int16_t)mm[i]);
        }
        send_frame(MSG_WHEEL_STREAM, 0, s_rsp, 32);

        s_next_wheel_ms += (1000U / s_stream_wheel_hz);
        if ((int32_t)(now - s_next_wheel_ms) > 100) {
            s_next_wheel_ms = now + (1000U / s_stream_wheel_hz);
        }
    }
}

uint32_t app_comm_get_flags(void)
{
    uint32_t f = 0;
    if (app_servo_busy()) {
        f |= FLAG_SERVO_BUSY;
    }
    return f;
}

void app_comm_note_host_activity(void)
{
    app_safety_note_host_frame();
}

uint32_t app_comm_stats(uint32_t *crc_err, uint32_t *tx)
{
    if (crc_err) *crc_err = s_crc_errors;
    if (tx) *tx = s_tx_frames;
    return s_rx_frames;
}