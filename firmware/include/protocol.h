/**
 * @file protocol.h
 * @brief RRC 控制板 <-> 上位机(ROS) 通信协议
 *
 * ======================== 帧格式 ========================
 *
 *  偏移  长度  字段
 *   0     1    SOF1 = 0xA5
 *   1     1    SOF2 = 0x5A
 *   2     1    msg_id        消息号
 *   3     1    seq           请求序号, 由上位机递增; 应答原样回带; 流式上报固定 0
 *   4     1    len_lo        负载长度低字节
 *   5     1    len_hi        负载长度高字节
 *   6    len   payload       负载
 *  6+len   1    crc_lo
 *  7+len   1    crc_hi        CRC16-CCITT-FALSE, 覆盖 msg_id..payload 末尾
 *
 *  - 多字节数值一律 **小端序(Little-Endian)**。
 *  - f32 为 IEEE-754 单精度。
 *  - 应答帧: msg_id 与请求相同, payload[0] 固定为状态码(见 proto_status_t)。
 *  - 流式上报: msg_id >= 0x80, 无状态码, seq = 0。
 *  - 收到 CRC 错误的帧 **静默丢弃**, 不回错误(避免总线风暴)。
 *
 * ======================== 典型交互 ========================
 *
 * 上位机 -> 板卡:  A5 5A 01 00 00 00 CRC_L CRC_H          (PING)
 * 板卡 -> 上位机:  A5 5A 01 00 03 00 00 00 01 CRC_L CRC_H (status=0, fw=0x0100, hw=0x11)
 *
 * ======================== 安全 ========================
 *  上电默认电机**不使能**。必须先发 0x70 MOTOR_ENABLE 使能, 并持续下发控制指令;
 *  超过 timeout_ms 没有任何有效帧, 固件自动停车并清使能。
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

/* ============================ 帧常量 ============================ */
#define PROTO_SOF1              0xA5
#define PROTO_SOF2              0x5A
#define PROTO_HEADER_LEN        6      /* SOF1 SOF2 ID SEQ LEN_L LEN_H */
#define PROTO_CRC_LEN           2
#define PROTO_OVERHEAD          (PROTO_HEADER_LEN + PROTO_CRC_LEN)

/* ============================ 状态码 ============================ */
typedef enum {
    PROTO_OK                = 0x00,
    PROTO_ERR_UNKNOWN_MSG   = 0x01,  /* 不支持的消息号 */
    PROTO_ERR_BAD_LENGTH    = 0x02,  /* 负载长度不对 */
    PROTO_ERR_BAD_PARAM     = 0x03,  /* 参数越界 */
    PROTO_ERR_MOTOR_DISABLED= 0x04,  /* 电机未使能 */
    PROTO_ERR_TIMEOUT       = 0x05,  /* 设备应答超时(如总线舵机) */
    PROTO_ERR_BUSY          = 0x06,  /* 设备忙 */
    PROTO_ERR_NOT_READY     = 0x07,  /* 外设未就绪 */
    PROTO_ERR_CRC           = 0x08,  /* CRC 错(仅内部统计, 不外发) */
    PROTO_ERR_INTERNAL      = 0x09,
} proto_status_t;

/* ============================ 消息号 ============================ */
/* --- 系统类 --- */
#define MSG_PING                0x01
#define MSG_GET_INFO            0x02
#define MSG_SET_STREAM          0x03
#define MSG_GET_DEBUG           0x04   /* 崩溃现场/启动计数, 调试用 */
#define MSG_GET_TASKS           0x05   /* RTOS 任务状态: 名字/剩余栈/状态 */
#define MSG_GET_STATUS          0x10
#define MSG_GET_BATTERY         0x11
#define MSG_SET_LED             0x12
#define MSG_SET_HOST_IP         0x13   /* 上位机 IP, ASCII 字符串(<=15), OLED 首页显示 */

/* --- 电机 / 底盘 --- */
#define MSG_SET_WHEEL_SPEED     0x20   /* 4 轮线速度 mm/s */
#define MSG_GET_WHEEL_SPEED     0x21
#define MSG_SET_WHEEL_DUTY      0x22   /* 开环占空比 -1000~1000, 调试用 */
#define MSG_SET_PID             0x23
#define MSG_GET_PID             0x24
#define MSG_SET_VELOCITY        0x30   /* 车体 vx, vy, wz(麦轮运动学) */
#define MSG_GET_ODOM            0x31
#define MSG_RESET_ODOM          0x32

/* --- 总线舵机 --- */
#define MSG_SERVO_SET           0x40
#define MSG_SERVO_SET_MULTI     0x41
#define MSG_SERVO_READ          0x42
#define MSG_SERVO_SCAN          0x43
#define MSG_SERVO_TORQUE        0x44

/* --- 机械臂关节层(角度制, 0.1 度为单位) --- */
#define MSG_ARM_MOVE            0x45   /* 单/多关节按角度运动, 同步插补 */
#define MSG_ARM_GET             0x46   /* 读关节角度/原始位置 */
#define MSG_ARM_CONFIG          0x47   /* 改关节配置(舵机 ID / 量程 / 限位) */
#define MSG_ARM_READ            0x48   /* 主动向舵机回读一次实际位置 */
#define MSG_ARM_STREAM_CFG      0x49   /* 机械臂角度流式上报频率 */
#define MSG_ARM_TORQUE          0x4A   /* 全部关节上/掉扭矩 */
#define MSG_ARM_DEFAULTS        0x4B   /* 恢复出厂标定并写 Flash */
#define MSG_ARM_SCAN            0x4C   /* 后台回读扫描频率(Hz) */
#define MSG_ARM_CFG_STATUS      0x4D   /* 标定存储状态 */
#define MSG_ARM_GET_CONFIG      0x4E   /* 读回全部关节标定, 上位机不用再抄一份 */
#define MSG_ARM_SYNC            0x4F   /* 调试: 0=仅预设(cmd7) 1=广播启动 2=广播停止 3=队列状态 */

/* --- IMU --- */
#define MSG_IMU_QUAT            0x85   /* DMP 四元数 + 加速度 + 角速度 */
#define MSG_IMU_DIAG            0x86   /* DMP 运行统计 */
#define MSG_IMU_RAWPKT          0x87   /* 调试: 最近一包 DMP 原始数据 */
#define MSG_I2C_SCAN            0x88   /* 调试: I2C2 地址扫描 + MPU WHO_AM_I */
/* 0x50 已废弃: 姿态只给四元数(0x80 流 / 0x85), 不再输出欧拉角 */
#define MSG_IMU_CALIBRATE       0x51

/* --- 人机 --- */
#define MSG_BUZZER              0x60
#define MSG_LCD_PAGE            0x62

/* --- 安全 --- */
#define MSG_MOTOR_ENABLE        0x70
#define MSG_EMERGENCY_STOP      0x71
#define MSG_CLEAR_FAULT         0x72

/* --- 流式上报(板卡 -> 上位机, 单向) --- */
#define MSG_IMU_STREAM          0x80
#define MSG_ODOM_STREAM         0x81
#define MSG_STATUS_STREAM       0x82
#define MSG_ARM_STREAM          0x83
#define MSG_WHEEL_STREAM        0x84

/* ============================ 状态位 ============================ */
#define FLAG_MOTOR_ENABLED      (1UL << 0)
#define FLAG_MOTOR_FAULT        (1UL << 1)   /* 通信超时自动停车 */
#define FLAG_BATT_LOW           (1UL << 2)
#define FLAG_BATT_CRITICAL      (1UL << 3)
#define FLAG_IMU_OK             (1UL << 4)
#define FLAG_IMU_CALIBRATED     (1UL << 5)
#define FLAG_SERVO_BUSY         (1UL << 6)
#define FLAG_HW_EN_SWITCH       (1UL << 7)   /* PD3 使能开关闭合 */
#define FLAG_COMM_TIMEOUT       (1UL << 8)
#define FLAG_EMERGENCY          (1UL << 9)
#define FLAG_LCD_OK             (1UL << 10)
#define FLAG_IMU_DMP            (1UL << 11)   /* 姿态来自 DMP 四元数(否则是互补滤波) */

/* SERVO_READ 的 what 参数 */
#define SERVO_READ_POS          0
#define SERVO_READ_VIN          1
#define SERVO_READ_TEMP         2
#define SERVO_READ_OFFSET       3
#define SERVO_READ_ID           4

#define SERVO_TORQUE_OFF        0
#define SERVO_TORQUE_ON         1

/* ============================ 帧结构 ============================ */
typedef struct {
    uint8_t  msg_id;
    uint8_t  seq;
    uint16_t len;
    uint8_t  payload[COMM_FRAME_MAX_PAYLOAD];
} proto_frame_t;

/* ============================ CRC ============================ */
uint16_t proto_crc16(const uint8_t *data, uint32_t len);

/* ============================ 编解码 ============================ */
/**
 * @brief 把一帧编码进 buffer
 * @return 编码后的总字节数, 0 = buffer 太小
 */
uint32_t proto_encode(uint8_t *buf, uint32_t buf_size, uint8_t msg_id, uint8_t seq,
                      const uint8_t *payload, uint16_t len);

/**
 * @brief 流式解析器
 */
typedef struct {
    uint8_t  state;
    uint8_t  msg_id;
    uint8_t  seq;
    uint16_t len;
    uint16_t idx;
    uint16_t crc_calc;
    uint8_t  crc_lo;
    proto_frame_t frame;
    uint32_t stat_ok;
    uint32_t stat_crc_err;
    uint32_t stat_overflow;
} proto_parser_t;

void proto_parser_init(proto_parser_t *p);

/**
 * @brief 喂入一个字节
 * @return true 表示 p->frame 里有一帧完整的、CRC 正确的帧
 */
bool proto_parser_feed(proto_parser_t *p, uint8_t byte);

/* ============================ 负载读写小工具 ============================ */
static inline uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline int16_t  rd_i16(const uint8_t *p) { return (int16_t)rd_u16(p); }
static inline uint32_t rd_u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline int32_t  rd_i32(const uint8_t *p) { return (int32_t)rd_u32(p); }
static inline float    rd_f32(const uint8_t *p) { union { uint32_t u; float f; } v; v.u = rd_u32(p); return v.f; }

static inline void wr_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void wr_i16(uint8_t *p, int16_t v)  { wr_u16(p, (uint16_t)v); }
static inline void wr_u32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static inline void wr_i32(uint8_t *p, int32_t v)  { wr_u32(p, (uint32_t)v); }
static inline void wr_f32(uint8_t *p, float f)    { union { uint32_t u; float f; } v; v.f = f; wr_u32(p, v.u); }

#endif /* PROTOCOL_H */