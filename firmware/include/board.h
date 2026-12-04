/**
 * @file board.h
 * @brief 板级初始化与全局外设句柄
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32f4xx_hal.h"

/* ---- 定时器 ---- */
extern TIM_HandleTypeDef htim1;    /* M1/M2 电机 PWM */
extern TIM_HandleTypeDef htim2;    /* M2 编码器 */
extern TIM_HandleTypeDef htim3;    /* M4 编码器 */
extern TIM_HandleTypeDef htim4;    /* M3 编码器 */
extern TIM_HandleTypeDef htim5;    /* M1 编码器 */
extern TIM_HandleTypeDef htim9;    /* M3 电机 PWM */
extern TIM_HandleTypeDef htim10;   /* M4 IN1 */
extern TIM_HandleTypeDef htim11;   /* M4 IN2 */
extern TIM_HandleTypeDef htim12;   /* 蜂鸣器时基 */

/* ---- 串口 ---- */
extern UART_HandleTypeDef huart1;  /* 调试日志 115200 */
extern UART_HandleTypeDef huart3;  /* 上位机 1 Mbps */
extern UART_HandleTypeDef huart6;  /* 总线舵机 115200 */

/* ---- 其它 ---- */
extern I2C_HandleTypeDef hi2c2;    /* MPU6050 + OLED */
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_usart3_rx;

void board_init(void);

/** I2C2 总线恢复: 从机把 SDA 拉死时, 打 9 个时钟再发 STOP */
void bsp_i2c_recover(void);
/** I2C2 地址扫描(调试): 返回 ACK 地址数, addrs 填 7bit 地址 */
uint8_t board_i2c_scan(uint8_t *addrs, uint8_t max);
/** I2C2 事务互斥(MPU 与 OLED 共用总线, 防抢占破坏外设状态) */
void board_i2c_lock(void);
void board_i2c_unlock(void);
void board_error_handler(void);

/* 毫秒阻塞(仅初始化阶段使用, 主循环里禁止) */
void board_delay_ms(uint32_t ms);

/* 独立看门狗: init 之后必须在 task_safety 里周期性 feed, 否则 1 s 复位 */
void board_iwdg_init(void);
void board_iwdg_feed(void);
/* 临时改看门狗超时(ms)。Flash 擦除会阻塞 CPU ~1 s, 写标定前要拉长, 写完恢复。 */
void board_iwdg_set_timeout_ms(uint32_t ms);

/* 启动标识: 开机次数(掉电清零) 与 上次复位原因, 供上位机识别"板子重启了" */
void     board_boot_info_init(void);
uint16_t board_boot_id(void);
uint8_t  board_reset_cause(void);

#define BOARD_RST_UNKNOWN    0
#define BOARD_RST_POWER_ON   1
#define BOARD_RST_PIN        2
#define BOARD_RST_IWDG       3
#define BOARD_RST_WWDG       4
#define BOARD_RST_SOFTWARE   5
#define BOARD_RST_LOWPOWER   6
#define BOARD_RST_BROWNOUT   7

/* 1 kHz 速度环 ISR 开关: 电机相关初始化完成后再打开 */
void board_motor_isr_enable(uint8_t en);

/* 日志 */
void log_init(void);
void log_write(const char *s, uint32_t len);
void log_printf(const char *fmt, ...);

#endif /* BOARD_H */