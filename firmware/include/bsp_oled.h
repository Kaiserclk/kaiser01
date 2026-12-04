/**
 * @file bsp_oled.h
 * @brief SSD1306 128x32 / 128x64 I2C OLED 驱动
 *
 * 硬件: 接板上 1x4 I2C 座 (1=5V 2=GND 3=SDA/PB11 4=SCL/PB10)，与 MPU6050 共用 I2C2。
 * 地址: 0x3C (默认) 或 0x3D，初始化时自动探测。
 */
#ifndef BSP_OLED_H
#define BSP_OLED_H

#include <stdint.h>
#include <stdbool.h>

/** 初始化(含地址探测 + 厂商初始化序列)。返回 false 表示没找到屏幕。 */
bool bsp_oled_init(void);
bool bsp_oled_present(void);
uint8_t bsp_oled_addr(void);

void bsp_oled_clear(void);
void bsp_oled_pixel(int16_t x, int16_t y, bool on);
void bsp_oled_hline(int16_t x, int16_t y, int16_t w, bool on);
void bsp_oled_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);

/** 6x8 ASCII 文本, 返回结束时的 x + 1 */
int16_t bsp_oled_text(int16_t x, int16_t y, const char *s, bool on);
/** 带整数缩放(x2 时 1 个字符 12x16), 用于突出显示 */
int16_t bsp_oled_text_scale(int16_t x, int16_t y, const char *s, uint8_t scale, bool on);
/** 画在整行(y 是行号 0..(H/8-1)) */
void bsp_oled_line_text(uint8_t row, const char *s);

/** 非阻塞刷新: 每调用一次送一页(128 字节)。全部送完返回 false */
bool bsp_oled_flush_step(void);
/** 标记需要整屏重绘 */
void bsp_oled_mark_dirty(void);

/** 运行时纵向偏移(补偿面板可视区), 单位像素 */
void bsp_oled_set_y_shift(int16_t shift);
int16_t bsp_oled_get_y_shift(void);
bool bsp_oled_is_dirty(void);

/** 对比度 0-255 */
void bsp_oled_set_contrast(uint8_t v);

#endif /* BSP_OLED_H */