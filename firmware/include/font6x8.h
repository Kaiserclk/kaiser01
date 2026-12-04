/**
 * @file font6x8.h
 * @brief 6x8 ASCII 点阵字库(供 OLED 使用, 由 tools/gen_font.py 生成)
 */
#ifndef FONT6X8_H
#define FONT6X8_H

#include <stdint.h>

#define FONT6X8_W 6
#define FONT6X8_HEIGHT 8
#define FONT6X8_FIRST 0x20
#define FONT6X8_LAST  0x7E

extern const uint8_t font6x8_data[][6];
extern const uint8_t font6x8_first;
extern const uint8_t font6x8_last;

#endif /* FONT6X8_H */