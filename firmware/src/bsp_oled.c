/**
 * @file bsp_oled.c
 * @brief SSD1306 OLED 驱动 (I2C, 128x32 / 128x64)
 *
 * 设计要点:
 *  - 缓冲 128 x (H/8) 字节, 按 SSD1306 的"页"组织: fb[page*128 + x], bit0 = 页内最上一行
 *  - 刷新分页进行, 每次调用只发一页(约 3 ms @400 kHz), 不会长时间阻塞主循环
 *  - MPU6050 与 OLED 共用 I2C2, 二者都在主循环里同步调用, 天然不会互相打断
 *
 * 初始化序列取自厂商 u8g2 例程 ssd1306_i2c_128x32_univision(已验证可用),
 * 64 行版本只改 MUX 比例与 COM 配置。
 */
#include "board.h"
#include "config.h"
#include "bsp_oled.h"
#include "font6x8.h"
#include <string.h>

#define OLED_PAGES   (OLED_HEIGHT / 8)
#define OLED_BUF_LEN (LCD_W * OLED_PAGES)

static uint8_t  fb[OLED_BUF_LEN];
static uint8_t  s_addr;
static bool     s_present;
static uint8_t  s_flush_page;
static int16_t  s_y_shift = OLED_Y_SHIFT;
static volatile bool s_dirty;

/* I2C 发送缓冲: [0]=控制字节, 后面 128 字节数据 */
static uint8_t  txbuf[1 + 128];

static bool i2c_write(uint8_t addr, const uint8_t *data, uint16_t len)
{
    board_i2c_lock();
    bool ok = HAL_I2C_Master_Transmit(&hi2c2, (uint16_t)(addr << 1), (uint8_t *)data,
                                      len, 20) == HAL_OK;
    board_i2c_unlock();
    return ok;
}

/* 连续发一串命令 */
static bool oled_cmds(const uint8_t *cmds, uint16_t n)
{
    if (n > sizeof(txbuf) - 1) {
        return false;
    }
    txbuf[0] = 0x00;                 /* Co=0, D/C#=0: 后续全是命令 */
    memcpy(&txbuf[1], cmds, n);
    return i2c_write(s_addr, txbuf, (uint16_t)(n + 1));
}

static bool oled_cmd2(uint8_t c1, uint8_t c2)
{
    uint8_t c[2] = {c1, c2};
    return oled_cmds(c, 2);
}

/* ============================ 初始化 ============================ */
static bool oled_probe(uint8_t addr)
{
    /* SSD1306 没有 ID 寄存器, 用一次空传输判断 ACK */
    return HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(addr << 1), 3, 20) == HAL_OK;
}

static bool oled_send_init(void)
{
    uint8_t seq[] = {
        0xAE,               /* display off */
        0xD5, 0x80,         /* clock divide / osc freq */
        0xA8, (uint8_t)(OLED_HEIGHT - 1),   /* multiplex ratio */
        0xD3, 0x00,         /* display offset */
        0x40,               /* start line 0 */
        0x8D, 0x14,         /* charge pump on */
        0x20, 0x02,         /* 页寻址模式: 必须与下面 flush 用的 0xB0|page 命令配套,
                             * 用水平寻址(0x00)时 0xB0 无效, 每页都会写回同一位置,
                             * 现象就是画面重复/错行 */
        0xA1,               /* segment remap */
        0xC8,               /* COM scan direction reverse */
        0xDA, (uint8_t)((OLED_HEIGHT == 64) ? 0x12 : 0x02),  /* COM pins */
        0x81, 0x8F,         /* contrast */
        0xD9, 0xF1,         /* pre-charge */
        0xDB, 0x40,         /* VCOMH */
        0x2E,               /* deactivate scroll */
        0xA4,               /* resume to RAM content */
        0xA6,               /* normal (not inverted) */
        0xAF,               /* display on */
    };
    /* 分两批, 避免 txbuf 不够(实际上 seq 只有 27 字节) */
    return oled_cmds(seq, sizeof(seq));
}

bool bsp_oled_init(void)
{
    s_present = false;

    /* 探测地址; 失败先做一次总线恢复再试(热插拔后从机可能把 SDA 拉死) */
    if (oled_probe(OLED_I2C_ADDR) || oled_probe(OLED_I2C_ADDR_ALT)) {
        s_addr = oled_probe(OLED_I2C_ADDR) ? OLED_I2C_ADDR : OLED_I2C_ADDR_ALT;
    } else {
        bsp_i2c_recover();
        if (oled_probe(OLED_I2C_ADDR)) {
            s_addr = OLED_I2C_ADDR;
        } else if (oled_probe(OLED_I2C_ADDR_ALT)) {
            s_addr = OLED_I2C_ADDR_ALT;
        } else {
            return false;
        }
    }

    board_delay_ms(50);
    if (!oled_send_init()) {
        return false;
    }

    /* 先置 present 再刷, 否则 flush_step 会直接返回 */
    s_present = true;
    bsp_oled_clear();
    s_flush_page = 0;
    for (int i = 0; i < OLED_PAGES && bsp_oled_flush_step(); i++) { }
    return true;
}

bool bsp_oled_present(void)
{
    return s_present;
}

uint8_t bsp_oled_addr(void)
{
    return s_addr;
}

void bsp_oled_set_contrast(uint8_t v)
{
    if (s_present) {
        oled_cmd2(0x81, v);
    }
}

/* ============================ 绘图 ============================ */
void bsp_oled_clear(void)
{
    memset(fb, 0, sizeof(fb));
    s_dirty = true;
}

void bsp_oled_pixel(int16_t x, int16_t y, bool on)
{
    y = (int16_t)(y + s_y_shift);      /* 面板可视区补偿 */
    if (x < 0 || y < 0 || x >= LCD_W || y >= OLED_HEIGHT) {
        return;
    }
    uint16_t idx = (uint16_t)((y >> 3) * LCD_W + x);
    uint8_t bit = (uint8_t)(1U << (y & 7));
    if (on) {
        fb[idx] |= bit;
    } else {
        fb[idx] &= (uint8_t)~bit;
    }
}

void bsp_oled_hline(int16_t x, int16_t y, int16_t w, bool on)
{
    for (int16_t i = 0; i < w; i++) {
        bsp_oled_pixel((int16_t)(x + i), y, on);
    }
}

void bsp_oled_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on)
{
    bsp_oled_hline(x, y, w, on);
    bsp_oled_hline(x, (int16_t)(y + h - 1), w, on);
    for (int16_t j = 0; j < h; j++) {
        bsp_oled_pixel(x, (int16_t)(y + j), on);
        bsp_oled_pixel((int16_t)(x + w - 1), (int16_t)(y + j), on);
    }
}

int16_t bsp_oled_text(int16_t x, int16_t y, const char *s, bool on)
{
    int16_t cx = x;
    while (*s) {
        uint8_t code = (uint8_t)*s++;
        if (code < FONT6X8_FIRST || code > FONT6X8_LAST) {
            code = '?';
        }
        const uint8_t *glyph = font6x8_data[code - FONT6X8_FIRST];
        for (uint8_t col = 0; col < FONT6X8_W; col++) {
            uint8_t bits = glyph[col];
            for (uint8_t row = 0; row < FONT6X8_HEIGHT; row++) {
                if ((bits >> row) & 1U) {
                    bsp_oled_pixel((int16_t)(cx + col), (int16_t)(y + row), on);
                }
            }
        }
        cx = (int16_t)(cx + FONT6X8_W);
        if (cx > LCD_W - FONT6X8_W) {
            break;
        }
    }
    return cx;
}

int16_t bsp_oled_text_scale(int16_t x, int16_t y, const char *s, uint8_t scale, bool on)
{
    if (scale == 0) {
        scale = 1;
    }
    int16_t cx = x;
    while (*s) {
        uint8_t code = (uint8_t)*s++;
        if (code < FONT6X8_FIRST || code > FONT6X8_LAST) {
            code = '?';
        }
        const uint8_t *glyph = font6x8_data[code - FONT6X8_FIRST];
        for (uint8_t col = 0; col < FONT6X8_W; col++) {
            uint8_t bits = glyph[col];
            for (uint8_t row = 0; row < FONT6X8_HEIGHT; row++) {
                if ((bits >> row) & 1U) {
                    for (uint8_t dy = 0; dy < scale; dy++) {
                        for (uint8_t dx = 0; dx < scale; dx++) {
                            bsp_oled_pixel((int16_t)(cx + col * scale + dx),
                                           (int16_t)(y + row * scale + dy), on);
                        }
                    }
                }
            }
        }
        cx = (int16_t)(cx + FONT6X8_W * scale);
        if (cx > LCD_W) {
            break;
        }
    }
    return cx;
}

void bsp_oled_line_text(uint8_t row, const char *s)
{
    int16_t y = (int16_t)(row * FONT6X8_HEIGHT);
    /* 先清掉这一行 */
    for (uint8_t i = 0; i < FONT6X8_HEIGHT; i++) {
        bsp_oled_hline(0, (int16_t)(y + i), LCD_W, false);
    }
    bsp_oled_text(0, y, s, true);
}

void bsp_oled_set_y_shift(int16_t shift)
{
    s_y_shift = shift;
}

int16_t bsp_oled_get_y_shift(void)
{
    return s_y_shift;
}

void bsp_oled_mark_dirty(void)
{
    s_dirty = true;
    s_flush_page = 0;
}

bool bsp_oled_is_dirty(void)
{
    return s_dirty;
}

/* ============================ 刷新 ============================ */
bool bsp_oled_flush_step(void)
{
    if (!s_present || !s_dirty) {
        return false;
    }
    if (s_flush_page >= OLED_PAGES) {
        s_dirty = false;
        s_flush_page = 0;
        return false;
    }

    uint8_t page = s_flush_page;

    /* 设定页地址与列地址(页寻址模式兼容 SH1106 之外的所有 SSD1306 模块) */
    uint8_t pos[3] = { (uint8_t)(0xB0 | page), 0x00, 0x10 };
    if (!oled_cmds(pos, 3)) {
        return false;
    }

    txbuf[0] = 0x40;                 /* Co=0, D/C#=1: 后续全是显示数据 */
    memcpy(&txbuf[1], &fb[page * LCD_W], LCD_W);
    if (!i2c_write(s_addr, txbuf, (uint16_t)(LCD_W + 1))) {
        return false;
    }

    s_flush_page++;
    if (s_flush_page >= OLED_PAGES) {
        s_dirty = false;
        s_flush_page = 0;
        return false;
    }
    return true;
}