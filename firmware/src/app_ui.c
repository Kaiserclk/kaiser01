/**
 * @file app_ui.c
 * @brief OLED 界面: 4 个页面, 默认 5 Hz 刷新
 *
 * 128x32 屏: 每页 4 行 x 21 字符 (6x8 字体)
 * 128x64 屏: 每页最多 8 行
 *
 * 页 0 主界面  : 电压 / 姿态 / 四轮转速 / 状态
 * 页 1 电机    : 转速与占空比、PID
 * 页 2 IMU     : 陀螺 / 加速度
 * 页 3 舵机    : 已读到的总线舵机位置
 */
#include "config.h"
#include "app.h"
#include "bsp_oled.h"
#include <stdio.h>
#include <string.h>

static uint8_t s_page;
static bool    s_ready;

#define ROWS (OLED_HEIGHT / 8)

/* 每行缓冲: 128/6 ≈ 21 字符 */
static char s_line[24];

/* 上位机 IP: 由 0x13 SET_HOST_IP 写入, 掉电不保(上位机每分钟重发一次) */
static char s_host_ip[16];

static void line(uint8_t row, const char *text)
{
    if (row >= ROWS) {
        return;
    }
    bsp_oled_line_text(row, text);
}

void app_ui_set_page(uint8_t page)
{
    s_page = page;
    bsp_oled_mark_dirty();
}

uint8_t app_ui_get_page(void)
{
    return s_page;
}

bool app_oled_ok(void)
{
    return s_ready;
}

void app_ui_set_host_ip(const char *ip)
{
    if (ip == NULL) {
        s_host_ip[0] = 0;
        return;
    }
    strncpy(s_host_ip, ip, sizeof(s_host_ip) - 1);
    s_host_ip[sizeof(s_host_ip) - 1] = 0;
    bsp_oled_mark_dirty();
}

const char *app_ui_host_ip(void)
{
    return s_host_ip;
}

/* ---------------- 各页面 ---------------- */
/* 首页: 两行 —— 第一行上位机 IP, 第二行电池电压 + 电量 */
static void page_main(void)
{
    bsp_oled_clear();

    /* 第 1 行: IP 192.168.1.7 (y=2, 6x8 字体, 最多 21 字符) */
    snprintf(s_line, sizeof(s_line), "IP %s",
             (s_host_ip[0] != 0) ? s_host_ip : "---.---.---.---");
    bsp_oled_text(0, 2, s_line, true);

    /* 第 2 行: 12.58V 放大两倍, 百分比靠右 */
    uint16_t mv = app_battery_mv();
    snprintf(s_line, sizeof(s_line), "%u.%02uV", mv / 1000, (mv % 1000) / 10);
    bsp_oled_text_scale(0, 14, s_line, 2, true);

    snprintf(s_line, sizeof(s_line), "%u%%", app_battery_percent());
    bsp_oled_text((int16_t)(LCD_W - 6 * (int)strlen(s_line) - 2), 17, s_line, true);
}

static void page_motor(void)
{
    float kp, ki, kd;
    app_motor_get_pid(&kp, &ki, &kd);

    line(0, "MOTOR  rps   duty");
    for (uint8_t i = 0; i < 4 && (i + 1) < ROWS; i++) {
        snprintf(s_line, sizeof(s_line), "M%u %6d %5d%%", (unsigned)(i + 1),
                 (int)(app_motor_get_rps(i) * 100.0f),
                 (int)(app_motor_get_duty(i) * 100.0f));
        line((uint8_t)(i + 1), s_line);
    }
#if OLED_HEIGHT >= 64
    snprintf(s_line, sizeof(s_line), "K%4d I%4d D%4d",
             (int)(kp * 1000.0f), (int)(ki * 10000.0f), (int)(kd * 10000.0f));
    line(6, s_line);
    line(7, app_motor_is_enabled() ? "ENABLED" : "DISABLED");
#endif
}

static void page_imu(void)
{
    float gx, gy, gz, ax, ay, az;
    app_imu_get_gyro(&gx, &gy, &gz);
    app_imu_get_accel(&ax, &ay, &az);

    snprintf(s_line, sizeof(s_line), "GYRO   %5d%5d", (int)(gx * 10.0f), (int)(gy * 10.0f));
    line(0, s_line);
    snprintf(s_line, sizeof(s_line), "       %5d", (int)(gz * 10.0f));
    line(1, s_line);
    snprintf(s_line, sizeof(s_line), "ACC    %5d%5d", (int)(ax * 100.0f), (int)(ay * 100.0f));
    line(2, s_line);
    snprintf(s_line, sizeof(s_line), "       %5d", (int)(az * 100.0f));
    line(3, s_line);
#if OLED_HEIGHT >= 64
    line(4, app_imu_ok() ? "MPU6050 OK" : "MPU6050 FAIL");
    line(5, app_imu_is_calibrated() ? "CALIBRATED" : "CALIBRATING");
#endif
}

static void page_servo(void)
{
    line(0, "BUS SERVO pos");
    uint8_t row = 1;
    for (uint8_t id = 1; id <= 253 && row < ROWS; id++) {
        int16_t pos;
        if (app_servo_last_pos(id, &pos)) {
            snprintf(s_line, sizeof(s_line), "ID%-3u %4d", (unsigned)id, (int)pos);
            line(row++, s_line);
        }
    }
#if OLED_HEIGHT >= 64
    line(7, app_servo_busy() ? "BUSY" : "IDLE");
#endif
}

/* 诊断页: 画基准线与编号, 用来确认屏幕的行映射 */
static void page_test(void)
{
    bsp_oled_clear();
    /* 4 条横线, 间隔 8 像素 */
    bsp_oled_hline(0, 0,  LCD_W, true);
    bsp_oled_hline(0, 8,  LCD_W, true);
    bsp_oled_hline(0, 16, LCD_W, true);
    bsp_oled_hline(0, 24, LCD_W, true);
    bsp_oled_hline(0, 30, LCD_W, true);
    /* 左右竖线 */
    for (int y = 0; y < 32; y++) {
        bsp_oled_pixel(0, y, true);
        bsp_oled_pixel(LCD_W - 1, y, true);
    }
    /* 每段标号 */
    bsp_oled_text(2, 1,  "1", true);
    bsp_oled_text(2, 9,  "2", true);
    bsp_oled_text(2, 17, "3", true);
    bsp_oled_text(2, 25, "4", true);
    snprintf(s_line, sizeof(s_line), "SHIFT %d", (int)bsp_oled_get_y_shift());
    bsp_oled_text(34, 1, s_line, true);
    bsp_oled_text(34, 9,  "KEY1:+1", true);
    bsp_oled_text(34, 17, "KEY2:-1", true);
    bsp_oled_text(34, 25, "TEST PAGE", true);
}

/* ---------------- 对外接口 ---------------- */
void app_ui_init(void)
{
    s_page = 0;
    s_ready = bsp_oled_init();

    if (s_ready) {
        bsp_oled_clear();
        bsp_oled_text(0, 4, "  RRC V1.1", true);
        bsp_oled_text(0, 14, "  booting...", true);
        /* 初始化阶段同步刷完 */
        for (int i = 0; i < 16 && bsp_oled_flush_step(); i++) { }
    }
}

void app_ui_update(void)
{
    if (!s_ready) {
        /* 没插屏/地址不对: 每 2 s 试一次, 支持热插拔 */
        static uint32_t retry;
        if (++retry % 10 == 0) {
            s_ready = bsp_oled_init();
        }
        return;
    }

    /* 诊断页: KEY1/KEY2 调整纵向偏移, 0..7 循环 */
    if (s_page == 9) {
        static bool k1_prev, k2_prev;
        bool k1 = app_key_pressed(0);
        bool k2 = app_key_pressed(1);
        int16_t sh = bsp_oled_get_y_shift();
        if (k1 && !k1_prev) {
            sh = (int16_t)((sh + 1) % 8);
            bsp_oled_set_y_shift(sh);
        }
        if (k2 && !k2_prev) {
            sh = (int16_t)((sh + 7) % 8);
            bsp_oled_set_y_shift(sh);
        }
        k1_prev = k1;
        k2_prev = k2;
    }

    bsp_oled_clear();
    switch (s_page) {
    case 0: page_main();  break;
    case 1: page_motor(); break;
    case 2: page_imu();   break;
    case 3: page_servo(); break;
    case 9: page_test();  break;   /* 诊断用 */
    default: page_main(); break;
    }
    bsp_oled_mark_dirty();
}

/** 主循环里调用: 每次送一页, 避免长时间阻塞 */
void app_ui_flush_poll(void)
{
    if (s_ready) {
        bsp_oled_flush_step();
    }
}