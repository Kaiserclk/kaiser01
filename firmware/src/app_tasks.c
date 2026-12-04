/**
 * @file app_tasks.c
 * @brief FreeRTOS 任务实现与调度启动
 */
#include "FreeRTOS.h"
#include "task.h"
#include "app_tasks.h"
#include "board.h"
#include "config.h"
#include "app.h"
#include "app_arm.h"

TaskHandle_t g_comm_task_handle = NULL;

static volatile uint32_t s_beat[BEAT_COUNT];

/* 任务句柄表(名字 <= 7 字符), 供 0x05 GET_TASKS 查询 */
static TaskHandle_t s_h_ctrl, s_h_comm, s_h_servo, s_h_safety, s_h_ui;

typedef struct {
    const char *name;
    TaskHandle_t *handle;
} task_slot_t;

static task_slot_t s_slots[5];

static void slots_init(void)
{
    s_slots[0] = (task_slot_t){ "ctrl",  &s_h_ctrl };
    s_slots[1] = (task_slot_t){ "comm",  &s_h_comm };
    s_slots[2] = (task_slot_t){ "servo", &s_h_servo };
    s_slots[3] = (task_slot_t){ "safe",  &s_h_safety };
    s_slots[4] = (task_slot_t){ "ui",    &s_h_ui };
}

uint8_t app_tasks_snapshot(uint8_t *buf, uint8_t max_len)
{
    uint8_t n = 0;
    if (max_len < 2) {
        return 0;
    }
    buf[0] = 0;                 /* 状态码 OK, 与其它应答帧保持一致 */
    for (uint8_t i = 0; i < 5; i++) {
        if (s_slots[i].handle == NULL || *s_slots[i].handle == NULL) {
            continue;
        }
        if ((uint16_t)(2 + (n + 1) * 11) > max_len) {
            break;
        }
        uint8_t *o = &buf[2 + n * 11];
        const char *nm = s_slots[i].name;
        for (uint8_t k = 0; k < 8; k++) {
            o[k] = (uint8_t)((k < 7 && nm[k] != '\0') ? nm[k] : 0);
            if (o[k] == 0) {
                /* 后面的都补 0, 不再越界读字符串 */
                for (uint8_t m = (uint8_t)(k + 1); m < 8; m++) {
                    o[m] = 0;
                }
                break;
            }
        }
        uint16_t free_words = (uint16_t)uxTaskGetStackHighWaterMark(*s_slots[i].handle);
        o[8] = (uint8_t)free_words;
        o[9] = (uint8_t)(free_words >> 8);
        o[10] = (uint8_t)eTaskGetState(*s_slots[i].handle);
        n++;
    }
    buf[1] = n;
    return (uint8_t)(2 + n * 11);
}

uint32_t app_tasks_heartbeat(uint8_t idx)
{
    return (idx < BEAT_COUNT) ? s_beat[idx] : 0U;
}

/* ============================ 控制任务 200 Hz ============================ */
static void task_control(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(PERIOD_CTRL_MS);
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        app_imu_update();          /* 读 MPU6050 + 互补滤波 */
        app_chassis_update();      /* 麦轮逆解/正解 + 里程计积分 */
        app_comm_stream_tick();    /* 80/81/82/83 流式上报(内部限流) */
        s_beat[BEAT_CONTROL]++;
        vTaskDelayUntil(&last, period);
    }
}

/* ============================ 通信任务 ============================ */
/* 平时阻塞在通知上, UART DMA/IDLE 中断里 give 一次就立刻醒来;
 * 1 ms 超时兜底, 保证舵机异步结果也能及时回帧。 */
static void task_comm(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
        app_comm_poll();
        s_beat[BEAT_COMM]++;
    }
}

/* ============================ 舵机 / 机械臂任务 1 kHz ============================ */
static void task_servo(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        app_servo_poll();      /* 半双工状态机, 30 ms 应答超时 */
        app_arm_poll();        /* 把回读位置同步进关节状态 */
        s_beat[BEAT_SERVO]++;
        vTaskDelayUntil(&last, 1);
    }
}

/* ============================ 安全 / 看门狗任务 50 Hz ============================ */
#define TASK_STALL_LIMIT_MS  2000U

static void task_safety(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(PERIOD_SAFETY_MS);
    TickType_t last = xTaskGetTickCount();
    uint32_t last_beat[BEAT_COUNT] = {0};
    uint32_t stall_ms[BEAT_COUNT]  = {0};

    for (;;) {
        app_safety_update();
        app_led_poll(HAL_GetTick());

        /* 存活检查: 任何一个任务 2 s 没动过就不再喂狗, 让 IWDG 复位整机。
         * 比"每个任务自己喂狗"可靠 —— 卡死的任务没法假装自己还活着。 */
        bool all_alive = true;
        for (uint8_t i = 0; i < BEAT_COUNT; i++) {
            uint32_t b = app_tasks_heartbeat(i);
            if (b != last_beat[i]) {
                last_beat[i] = b;
                stall_ms[i] = 0;
            } else {
                stall_ms[i] += PERIOD_SAFETY_MS;
                if (stall_ms[i] > TASK_STALL_LIMIT_MS) {
                    all_alive = false;
                }
            }
        }
        if (all_alive) {
            board_iwdg_feed();
        }

        s_beat[BEAT_SAFETY]++;
        vTaskDelayUntil(&last, period);
    }
}

/* ============================ 界面 / 电池任务 50 Hz ============================ */
static void task_ui(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint32_t next_batt = 0, next_ui = 0;

    for (;;) {
        app_ui_flush_poll();      /* 每次刷一页, 不阻塞 */

        uint32_t now = HAL_GetTick();
        if ((int32_t)(now - next_batt) >= 0) {
            next_batt = now + PERIOD_BATTERY_MS;
            app_battery_update();
        }
        if ((int32_t)(now - next_ui) >= 0) {
            next_ui = now + PERIOD_UI_MS;
            app_ui_update();
        }

        s_beat[BEAT_UI]++;
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
    }
}

/* ============================ 启动 ============================ */
void app_tasks_start(void)
{
    slots_init();

    /* 栈深以"字"为单位(1 字 = 4 B)。实测高水位后留了 2 倍余量,
     * 见 `python3 tools/host.py tasks` 里的剩余栈。 */
    xTaskCreate(task_control, "ctrl",  384, NULL, 5, &s_h_ctrl);
    xTaskCreate(task_comm,    "comm",  384, NULL, 4, &s_h_comm);
    xTaskCreate(task_servo,   "servo", 320, NULL, 3, &s_h_servo);
    xTaskCreate(task_safety,  "safe",  320, NULL, 3, &s_h_safety);
    xTaskCreate(task_ui,      "ui",    512, NULL, 1, &s_h_ui);
    g_comm_task_handle = s_h_comm;

    vTaskStartScheduler();

    /* 只有堆内存不够、调度器启动失败才会走到这里 */
    for (;;) {
    }
}

/* ============================ FreeRTOS 钩子 ============================ */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}