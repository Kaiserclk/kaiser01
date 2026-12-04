/**
 * @file app_servo.c
 * @brief 总线舵机(幻尔 55 55 协议)异步收发状态机
 *
 * 为什么做成状态机: 舵机应答最坏要等几十毫秒, 如果在主循环里阻塞等待,
 * 会拖慢通信/显示。这里把"发一帧 -> 等应答 -> 解析"拆成状态, 每 1 ms 推进一步。
 *
 * 半双工: 发送时 PE7(1OE) 拉低, 接收时 PE8(2OE) 拉低, 由 USART6 的 TC 中断切换。
 */
#include "config.h"
#include "app.h"
#include "bsp_uart.h"
#include "scheduler.h"
#include "board.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define SERVO_CMD_MOVE_TIME      1
#define SERVO_CMD_MOVE_TIME_WAIT 7
#define SERVO_CMD_MOVE_START     11
#define SERVO_CMD_MOVE_STOP      12
#define SERVO_CMD_ID_READ        14
#define SERVO_CMD_OFFSET_READ    19
#define SERVO_CMD_TEMP_READ      26
#define SERVO_CMD_VIN_READ       27
#define SERVO_CMD_POS_READ       28
#define SERVO_CMD_LOAD_UNLOAD    31

#define SERVO_QUEUE_LEN          16
#define SERVO_RESULT_QUEUE_LEN   8

typedef struct {
    uint8_t  type;      /* servo_job_type_t */
    uint8_t  id;
    uint8_t  what;
    uint8_t  seq;
    uint16_t pos;
    uint16_t time_ms;
    uint8_t  torque_on;
    uint8_t  internal;  /* 1 = 固件内部(后台扫描), 不向上位机回 0x42 */
} servo_job_t;

typedef struct {
    uint8_t  id;
    uint8_t  what;
    int16_t  value;
    uint8_t  seq;
    uint8_t  ok;
    uint8_t  internal;
} servo_result_t;

typedef enum {
    SERVO_ST_IDLE = 0,
    SERVO_ST_WAIT_TX_DONE,
    SERVO_ST_WAIT_RESP,
} servo_state_t;

static servo_job_t    s_queue[SERVO_QUEUE_LEN];
static uint8_t        s_q_head, s_q_tail;
static servo_job_t    s_cur;

static servo_result_t s_results[SERVO_RESULT_QUEUE_LEN];
static uint8_t        s_r_head, s_r_tail;

static volatile servo_state_t s_state;
static uint32_t s_deadline_ms;

/* 一批"预设+启动"里只要有一条预设帧没发出去, 就不发启动帧,
 * 避免"部分关节动、部分不动"的中间姿态。 */
static volatile bool s_sync_preset_failed;

/* 应答解析 */
static uint8_t  s_rx_state;
static uint8_t  s_rx_id, s_rx_len, s_rx_cmd, s_rx_idx;
static uint8_t  s_rx_params[16];
static uint8_t  s_cur_cmd;      /* 当前 job 期望的应答指令 */
static uint8_t  s_rx_sum;

/* 位置缓存(界面显示用) */
typedef struct { uint8_t id; int16_t pos; } servo_pos_cache_t;
static servo_pos_cache_t s_pos_cache[SERVO_MAX_JOINTS];

static void on_tx_done(void);

void app_servo_init(void)
{
    s_q_head = s_q_tail = 0;
    s_r_head = s_r_tail = 0;
    s_state = SERVO_ST_IDLE;
    s_rx_state = 0;
    s_sync_preset_failed = false;
    memset(s_pos_cache, 0xFF, sizeof(s_pos_cache));
    servo_uart_set_tx_done_cb(on_tx_done);
}

bool app_servo_busy(void)
{
    return (s_state != SERVO_ST_IDLE) || (s_q_head != s_q_tail);
}

static bool queue_push(const servo_job_t *job)
{
    bool ok = false;

    /* 生产者有两个任务: task_comm(命令) 和 task_servo(后台扫描)。
     * 不加临界区时低优先级任务可能被抢占后覆盖 s_q_head, 丢掉别人刚入队的 job。 */
    taskENTER_CRITICAL();
    uint8_t next = (uint8_t)((s_q_head + 1U) % SERVO_QUEUE_LEN);
    if (next != s_q_tail) {
        s_queue[s_q_head] = *job;
        s_q_head = next;
        ok = true;
    }
    taskEXIT_CRITICAL();
    return ok;
}

uint8_t app_servo_queue_space(void)
{
    uint8_t head, tail;

    taskENTER_CRITICAL();
    head = s_q_head;
    tail = s_q_tail;
    taskEXIT_CRITICAL();

    uint8_t used = (uint8_t)((head + SERVO_QUEUE_LEN - tail) % SERVO_QUEUE_LEN);
    return (uint8_t)(SERVO_QUEUE_LEN - 1U - used);
}

void app_servo_sync_begin(void)
{
    s_sync_preset_failed = false;
}

int app_servo_queue_move(uint8_t id, uint16_t pos, uint16_t time_ms)
{
    if (id > SERVO_ID_MAX) {
        return -1;
    }
    servo_job_t j = { .type = SERVO_JOB_MOVE, .id = id, .pos = pos, .time_ms = time_ms };
    return queue_push(&j) ? 0 : -2;
}

int app_servo_queue_move_wait(uint8_t id, uint16_t pos, uint16_t time_ms)
{
    if (id > SERVO_ID_MAX) {
        return -1;
    }
    servo_job_t j = { .type = SERVO_JOB_MOVE_WAIT, .id = id, .pos = pos, .time_ms = time_ms };
    return queue_push(&j) ? 0 : -2;
}

int app_servo_queue_start(uint8_t id)
{
    if (id > SERVO_ID_MAX && id != SERVO_ID_BROADCAST) {
        return -1;
    }
    servo_job_t j = { .type = SERVO_JOB_START_ALL, .id = id };
    return queue_push(&j) ? 0 : -2;
}

int app_servo_queue_start_all(void)
{
    /* 广播 ID=254: 所有舵机执行, 都不应答 */
    return app_servo_queue_start(SERVO_ID_BROADCAST);
}

int app_servo_queue_stop_all(void)
{
    servo_job_t j = { .type = SERVO_JOB_STOP_ALL, .id = SERVO_ID_BROADCAST };
    return queue_push(&j) ? 0 : -2;
}

int app_servo_queue_move_multi(uint8_t n, const uint8_t *ids, const uint16_t *pos, const uint16_t *times)
{
    if (n == 0 || n > 8) {
        return -1;
    }
    for (uint8_t i = 0; i < n; i++) {
        if (app_servo_queue_move(ids[i], pos[i], times[i]) != 0) {
            return -2;
        }
    }
    return 0;
}

int app_servo_queue_read(uint8_t id, uint8_t what, uint8_t seq)
{
    return app_servo_queue_read_ex(id, what, seq, false);
}

int app_servo_queue_read_ex(uint8_t id, uint8_t what, uint8_t seq, bool internal)
{
    if (id > SERVO_ID_MAX) {
        return -1;
    }
    servo_job_t j = { .type = SERVO_JOB_READ, .id = id, .what = what, .seq = seq,
                      .internal = internal ? 1U : 0U };
    return queue_push(&j) ? 0 : -2;
}

int app_servo_queue_torque(uint8_t id, bool on)
{
    if (id > SERVO_ID_MAX) {
        return -1;
    }
    servo_job_t j = { .type = SERVO_JOB_TORQUE, .id = id, .torque_on = on ? 1U : 0U };
    return queue_push(&j) ? 0 : -2;
}

bool app_servo_take_result(uint8_t *id, uint8_t *what, int16_t *value, uint8_t *seq,
                           bool *ok, bool *internal)
{
    if (s_r_tail == s_r_head) {
        return false;
    }
    servo_result_t *r = &s_results[s_r_tail];
    if (id)       *id = r->id;
    if (what)     *what = r->what;
    if (value)    *value = r->value;
    if (seq)      *seq = r->seq;
    if (ok)       *ok = (r->ok != 0);
    if (internal) *internal = (r->internal != 0);
    s_r_tail = (uint8_t)((s_r_tail + 1U) % SERVO_RESULT_QUEUE_LEN);
    return true;
}

bool app_servo_last_pos(uint8_t id, int16_t *pos)
{
    for (uint8_t i = 0; i < SERVO_MAX_JOINTS; i++) {
        if (s_pos_cache[i].id == id) {
            *pos = s_pos_cache[i].pos;
            return true;
        }
    }
    return false;
}

static void pos_cache_update(uint8_t id, int16_t pos)
{
    for (uint8_t i = 0; i < SERVO_MAX_JOINTS; i++) {
        if (s_pos_cache[i].id == id) {
            s_pos_cache[i].pos = pos;
            return;
        }
    }
    for (uint8_t i = 0; i < SERVO_MAX_JOINTS; i++) {
        if (s_pos_cache[i].id == 0xFF) {
            s_pos_cache[i].id = id;
            s_pos_cache[i].pos = pos;
            return;
        }
    }
    /* 满了就覆盖第一个 */
    s_pos_cache[0].id = id;
    s_pos_cache[0].pos = pos;
}

static void result_push(uint8_t id, uint8_t what, int16_t value, uint8_t seq, uint8_t ok,
                        uint8_t internal)
{
    uint8_t next = (uint8_t)((s_r_head + 1U) % SERVO_RESULT_QUEUE_LEN);
    if (next == s_r_tail) {
        s_r_tail = (uint8_t)((s_r_tail + 1U) % SERVO_RESULT_QUEUE_LEN);   /* 丢最旧 */
    }
    s_results[s_r_head] = (servo_result_t){ id, what, value, seq, ok, internal };
    s_r_head = next;
}

/* ============================ 帧构造 ============================ */
static uint8_t build_frame(uint8_t *buf, uint8_t id, uint8_t cmd, const uint8_t *params, uint8_t n)
{
    uint8_t len = (uint8_t)(n + 3U);
    buf[0] = 0x55;
    buf[1] = 0x55;
    buf[2] = id;
    buf[3] = len;
    buf[4] = cmd;
    uint8_t sum = (uint8_t)(id + len + cmd);
    for (uint8_t i = 0; i < n; i++) {
        buf[5 + i] = params[i];
        sum = (uint8_t)(sum + params[i]);
    }
    buf[5 + n] = (uint8_t)(~sum);
    return (uint8_t)(6U + n);
}

static void start_job(const servo_job_t *job)
{
    uint8_t frame[16];
    uint8_t n = 0;
    uint8_t len = 0;

    switch (job->type) {
    case SERVO_JOB_MOVE: {
        uint8_t p[4] = {
            (uint8_t)(job->pos & 0xFF), (uint8_t)(job->pos >> 8),
            (uint8_t)(job->time_ms & 0xFF), (uint8_t)(job->time_ms >> 8)
        };
        len = build_frame(frame, job->id, SERVO_CMD_MOVE_TIME, p, 4);
        break;
    }
    case SERVO_JOB_MOVE_WAIT: {
        uint8_t p[4] = {
            (uint8_t)(job->pos & 0xFF), (uint8_t)(job->pos >> 8),
            (uint8_t)(job->time_ms & 0xFF), (uint8_t)(job->time_ms >> 8)
        };
        len = build_frame(frame, job->id, SERVO_CMD_MOVE_TIME_WAIT, p, 4);
        break;
    }
    case SERVO_JOB_START_ALL: {
        if (s_sync_preset_failed) {
            /* 这一批有预设帧没发出去: 不发启动, 避免部分关节动 */
            s_sync_preset_failed = false;
            s_state = SERVO_ST_IDLE;
            return;
        }
        len = build_frame(frame, job->id, SERVO_CMD_MOVE_START, NULL, 0);
        break;
    }
    case SERVO_JOB_STOP_ALL: {
        len = build_frame(frame, SERVO_ID_BROADCAST, SERVO_CMD_MOVE_STOP, NULL, 0);
        break;
    }
    case SERVO_JOB_TORQUE: {
        uint8_t p[1] = { job->torque_on };
        len = build_frame(frame, job->id, SERVO_CMD_LOAD_UNLOAD, p, 1);
        break;
    }
    case SERVO_JOB_READ: {
        uint8_t cmd;
        switch (job->what) {
        case SERVO_READ_POS:    cmd = SERVO_CMD_POS_READ; break;
        case SERVO_READ_VIN:    cmd = SERVO_CMD_VIN_READ; break;
        case SERVO_READ_TEMP:   cmd = SERVO_CMD_TEMP_READ; break;
        case SERVO_READ_OFFSET: cmd = SERVO_CMD_OFFSET_READ; break;
        case SERVO_READ_ID:     cmd = SERVO_CMD_ID_READ; break;
        default:                cmd = SERVO_CMD_POS_READ; break;
        }
        len = build_frame(frame, job->id, cmd, NULL, 0);
        s_cur_cmd = cmd;
        break;
    }
    default:
        n = 0;
        break;
    }
    (void)n;

    if (len == 0) {
        s_state = SERVO_ST_IDLE;
        return;
    }

    servo_uart_flush();
    servo_uart_tx_mode(true);
    uint16_t sent = servo_uart_send(frame, len);
    if (sent != len) {
        /* TX 环形缓冲不够时 uart_send() 会整帧丢弃并返回 0。
         * 这里必须退回去, 否则 TC 永远不会来, 状态机卡在 WAIT_TX_DONE。 */
        if (job->type == SERVO_JOB_MOVE_WAIT) {
            s_sync_preset_failed = true;
        }
        servo_uart_tx_mode(false);
        s_state = SERVO_ST_IDLE;
        return;
    }
    s_state = SERVO_ST_WAIT_TX_DONE;
}

/* TC 中断里回调: 发送完毕, 决定是等应答还是发下一帧 */
static void on_tx_done(void)
{
    if (s_state != SERVO_ST_WAIT_TX_DONE) {
        return;
    }
    servo_uart_tx_mode(false);        /* 立刻切回接收, 舵机可能几 ms 内就应答 */

    if (s_cur.type == SERVO_JOB_READ) {
        s_rx_state = 0;
        s_rx_idx = 0;
        s_deadline_ms = sched_ms() + SERVO_RESP_TIMEOUT_MS;
        s_state = SERVO_ST_WAIT_RESP;
    } else {
        s_state = SERVO_ST_IDLE;
    }
}

/* ============================ 应答解析 ============================ */
static bool parse_byte(uint8_t b)
{
    switch (s_rx_state) {
    case 0: s_rx_state = (b == 0x55) ? 1 : 0; break;
    case 1:
        if (b == 0x55) {
            s_rx_state = 2;
        } else if (b != 0x55) {
            s_rx_state = 0;
        }
        break;
    case 2: s_rx_id = b; s_rx_sum = b; s_rx_state = 3; break;
    case 3:
        s_rx_len = b;
        s_rx_sum = (uint8_t)(s_rx_sum + b);
        s_rx_idx = 0;
        if (s_rx_len < 3 || s_rx_len > 20) {
            s_rx_state = 0;
        } else {
            s_rx_state = 4;
        }
        break;
    case 4:
        s_rx_cmd = b;
        s_rx_sum = (uint8_t)(s_rx_sum + b);
        s_rx_state = (s_rx_len > 3) ? 5 : 6;
        break;
    case 5:
        s_rx_params[s_rx_idx++] = b;
        s_rx_sum = (uint8_t)(s_rx_sum + b);
        if (s_rx_idx >= (uint8_t)(s_rx_len - 3U)) {
            s_rx_state = 6;
        }
        break;
    case 6: {
        uint8_t expect = (uint8_t)(~s_rx_sum);
        s_rx_state = 0;
        return (b == expect);
    }
    default:
        s_rx_state = 0;
        break;
    }
    return false;
}

static int16_t decode_value(uint8_t what, const uint8_t *params, uint8_t n)
{
    if (n == 0) {
        return 0;
    }
    switch (what) {
    case SERVO_READ_POS:
    case SERVO_READ_VIN:
        return (n >= 2) ? (int16_t)(params[0] | ((uint16_t)params[1] << 8)) : (int16_t)params[0];
    default:
        return (int8_t)params[0];
    }
}

/* ============================ 主状态机 ============================ */
void app_servo_poll(void)
{
    uint8_t b;

    /* 1) 收应答 */
    if (s_state == SERVO_ST_WAIT_RESP) {
        while (servo_uart_read(&b, 1) == 1) {
            if (parse_byte(b)) {
                /* 只接受"应答给当前舵机、且指令一致"的帧, 总线噪声一律丢弃 */
                if (s_rx_id != s_cur.id || s_rx_cmd != s_cur_cmd) {
                    continue;
                }
                int16_t val = decode_value(s_cur.what, s_rx_params, (uint8_t)(s_rx_len - 3U));
                result_push(s_cur.id, s_cur.what, val, s_cur.seq, 1, s_cur.internal);
                if (s_cur.what == SERVO_READ_POS) {
                    pos_cache_update(s_cur.id, val);
                }
                s_state = SERVO_ST_IDLE;
                break;
            }
        }
        if (s_state == SERVO_ST_WAIT_RESP && (int32_t)(sched_ms() - s_deadline_ms) >= 0) {
            result_push(s_cur.id, s_cur.what, 0, s_cur.seq, 0, s_cur.internal);   /* 超时 */
            s_state = SERVO_ST_IDLE;
        }
    }

    /* 2) 有空闲且队列非空则发下一帧 */
    if (s_state == SERVO_ST_IDLE && s_q_tail != s_q_head) {
        s_cur = s_queue[s_q_tail];
        s_q_tail = (uint8_t)((s_q_tail + 1U) % SERVO_QUEUE_LEN);
        start_job(&s_cur);
    }
}

/* 由 bsp_uart 在初始化后调用, 注册 TC 回调 */
void app_servo_register_callbacks(void)
{
    servo_uart_set_tx_done_cb(on_tx_done);
}