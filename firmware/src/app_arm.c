/**
 * @file app_arm.c
 * @brief 机械臂关节层实现(角度映射 / 限位 / 同步插补 / 标定持久化 / 后台扫描)
 */
#include "app_arm.h"
#include "app.h"
#include "board.h"
#include "config.h"
#include <math.h>
#include <string.h>

#define ARM_TIME_MIN_MS      20U
#define ARM_TIME_MAX_MS      30000U
#define ARM_SPEED_MIN_DPS    1.0f
#define ARM_SPEED_MAX_DPS    1000.0f

/* 标定存储: 最后一个 Flash 扇区, 与程序区不重叠 */
#define ARM_CFG_MAGIC        0x41435252UL    /* 'R','R','C','A' */
#define ARM_CFG_VERSION      1U
/* 扇区内按"记录槽"顺序追加写: 每次保存只编程一条记录(92 B, 亚毫秒级),
 * 写满 1024 条才需要擦一次扇区。这样 0x47 不会因为擦除把整机卡住 1 s。 */
#define ARM_CFG_SLOT_SIZE    128U
#define ARM_CFG_SLOT_COUNT   ((128U * 1024U) / ARM_CFG_SLOT_SIZE)

typedef struct {
    uint8_t  servo_id;
    uint8_t  flags;
    int16_t  raw_min;
    int16_t  raw_max;
    int16_t  deg_min10;
    int16_t  deg_max10;
} arm_cfg_ent_t;

typedef struct {
    uint32_t      magic;
    uint16_t      version;
    uint16_t      count;
    arm_cfg_ent_t ent[ARM_MAX_JOINTS];
    uint16_t      crc;       /* 覆盖前面所有字节 */
    uint16_t      pad;
} arm_cfg_blob_t;

static arm_cfg_view_t    s_cfg[ARM_MAX_JOINTS];
static arm_joint_state_t s_st[ARM_MAX_JOINTS];
static uint8_t           s_count;

static uint16_t s_last_time_ms;      /* 最近一次运动的插补时间 */
static uint32_t s_last_move_ms;      /* 最近一次下发运动的时刻 */

static uint32_t s_scan_period_ms;    /* 0 = 不扫描 */
static uint32_t s_scan_next_ms;
static uint8_t  s_scan_joint;

static volatile bool s_saving;       /* Flash 写入进行中 */
static volatile bool s_commit_pending;   /* 标定改动待写 Flash */
static volatile int8_t s_last_save_rc;   /* 最近一次 Flash 写入结果 */

/* 出厂默认: 实测在位的 6 个关节 */
static const uint8_t k_default_ids[ARM_DEFAULT_JOINTS] = { 1, 2, 3, 4, 5, 10 };

/*
*关节限幅
*/
static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float raw_to_deg(const arm_cfg_view_t *c, int16_t raw)
{
    if (c->raw_max == c->raw_min) {
        return c->deg_min;
    }
    return c->deg_min + (float)(raw - c->raw_min)
           * (c->deg_max - c->deg_min) / (float)(c->raw_max - c->raw_min);
}

static int16_t deg_to_raw(const arm_cfg_view_t *c, float deg)
{
    float raw;
    if (c->deg_max == c->deg_min) {
        return c->raw_min;
    }
    raw = (float)c->raw_min
        + (deg - c->deg_min) * (float)(c->raw_max - c->raw_min) / (c->deg_max - c->deg_min);
    if (raw < 0.0f)    raw = 0.0f;
    if (raw > 1000.0f) raw = 1000.0f;
    int16_t rlo = (c->raw_min < c->raw_max) ? c->raw_min : c->raw_max;
    int16_t rhi = (c->raw_min < c->raw_max) ? c->raw_max : c->raw_min;
    if (raw < (float)rlo) raw = (float)rlo;
    if (raw > (float)rhi) raw = (float)rhi;
    return (int16_t)(raw + 0.5f);
}

static float deg_lo(const arm_cfg_view_t *c)
{
    return (c->deg_min < c->deg_max) ? c->deg_min : c->deg_max;
}

static float deg_hi(const arm_cfg_view_t *c)
{
    return (c->deg_min < c->deg_max) ? c->deg_max : c->deg_min;
}

/* ============================ 默认值 / 状态复位 ============================ */
static void apply_defaults(void)
{
    s_count = ARM_DEFAULT_JOINTS;
    for (uint8_t i = 0; i < ARM_MAX_JOINTS; i++) {
        memset(&s_cfg[i], 0, sizeof(s_cfg[i]));
        memset(&s_st[i], 0, sizeof(s_st[i]));
        s_st[i].joint = i;
        if (i < ARM_DEFAULT_JOINTS) {
            s_cfg[i].servo_id = k_default_ids[i];
            s_cfg[i].raw_min  = 0;
            s_cfg[i].raw_max  = 1000;
            s_cfg[i].deg_min  = 0.0f;
            s_cfg[i].deg_max  = ARM_DEFAULT_DEG_SPAN;
            s_st[i].deg_cmd = ARM_DEFAULT_DEG_SPAN * 0.5f;
            s_st[i].raw_cmd = 500;
            s_st[i].deg_act = s_st[i].deg_cmd;
            s_st[i].raw_act = s_st[i].raw_cmd;
        }
    }
}

/* ============================ Flash 标定存取 ============================ */
static void blob_from_ram(arm_cfg_blob_t *b)
{
    memset(b, 0, sizeof(*b));
    b->magic   = ARM_CFG_MAGIC;
    b->version = ARM_CFG_VERSION;
    b->count   = s_count;
    for (uint8_t i = 0; i < ARM_MAX_JOINTS; i++) {
        b->ent[i].servo_id = s_cfg[i].servo_id;
        b->ent[i].raw_min  = s_cfg[i].raw_min;
        b->ent[i].raw_max  = s_cfg[i].raw_max;
        b->ent[i].deg_min10 = (int16_t)(s_cfg[i].deg_min * 10.0f);
        b->ent[i].deg_max10 = (int16_t)(s_cfg[i].deg_max * 10.0f);
    }
    b->crc = proto_crc16((const uint8_t *)b,
                         (uint32_t)(sizeof(*b) - sizeof(b->crc) - sizeof(b->pad)));
}

static bool blob_valid(const arm_cfg_blob_t *b)
{
    if (b->magic != ARM_CFG_MAGIC || b->version != ARM_CFG_VERSION
        || b->count == 0 || b->count > ARM_MAX_JOINTS) {
        return false;
    }
    uint16_t crc = proto_crc16((const uint8_t *)b,
                               (uint32_t)(sizeof(*b) - sizeof(b->crc) - sizeof(b->pad)));
    return crc == b->crc;
}

static void blob_apply(const arm_cfg_blob_t *b)
{
    s_count = (uint8_t)b->count;
    for (uint8_t i = 0; i < ARM_MAX_JOINTS; i++) {
        s_cfg[i].servo_id = b->ent[i].servo_id;
        s_cfg[i].raw_min  = b->ent[i].raw_min;
        s_cfg[i].raw_max  = b->ent[i].raw_max;
        s_cfg[i].deg_min  = (float)b->ent[i].deg_min10 / 10.0f;
        s_cfg[i].deg_max  = (float)b->ent[i].deg_max10 / 10.0f;
        s_st[i].raw_cmd   = deg_to_raw(&s_cfg[i], s_st[i].deg_cmd);
    }
}

/* 写 Flash: 默认只追加一条 128 B 记录, 耗时 <1 ms(23 个字的编程)。
 * 只有 1024 条槽位写满时才擦除一次扇区, 那时才会卡 1 s, 所以机器人配标定时
 * 要求底盘电机处于关闭状态, 避免控制环被擦除操作卡住。 */
static uint32_t slot_addr(uint32_t slot)
{
    return ARM_CFG_FLASH_ADDR + slot * ARM_CFG_SLOT_SIZE;
}

static int cfg_save(void)
{
    if (app_motor_is_enabled()) {
        return -3;              /* 电机在转时不允许写 Flash */
    }

    arm_cfg_blob_t blob;
    blob_from_ram(&blob);

    /* 找第一条空槽(首字为 0xFFFFFFFF 表示未写过) */
    uint32_t slot = ARM_CFG_SLOT_COUNT;
    for (uint32_t i = 0; i < ARM_CFG_SLOT_COUNT; i++) {
        uint32_t v = *(const volatile uint32_t *)slot_addr(i);
        if (v == 0xFFFFFFFFU) {
            slot = i;
            break;
        }
    }
    bool need_erase = (slot >= ARM_CFG_SLOT_COUNT);

    s_saving = true;
    /* 只有擦扇区才需要把狗放松; 正常追加记录几十微秒就完 */
    board_iwdg_set_timeout_ms(need_erase ? 8000U : 2000U);

    HAL_FLASH_Unlock();
    int rc = 0;

    if (need_erase) {
        FLASH_EraseInitTypeDef er = {0};
        uint32_t sector_err = 0;
        er.TypeErase    = FLASH_TYPEERASE_SECTORS;
        er.Sector       = ARM_CFG_FLASH_SECTOR;
        er.NbSectors    = 1;
        er.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        if (HAL_FLASHEx_Erase(&er, &sector_err) != HAL_OK) {
            rc = -1;
        } else {
            slot = 0;
        }
    }

    if (rc == 0) {
        uint32_t base = slot_addr(slot);
        const uint32_t *w = (const uint32_t *)&blob;
        uint32_t words = (uint32_t)(sizeof(blob) / 4U);
        for (uint32_t i = 0; i < words; i++) {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                  base + i * 4U, w[i]) != HAL_OK) {
                rc = -2;
                break;
            }
        }
    }
    HAL_FLASH_Lock();

    board_iwdg_set_timeout_ms(SAFETY_OWD_PERIOD_MS);
    board_iwdg_feed();
    s_saving = false;
    return rc;
}

/* 读取: 顺序扫到第一条空槽为止, 最后一个 CRC 正确的记录就是当前标定 */
static bool cfg_load(void)
{
    arm_cfg_blob_t last;
    bool found = false;

    for (uint32_t i = 0; i < ARM_CFG_SLOT_COUNT; i++) {
        const volatile uint32_t *p = (const volatile uint32_t *)slot_addr(i);
        if (p[0] == 0xFFFFFFFFU) {
            break;
        }
        arm_cfg_blob_t b;
        memcpy(&b, (const void *)p, sizeof(b));
        if (blob_valid(&b)) {
            last = b;
            found = true;
        }
    }
    if (found) {
        blob_apply(&last);
    }
    return found;
}

/* ============================ 初始化 / 轮询 ============================ */
void app_arm_init(void)
{
    apply_defaults();
    s_last_time_ms = 0;
    s_last_move_ms = 0;
    s_scan_period_ms = 0;
    s_scan_next_ms = 0;
    s_scan_joint = 0;
    s_saving = false;
    s_commit_pending = false;
    s_last_save_rc = 0;

    /* Flash 里没有有效标定就用出厂默认, 不报错 */
    (void)cfg_load();

    app_arm_set_scan_hz(ARM_SCAN_DEFAULT_HZ);
}

void app_arm_poll(void)
{
    uint32_t now = HAL_GetTick();

    /* 0) 标定改动排队: 等总线空闲再写 Flash。
     *    擦除一个 128 KB 扇区会让 CPU 停摆 ~1 s, 所以不能放在协议应答路径里
     *    (否则上位机等不到应答), 放到这个 1 ms 任务里做。 */
    if (s_commit_pending && !app_servo_busy()) {
        s_commit_pending = false;
        s_last_save_rc = (int8_t)cfg_save();
    }

    /* 1) 后台扫描: 总线空闲时轮流读一个关节, 把实际位置刷进缓存 */
    if (s_scan_period_ms != 0 && !app_servo_busy()) {
        uint32_t per = s_scan_period_ms / (s_count ? s_count : 1U);
        if (per < 3U) {
            per = 3U;                       /* 至少 3 ms 一次, 别把总线占满 */
        }
        if ((int32_t)(now - s_scan_next_ms) >= 0) {
            s_scan_next_ms = now + per;
            for (uint8_t k = 0; k < s_count; k++) {
                uint8_t j = (uint8_t)((s_scan_joint + k) % s_count);
                if (s_cfg[j].servo_id != 0) {
                    (void)app_servo_queue_read_ex(s_cfg[j].servo_id, SERVO_READ_POS, 0, true);
                    s_scan_joint = (uint8_t)((j + 1U) % s_count);
                    break;
                }
            }
        }
    }

    /* 2) 把最近一次回读的位置同步进状态 */
    bool idle = !app_servo_busy();
    /* 运动刚下发时不能把"指令角"拉回旧回读值, 否则下一次运动的位移会算错 */
    bool motion_settled = (int32_t)(now - s_last_move_ms) >
                          (int32_t)(s_last_time_ms + 60U);

    for (uint8_t i = 0; i < s_count; i++) {
        if (s_cfg[i].servo_id == 0) {
            continue;
        }
        int16_t raw;
        if (app_servo_last_pos(s_cfg[i].servo_id, &raw)) {
            s_st[i].raw_act   = raw;
            s_st[i].deg_act   = raw_to_deg(&s_cfg[i], raw);
            s_st[i].act_valid = true;

            if (idle && motion_settled) {
                s_st[i].raw_cmd = raw;
                s_st[i].deg_cmd = s_st[i].deg_act;
            }
        }
    }
}

uint8_t app_arm_joint_count(void)
{
    return s_count;
}

bool app_arm_joint_cfg(uint8_t joint, arm_cfg_view_t *cfg)
{
    if (joint >= s_count || s_cfg[joint].servo_id == 0 || cfg == NULL) {
        return false;
    }
    *cfg = s_cfg[joint];
    return true;
}

bool app_arm_joint_state(uint8_t joint, arm_joint_state_t *st)
{
    if (joint >= s_count || st == NULL) {
        return false;
    }
    *st = s_st[joint];
    /* 角度一律按当前标定现算, 不用缓存值:
     * 改完标定(0x47)之后, 缓存里的 deg_act 还是按旧量程算的, 上位机会看到
     * 一个"改了标定但角度没变"的假象。raw 才是唯一真相。 */
    st->deg_cmd = raw_to_deg(&s_cfg[joint], s_st[joint].raw_cmd);
    st->deg_act = raw_to_deg(&s_cfg[joint], s_st[joint].raw_act);
    return true;
}

bool app_arm_any_state(arm_joint_state_t *out, uint8_t max, uint8_t *n_out)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < s_count && n < max; i++) {
        if (s_cfg[i].servo_id == 0) {
            continue;
        }
        out[n] = s_st[i];
        out[n].deg_cmd = raw_to_deg(&s_cfg[i], s_st[i].raw_cmd);
        out[n].deg_act = raw_to_deg(&s_cfg[i], s_st[i].raw_act);
        n++;
    }
    if (n_out) {
        *n_out = n;
    }
    return n > 0;
}

bool app_arm_is_saving(void)
{
    return s_saving;
}

/* ============================ 运动 ============================ */
static uint16_t travel_time_ms(const arm_joint_state_t *s, float deg, float speed_dps)
{
    float d = fabsf(deg - s->deg_cmd);
    float t = d / clampf(speed_dps, ARM_SPEED_MIN_DPS, ARM_SPEED_MAX_DPS) * 1000.0f;
    if (t < (float)ARM_TIME_MIN_MS)  t = (float)ARM_TIME_MIN_MS;
    if (t > (float)ARM_TIME_MAX_MS)  t = (float)ARM_TIME_MAX_MS;
    return (uint16_t)(t + 0.5f);
}

int app_arm_move_deg(uint8_t joint, float deg, float speed_dps)
{
    if (joint >= s_count || s_cfg[joint].servo_id == 0) {
        return -1;
    }
    const arm_cfg_view_t *c = &s_cfg[joint];
    deg = clampf(deg, deg_lo(c), deg_hi(c));
    int16_t raw = deg_to_raw(c, deg);
    uint16_t t  = travel_time_ms(&s_st[joint], deg, speed_dps);

    int r = app_servo_queue_move(c->servo_id, (uint16_t)raw, t);
    if (r == 0) {
        s_st[joint].deg_cmd = deg;
        s_st[joint].raw_cmd = raw;
        s_last_time_ms = t;
        s_last_move_ms = HAL_GetTick();
    }
    return r;
}

int app_arm_move_deg_multi(uint8_t n, const uint8_t *joints,
                           const float *degs, float speed_dps)
{
    if (n == 0 || n > ARM_MAX_JOINTS || joints == NULL || degs == NULL) {
        return -1;
    }
    uint8_t  ids[ARM_MAX_JOINTS];
    uint16_t pos[ARM_MAX_JOINTS];
    uint16_t times[ARM_MAX_JOINTS];
    uint16_t raw_all[ARM_MAX_JOINTS];
    float    clamped[ARM_MAX_JOINTS];
    uint16_t t_common = ARM_TIME_MIN_MS;

    /* 不动的关节保持当前指令位置; 多关节同步时也要给它们发预设,
     * 否则上一次失败/调试残留的预设可能在广播 START 时被一起触发。 */
    for (uint8_t j = 0; j < s_count; j++) {
        raw_all[j] = (uint16_t)s_st[j].raw_cmd;
    }

    for (uint8_t i = 0; i < n; i++) {
        uint8_t j = joints[i];
        if (j >= s_count || s_cfg[j].servo_id == 0) {
            return -1;
        }
        const arm_cfg_view_t *c = &s_cfg[j];
        clamped[i] = clampf(degs[i], deg_lo(c), deg_hi(c));
        ids[i]  = c->servo_id;
        pos[i]  = (uint16_t)deg_to_raw(c, clamped[i]);
        raw_all[j] = pos[i];
        uint16_t t = travel_time_ms(&s_st[j], clamped[i], speed_dps);
        if (t > t_common) {
            t_common = t;
        }
    }
    for (uint8_t i = 0; i < n; i++) {
        times[i] = t_common;
    }

    int r;
#if ARM_SYNC_START_ENABLE
    if (n >= 2) {
        /* 真正的同步启动: 逐关节 cmd 7 预设(都不动) + 广播 cmd 11 启动。
         * 预设阶段发多慢都无所谓, 关键是最后那条 START 是同一帧, 所有舵机
         * 在同一时刻开始, 启动偏斜从 5~12 ms 降到 µs 级。 */
        if (app_servo_queue_space() < (uint8_t)(s_count + 1U)) {
            return -2;
        }
        app_servo_sync_begin();
        for (uint8_t j = 0; j < s_count; j++) {
            if (s_cfg[j].servo_id == 0) {
                continue;
            }
            if (app_servo_queue_move_wait(s_cfg[j].servo_id, raw_all[j], t_common) != 0) {
                return -2;      /* 没有 START, 已入队的预设不会让舵机动 */
            }
        }
        if (app_servo_queue_start_all() != 0) {
            return -2;
        }
        r = 0;
    } else
#endif
    {
        r = app_servo_queue_move_multi(n, ids, pos, times);
    }

    if (r == 0) {
        for (uint8_t i = 0; i < n; i++) {
            uint8_t j = joints[i];
            s_st[j].deg_cmd = clamped[i];
            s_st[j].raw_cmd = (int16_t)pos[i];
        }
        s_last_time_ms = t_common;
        s_last_move_ms = HAL_GetTick();
    }
    return r;
}

int app_arm_move_raw(uint8_t joint, uint16_t raw, uint16_t time_ms)
{
    if (joint >= s_count || s_cfg[joint].servo_id == 0) {
        return -1;
    }
    const arm_cfg_view_t *c = &s_cfg[joint];
    if (raw > 1000U) {
        raw = 1000U;
    }
    uint16_t t = time_ms ? time_ms : ARM_TIME_MIN_MS;
    int r = app_servo_queue_move(c->servo_id, raw, t);
    if (r == 0) {
        s_st[joint].raw_cmd = (int16_t)raw;
        s_st[joint].deg_cmd = raw_to_deg(c, (int16_t)raw);
        s_last_time_ms = t;
        s_last_move_ms = HAL_GetTick();
    }
    return r;
}

/* 调试/测试: 只预设, 不启动, 也不改 deg_cmd/raw_cmd。
 * 这样可以在总线上先发 cmd 7, 观察舵机是否真的不动; 再发 cmd 11 启动。 */
int app_arm_queue_preset_deg(uint8_t joint, float deg, uint16_t time_ms)
{
    if (joint >= s_count || s_cfg[joint].servo_id == 0) {
        return -1;
    }
    const arm_cfg_view_t *c = &s_cfg[joint];
    deg = clampf(deg, deg_lo(c), deg_hi(c));
    int16_t raw = deg_to_raw(c, deg);
    uint16_t t = time_ms;
    if (t < ARM_TIME_MIN_MS) {
        t = ARM_TIME_MIN_MS;
    }
    if (t > ARM_TIME_MAX_MS) {
        t = ARM_TIME_MAX_MS;
    }
    return app_servo_queue_move_wait(c->servo_id, (uint16_t)raw, t);
}

int app_arm_request_read(uint8_t joint)
{
    if (joint == 0xFFU) {
        int last = 0;
        for (uint8_t i = 0; i < s_count; i++) {
            if (s_cfg[i].servo_id) {
                int r = app_servo_queue_read_ex(s_cfg[i].servo_id, SERVO_READ_POS, 0, true);
                if (r < 0) {
                    last = r;
                }
            }
        }
        return last;
    }
    if (joint >= s_count || s_cfg[joint].servo_id == 0) {
        return -1;
    }
    return app_servo_queue_read_ex(s_cfg[joint].servo_id, SERVO_READ_POS, 0, true);
}

int app_arm_set_torque(bool on)
{
    int rc = 0;
    for (uint8_t i = 0; i < s_count; i++) {
        if (s_cfg[i].servo_id == 0) {
            continue;
        }
        int r = app_servo_queue_torque(s_cfg[i].servo_id, on);
        if (r < 0) {
            rc = r;
            break;
        }
    }
    return rc;
}

/* ============================ 标定 ============================ */
int app_arm_set_cfg(uint8_t joint, uint8_t servo_id,
                    int16_t raw_min, int16_t raw_max,
                    float deg_min, float deg_max)
{
    if (joint >= ARM_MAX_JOINTS || servo_id == 0 || servo_id > 253) {
        return -1;
    }
    if (raw_min < 0 || raw_max > 1000 || raw_min == raw_max) {
        return -2;
    }
    if (deg_min == deg_max) {
        return -3;
    }
    s_cfg[joint].servo_id = servo_id;
    s_cfg[joint].raw_min  = raw_min;
    s_cfg[joint].raw_max  = raw_max;
    s_cfg[joint].deg_min  = deg_min;
    s_cfg[joint].deg_max  = deg_max;
    if (joint + 1U > s_count) {
        s_count = (uint8_t)(joint + 1U);
    }
    /* 立刻把"指令角"按新量程重算, 避免下一次运动用旧映射 */
    s_st[joint].raw_cmd = deg_to_raw(&s_cfg[joint], s_st[joint].deg_cmd);

    /* 立即生效, Flash 写入排队到 app_arm_poll(等总线空闲), 不阻塞协议应答 */
    if (app_motor_is_enabled()) {
        return -3;              /* 电机在转时不允许擦除 Flash */
    }
    s_commit_pending = true;
    return 0;
}

int app_arm_restore_defaults(void)
{
    apply_defaults();
    if (app_motor_is_enabled()) {
        return -3;
    }
    s_commit_pending = true;
    return 0;
}

bool app_arm_commit_pending(void)
{
    return s_commit_pending;
}

int app_arm_last_save_result(void)
{
    return s_last_save_rc;
}

void app_arm_set_scan_hz(uint8_t hz)
{
    s_scan_period_ms = (hz == 0) ? 0U : (1000U / hz);
    s_scan_next_ms = HAL_GetTick();
}

uint8_t app_arm_scan_hz(void)
{
    return (s_scan_period_ms == 0) ? 0 : (uint8_t)(1000U / s_scan_period_ms);
}

bool app_arm_busy(void)
{
    return app_servo_busy();
}

uint16_t app_arm_last_time_ms(void)
{
    return s_last_time_ms;
}