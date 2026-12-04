/**
 * @file bsp_sys.c
 * @brief 板载杂项: 电池电压(ADC) / 蜂鸣器(软件方波) / LED / 按键 / 使能开关
 */
#include "board.h"
#include "config.h"
#include "app.h"
#include <math.h>

/* ============================ 电池 ============================ */
#define RRC_VREFINT_CAL_ADDR ((uint16_t *)0x1FFF7A2AU)
#define ADC_MAX            4095.0f
#define VDDA_MV            3300.0f

static uint16_t s_batt_raw;
static uint16_t s_vin_mv;
static float    s_vin_filt;
static uint8_t  s_batt_pct;
/* -1=未判定 0=5V 供电(实验台/USB) 1=3S 电池组(>8V), 只用于电量百分比估算 */
static int8_t   s_supply_pack = -1;

static uint16_t adc_read_channel(uint32_t channel, uint32_t sampling)
{
    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel = channel;
    cfg.Rank = 1;
    cfg.SamplingTime = sampling;

    if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK) {
        return 0;
    }
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }
    uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return v;
}

void bsp_adc_init(void)
{
    /* 该版本 HAL 未提供 ADC 自校准 API, 这里手工做一次:
     * 先让 ADC 上电稳定, 再置 CAL 位并等待硬件清零。校准后读数偏差更小。 */
    ADC1->CR2 |= ADC_CR2_ADON;
    for (volatile uint32_t i = 0; i < 20000U; i++) { __NOP(); }
    ADC1->CR2 |= (1UL << 2);   /* CAL 位(bit2) */
    uint32_t guard = 100000U;
    while ((ADC1->CR2 & (1UL << 2)) && guard--) { }
}

void app_battery_update(void)
{
    /* 电池分压 100k/10k, 内阻较大, 用最长采样时间 480 周期 */
    uint16_t raw = adc_read_channel(BATT_ADC_CHANNEL, ADC_SAMPLETIME_480CYCLES);
    if (raw == 0) {
        return;
    }
    s_batt_raw = raw;

    /* 用内部参考电压反算真实 VDDA, 避免 3.3V 偏差导致电池读数不准 */
    uint16_t vref_raw = adc_read_channel(ADC_CHANNEL_VREFINT, ADC_SAMPLETIME_480CYCLES);
    float vdda_mv = VDDA_MV;
    if (vref_raw > 0) {
        vdda_mv = (VDDA_MV * (float)(*RRC_VREFINT_CAL_ADDR)) / (float)vref_raw;
        /* 限制在合理范围, 防止异常读数 */
        if (vdda_mv < 2800.0f) vdda_mv = 2800.0f;
        if (vdda_mv > 3600.0f) vdda_mv = 3600.0f;
    }

    float mv = ((float)raw / ADC_MAX) * vdda_mv * BATT_DIVIDER_RATIO;
    if (mv < 0.0f) mv = 0.0f;

    if (s_vin_filt < 1.0f) {
        s_vin_filt = mv;
    } else {
        s_vin_filt += BATT_FILTER_ALPHA * (mv - s_vin_filt);
    }
    s_vin_mv = (uint16_t)s_vin_filt;

    /* 3S 锂电池: 12.6V 满, 10.0V 空; 5V 供电时按 4.3~5.1V 线性估算 */
    float pct;
    if (s_supply_pack == 1) {
        pct = (s_vin_filt - 10000.0f) / (BATT_FULL_MV - 10000.0f) * 100.0f;
    } else {
        /* 单节锂电 3.3~4.2V; 若实际是 5V 供电, 会顶到 100%, 不影响使用 */
        pct = (s_vin_filt - 3300.0f) / (4200.0f - 3300.0f) * 100.0f;
    }
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    s_batt_pct = (uint8_t)pct;

    /* 首次拿到有效电压时判定供电类型: >8V 认为是 3S 电池组, 否则按 5V 供电处理。
     * 只影响电量百分比估算, 不再做低压停车/低压告警。 */
    if (s_supply_pack < 0 && s_vin_mv > 1000) {
        s_supply_pack = (s_vin_mv > 8000) ? 1 : 0;
        log_printf("[pwr] supply = %s\r\n", s_supply_pack ? "3S pack" : "5V (USB)");
    }
}

uint16_t app_battery_mv(void)
{
    return s_vin_mv;
}

int8_t app_battery_supply_is_pack(void)
{
    return s_supply_pack;
}

uint8_t app_battery_percent(void)
{
    return s_batt_pct;
}

/* ============================ 蜂鸣器 ============================ */
static volatile uint32_t s_buzz_toggles;
static volatile bool     s_buzz_active;

void app_buzzer_off(void)
{
    s_buzz_active = false;
    s_buzz_toggles = 0;
    HAL_TIM_Base_Stop_IT(&htim12);
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
}

void app_buzzer_tone(uint16_t freq_hz, uint16_t duration_ms)
{
    if (freq_hz < 100U || freq_hz > 10000U || duration_ms == 0U) {
        app_buzzer_off();
        return;
    }
    /* 1 MHz 计数, 每次中断翻转一次电平 -> 输出频率 = 1MHz / (2*(ARR+1)) */
    uint32_t arr = 1000000UL / (2UL * freq_hz);
    if (arr == 0) arr = 1;
    if (arr > 0xFFFF) arr = 0xFFFF;

    s_buzz_toggles = ((uint32_t)freq_hz * duration_ms) / 1000UL * 2UL;
    __HAL_TIM_SET_AUTORELOAD(&htim12, arr - 1U);
    __HAL_TIM_SET_COUNTER(&htim12, 0);
    __HAL_TIM_CLEAR_FLAG(&htim12, TIM_FLAG_UPDATE);
    s_buzz_active = true;
    HAL_TIM_Base_Start_IT(&htim12);
}

void TIM8_BRK_TIM12_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&htim12, TIM_FLAG_UPDATE) && __HAL_TIM_GET_IT_SOURCE(&htim12, TIM_IT_UPDATE)) {
        __HAL_TIM_CLEAR_IT(&htim12, TIM_IT_UPDATE);

        if (!s_buzz_active) {
            return;
        }
        HAL_GPIO_TogglePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);

        if (s_buzz_toggles) {
            if (--s_buzz_toggles == 0) {
                app_buzzer_off();
            }
        }
    }
}

/* ============================ LED ============================ */
typedef enum {
    LED_MODE_OFF = 0,
    LED_MODE_ON,
    LED_MODE_BLINK_SLOW,
    LED_MODE_BLINK_FAST,
    LED_MODE_HEARTBEAT,
} led_mode_t;

static led_mode_t s_led_mode = LED_MODE_HEARTBEAT;
static bool s_led_on;

void app_led_set(bool on)
{
    s_led_on = on;
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

void app_led_set_mode(uint8_t mode)
{
    if (mode <= LED_MODE_HEARTBEAT) {
        s_led_mode = (led_mode_t)mode;
    }
}

void app_led_poll(uint32_t now_ms)
{
    switch (s_led_mode) {
    case LED_MODE_OFF: app_led_set(false); break;
    case LED_MODE_ON:  app_led_set(true);  break;
    case LED_MODE_BLINK_SLOW: app_led_set((now_ms % 1000U) < 500U); break;
    case LED_MODE_BLINK_FAST: app_led_set((now_ms % 200U) < 100U); break;
    case LED_MODE_HEARTBEAT:
    default: {
        uint32_t p = now_ms % 2000U;
        app_led_set(p < 100U || (p > 200U && p < 300U));
        break;
    }
    }
}

/* ============================ 按键 / 开关 ============================ */
bool app_key_pressed(uint8_t idx)
{
    GPIO_TypeDef *port = (idx == 0) ? KEY1_GPIO_PORT : KEY2_GPIO_PORT;
    uint16_t pin = (idx == 0) ? KEY1_GPIO_PIN : KEY2_GPIO_PIN;
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

bool app_motor_enable_switch_closed(void)
{
    /* SW3 闭合 -> PD3 被拉到 GND -> 低电平 */
    return HAL_GPIO_ReadPin(MOTOR_EN_SW_GPIO_PORT, MOTOR_EN_SW_GPIO_PIN) == GPIO_PIN_RESET;
}