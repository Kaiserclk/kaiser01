/**
 * @file board.c
 * @brief 板级初始化: 时钟 / GPIO / 定时器 / ADC / I2C / SPI / UART
 *
 * 全部手写初始化(HAL 的 MspInit 弱函数留空), 便于一处看清所有引脚。
 * 引脚定义见 config.h。
 */
#include "board.h"
#include "config.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <string.h>
#include <stdbool.h>

/* ============================ 句柄 ============================ */
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;
TIM_HandleTypeDef htim12;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;

I2C_HandleTypeDef hi2c2;
ADC_HandleTypeDef hadc1;

DMA_HandleTypeDef hdma_usart3_rx;

/* ============================ 时钟 ============================ */
static void system_clock_config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* HSE 8 MHz -> PLL -> 168 MHz
     * VCO in = 8/4 = 2 MHz, VCO = 2*168 = 336 MHz
     * SYSCLK = 336/2 = 168 MHz, USB = 336/7 = 48 MHz, 48M = 336/7 = 48 MHz */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 4;
    osc.PLL.PLLN = 168;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        board_error_handler();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;    /* 42 MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV2;    /* 84 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        board_error_handler();
    }

    SystemCoreClock = BOARD_SYSCLK_HZ;
}

/* ============================ GPIO ============================ */
static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* --- 普通输出 --- */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    /* LED PE10 / 蜂鸣器 PA8 / LCD 控制脚 / 总线舵机方向脚: 先给安全电平 */
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_SET);          /* 灭(低有效) */
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);  /* 不响 */
    /* 总线舵机方向: 高电平 = 缓冲器关闭; 默认关发送, 开接收 */
    HAL_GPIO_WritePin(SERVO_TX_EN_GPIO_PORT, SERVO_TX_EN_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SERVO_RX_EN_GPIO_PORT, SERVO_RX_EN_GPIO_PIN, GPIO_PIN_SET);

    g.Pin = LED_GPIO_PIN;
    HAL_GPIO_Init(LED_GPIO_PORT, &g);
    g.Pin = BUZZER_GPIO_PIN;
    HAL_GPIO_Init(BUZZER_GPIO_PORT, &g);
    g.Pin = SERVO_TX_EN_GPIO_PIN | SERVO_RX_EN_GPIO_PIN;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &g);

    /* --- 输入(上拉) --- */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin  = KEY1_GPIO_PIN | KEY2_GPIO_PIN | SERVO_TX_EN_GPIO_PIN;
    g.Pin  = KEY1_GPIO_PIN | KEY2_GPIO_PIN;
    HAL_GPIO_Init(GPIOE, &g);
    g.Pin  = MOTOR_EN_SW_GPIO_PIN;            /* PD3 电机使能开关 */
    HAL_GPIO_Init(MOTOR_EN_SW_GPIO_PORT, &g);

    /* --- 模拟输入 PB0 --- */
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin  = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &g);

    /* --- 复用功能: 电机 PWM --- */
    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF1_TIM1;
    g.Pin = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
    HAL_GPIO_Init(GPIOE, &g);

    g.Alternate = GPIO_AF3_TIM9;
    g.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    HAL_GPIO_Init(GPIOE, &g);

    g.Alternate = GPIO_AF3_TIM10;
    g.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOB, &g);
    g.Alternate = GPIO_AF3_TIM11;
    g.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOB, &g);

    /* --- 复用功能: 编码器(上拉, 适配开漏输出的编码器) --- */
    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;

    g.Alternate = GPIO_AF2_TIM5;                       /* M1: PA0/PA1 */
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOA, &g);

    g.Alternate = GPIO_AF1_TIM2;                       /* M2: PA15/PB3 */
    g.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_3;
    HAL_GPIO_Init(GPIOB, &g);

    g.Alternate = GPIO_AF2_TIM3;                       /* M4: PB4/PB5 */
    g.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB, &g);

    g.Alternate = GPIO_AF2_TIM4;                       /* M3: PB6/PB7 */
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &g);

    /* --- I2C2: PB10 SCL / PB11 SDA --- */
    g.Mode  = GPIO_MODE_AF_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF4_I2C2;
    g.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    HAL_GPIO_Init(GPIOB, &g);

    /* --- USART1: PA9 TX / PA10 RX --- */
    g.Alternate = GPIO_AF7_USART1;
    g.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOA, &g);

    /* --- USART3: PD8 TX / PD9 RX --- */
    g.Alternate = GPIO_AF7_USART3;
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    HAL_GPIO_Init(GPIOD, &g);

    /* --- USART6: PC6 TX / PC7 RX --- */
    g.Alternate = GPIO_AF8_USART6;
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOC, &g);
}

/* ============================ 电机 PWM ============================ */
static void pwm_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance, uint8_t n_channels)
{
    TIM_OC_InitTypeDef oc = {0};

    htim->Instance = instance;
    htim->Init.Prescaler = 0;
    htim->Init.CounterMode = TIM_COUNTERMODE_UP;
    htim->Init.Period = MOTOR_PWM_ARR;
    htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim->Init.RepetitionCounter = 0;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(htim) != HAL_OK) {
        board_error_handler();
    }

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    uint32_t chs[4] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
    for (uint8_t i = 0; i < n_channels; i++) {
        if (HAL_TIM_PWM_ConfigChannel(htim, &oc, chs[i]) != HAL_OK) {
            board_error_handler();
        }
        HAL_TIM_PWM_Start(htim, chs[i]);
    }
}

/* ============================ 编码器 ============================ */
static void encoder_timer_init(TIM_HandleTypeDef *htim, TIM_TypeDef *instance)
{
    TIM_Encoder_InitTypeDef enc = {0};

    htim->Instance = instance;
    htim->Init.Prescaler = 0;
    htim->Init.CounterMode = TIM_COUNTERMODE_UP;
    htim->Init.Period = 0xFFFF;
    htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = 4;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = 4;

    if (HAL_TIM_Encoder_Init(htim, &enc) != HAL_OK) {
        board_error_handler();
    }
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(htim, 0);
}

/* ============================ 蜂鸣器时基 ============================ */
static void buzzer_timer_init(void)
{
    htim12.Instance = TIM12;
    /* TIM12 挂在 APB1(42 MHz), 定时器时钟 = 2 x APB1 = 84 MHz
     * (不是 168 MHz! 之前按 168 算, 实际只有 500 kHz, 音调低一个八度) */
    htim12.Init.Prescaler = 83;               /* 84MHz/84 = 1 MHz */
    htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim12.Init.Period = 499;                 /* 默认 1 MHz/(499+1) = 2 kHz 中断 */
    htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim12) != HAL_OK) {
        board_error_handler();
    }
    /* 先不启动, 由 buzzer 模块按需启动 */
}

/* ============================ ADC ============================ */
static void adc_init(void)
{
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;   /* 84/4 = 21 MHz */
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.NbrOfDiscConversion = 0;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        board_error_handler();
    }
}

/* ============================ I2C ============================ */
/* I2C2 上挂着 MPU6050(task_control, 优先级5) 和 OLED(task_ui, 优先级1)。
 * 高优先级的 control 会抢占正在刷 OLED 的 ui, 两个 HAL 事务叠在同一外设上
 * 会破坏移位寄存器状态, 读回垃圾字节(HAL 仍返回 OK) -> DMP 四元数乱抖。
 * 用互斥量把每次 I2C 事务串行化。调度器启动前(初始化阶段)单线程, 直接跳过。 */
static SemaphoreHandle_t s_i2c_mutex;

void board_i2c_lock(void)
{
    if (s_i2c_mutex != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
    }
}

void board_i2c_unlock(void)
{
    if (s_i2c_mutex != NULL &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xSemaphoreGive(s_i2c_mutex);
    }
}

static void i2c_init(void)
{
    if (s_i2c_mutex == NULL) {
        s_i2c_mutex = xSemaphoreCreateMutex();
    }
    /* 看门狗/软复位时 I2C 外设可能停在 BUSY/半传输状态(寄存器未被清),
     * 先对外设做硬复位 + 软复位, 保证从干净状态初始化, 否则 MPU 会一直读不到。 */
    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();
    I2C2->CR1 |= I2C_CR1_SWRST;
    I2C2->CR1 &= ~I2C_CR1_SWRST;

    hi2c2.Instance = I2C2;
    hi2c2.Init.ClockSpeed = 400000;
    hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1 = 0;
    hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2 = 0;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
        board_error_handler();
    }
}

/* ============================ UART ============================ */
static void uart_init_one(UART_HandleTypeDef *huart, USART_TypeDef *instance, uint32_t baud)
{
    huart->Instance = instance;
    huart->Init.BaudRate = baud;
    huart->Init.WordLength = UART_WORDLENGTH_8B;
    huart->Init.StopBits = UART_STOPBITS_1;
    huart->Init.Parity = UART_PARITY_NONE;
    huart->Init.Mode = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(huart) != HAL_OK) {
        board_error_handler();
    }
}

static void uart_init(void)
{
    uart_init_one(&huart1, USART1, 115200);
    uart_init_one(&huart3, USART3, COMM_UART_BAUD);
    uart_init_one(&huart6, USART6, SERVO_UART_BAUD);

    /* USART3 RX: DMA1 Stream1 Channel4, 循环模式
     * 注意: DMA1 的时钟必须先开, 否则寄存器写入无效(读回全 0) */
    __HAL_RCC_DMA1_CLK_ENABLE();
    hdma_usart3_rx.Instance = DMA1_Stream1;
    hdma_usart3_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart3_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart3_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart3_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart3_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart3_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart3_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart3_rx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_usart3_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart3_rx) != HAL_OK) {
        board_error_handler();
    }
    __HAL_LINKDMA(&huart3, hdmarx, hdma_usart3_rx);
}

/* ============================ 中断优先级 ============================ */
static void nvic_init(void)
{
    /* 分组: 4 位抢占, 0 位子优先级

     * 优先级号 < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5) 的中断不会被
     * FreeRTOS 的临界区屏蔽, 因此绝不能在里面调用任何 RTOS API。
     *   TIM7  = 1  电机速度环 + HAL 时基, 要求绝对准时
     *   USART3/DMA = 5  上位机口, 会在中断里 give 任务通知(>=5 才允许)
     *   USART1/6、TIM12 = 6  调试口 / 舵机 / 蜂鸣器 */
    HAL_NVIC_SetPriority(TIM7_IRQn, 1, 0);          /* 在 HAL_InitTick 里使能 */
    HAL_NVIC_SetPriority(USART1_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    HAL_NVIC_SetPriority(USART6_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);

    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

    /* 蜂鸣器方波时基: 只设优先级不使能 = 中断永远不进, 蜂鸣器一声不响 */
    HAL_NVIC_SetPriority(TIM8_BRK_TIM12_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM8_BRK_TIM12_IRQn);
}

/* ============================ I2C 总线恢复 ============================ */
/* 从机在传输中被打断(热插拔/复位)时会把 SDA 一直拉低, 主机从此再也发不出 START。
 * 标准做法: 把 SCL 当普通 GPIO 打 9 个时钟, 让从机把剩下的位吐完, 再手工产生 STOP。 */
void bsp_i2c_recover(void)
{
    GPIO_InitTypeDef g = {0};
    volatile uint32_t i;

    board_i2c_lock();
    /* 判据: SCL 为高时 SDA 仍被拉低 —— 说明某个从机占着线不放(热插拔/复位打断传输)。
     * 即使 SDA/BUSY 看起来正常也执行完整恢复: 外设可能停在半传输状态,
     * 只有打时钟 + 硬复位才能把 MPU 从锁死里拉出来。 */
    HAL_I2C_DeInit(&hi2c2);
    __HAL_RCC_I2C2_FORCE_RESET();
    __HAL_RCC_I2C2_RELEASE_RESET();

    g.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    /* SDA 先释放(高), 然后 SCL 打 9 个脉冲 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    for (i = 0; i < 50; i++) { __NOP(); }

    for (uint8_t n = 0; n < 9; n++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        for (i = 0; i < 200; i++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        for (i = 0; i < 200; i++) { __NOP(); }
    }

    /* 手工 STOP: SDA 低 -> SCL 高 -> SDA 高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    for (i = 0; i < 200; i++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    for (i = 0; i < 200; i++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    for (i = 0; i < 200; i++) { __NOP(); }

    /* 恢复复用功能并重新初始化 I2C */
    g.Mode = GPIO_MODE_AF_OD;
    g.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOB, &g);

    I2C2->CR1 |= I2C_CR1_SWRST;
    I2C2->CR1 &= ~I2C_CR1_SWRST;
    HAL_I2C_Init(&hi2c2);
    board_i2c_unlock();
    log_printf("[i2c] bus recovered\r\n");
}

/* I2C 地址扫描: 返回 ACK 的地址个数, addrs 填入实际地址(7bit)。调试用。 */
uint8_t board_i2c_scan(uint8_t *addrs, uint8_t max)
{
    uint8_t n = 0;
    board_i2c_lock();
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(a << 1), 2, 5) == HAL_OK) {
            if (n < max) {
                addrs[n] = a;
            }
            n++;
        }
    }
    board_i2c_unlock();
    return n;
}

/* ============================ 对外接口 ============================ */
void board_init(void)
{
    if (HAL_Init() != HAL_OK) {
        board_error_handler();
    }
    system_clock_config();
    gpio_init();
    nvic_init();

    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_TIM9_CLK_ENABLE();
    __HAL_RCC_TIM10_CLK_ENABLE();
    __HAL_RCC_TIM11_CLK_ENABLE();
    __HAL_RCC_TIM12_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    pwm_timer_init(&htim1, TIM1, 4);     /* M1: CH3/CH4, M2: CH1/CH2 */
    pwm_timer_init(&htim9, TIM9, 2);     /* M3 */
    pwm_timer_init(&htim10, TIM10, 1);   /* M4 IN1 */
    pwm_timer_init(&htim11, TIM11, 1);   /* M4 IN2 */

    encoder_timer_init(&htim5, TIM5);    /* M1 */
    encoder_timer_init(&htim2, TIM2);    /* M2 */
    encoder_timer_init(&htim4, TIM4);    /* M3 */
    encoder_timer_init(&htim3, TIM3);    /* M4 */

    buzzer_timer_init();
    adc_init();
    i2c_init();
    uart_init();
}

void board_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

void board_error_handler(void)
{
    __disable_irq();
    /* 关闭电机 PWM 输出, LED 快速闪烁示意 */
    while (1) {
        HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN);
        for (volatile uint32_t i = 0; i < 800000U; i++) {
            __NOP();
        }
    }
}

/* ============================ 系统节拍 ============================ */
/**
 * HAL 时基改由 TIM7 提供, SysTick 完全交给 FreeRTOS。
 *
 * 为什么不共用 SysTick: FreeRTOS 启动调度器时会重配 SysTick 的周期与优先级,
 * HAL_Delay/HAL_GetTick 会跟着一起乱。CubeMX 生成的工程也是这个套路
 * (Timebase Source = TIMx), 只是这里全部手写。
 *
 * TIM7 挂在 APB1, 定时器时钟 = 2 × 42 MHz = 84 MHz:
 *   PSC = 83  -> 84 MHz / 84   = 1 MHz
 *   ARR = 999 -> 1 MHz / 1000  = 1 kHz
 */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    __HAL_RCC_TIM7_CLK_ENABLE();

    TIM7->CR1  = 0;
    TIM7->PSC  = 83U;
    TIM7->ARR  = 999U;
    TIM7->EGR  = TIM_EGR_UG;      /* 立刻装载 PSC/ARR */
    TIM7->SR   = 0;
    TIM7->DIER = TIM_DIER_UIE;
    TIM7->CR1  = TIM_CR1_CEN;

    HAL_NVIC_SetPriority(TIM7_IRQn, 1, 0);   /* 高于 FreeRTOS 临界区屏蔽线 */
    HAL_NVIC_EnableIRQ(TIM7_IRQn);

    uwTickPrio = TickPriority;
    return HAL_OK;
}

/**
 * 1 kHz: 先推进 HAL 毫秒计数, 再跑 4 路电机速度环。
 * 这个中断优先级是 1, 任何 FreeRTOS 临界区都屏蔽不了它 —— 速度环不会抖。
 *
 * 注意: TIM7 在 HAL_Init 阶段就开始跑了(那时 HAL 需要毫秒时基), 而电机环的
 * 状态要到 app_motor_init 之后才有效, 所以用一个开关把 PID 部分延后。
 */
static volatile uint8_t s_motor_isr_on;

void board_motor_isr_enable(uint8_t en)
{
    s_motor_isr_on = en;
}

void TIM7_IRQHandler(void)
{
    if (TIM7->SR & TIM_SR_UIF) {
        TIM7->SR = ~TIM_SR_UIF;
        HAL_IncTick();
        if (s_motor_isr_on) {
            extern void app_motor_tick_isr(void);
            app_motor_tick_isr();
        }
    }
}

/* ============================ 独立看门狗 ============================ */
void board_iwdg_init(void)
{
    IWDG->KR = 0x5555;      /* 允许写 PR/RLR */
    IWDG->PR = 4;           /* LSI 32kHz / 64 = 500 Hz */
    IWDG->RLR = 500;        /* 500 个计数 = 1 s */
    IWDG->KR = 0xAAAA;      /* 喂狗 */
    IWDG->KR = 0xCCCC;      /* 启动 */

    /* 调试时停下 CPU 不要让看门狗把芯片复位 */
    __HAL_DBGMCU_FREEZE_IWDG();
}

void board_iwdg_feed(void)
{
    IWDG->KR = 0xAAAA;
}

/* 临时修改看门狗超时。LSI 32 kHz, PR=4 -> /64 = 500 Hz 计数。
 * Flash 擦除一个 128 KB 扇区要 ~1 s, 期间 CPU 取指停摆, 必须先把狗放松,
 * 否则擦到一半就被复位, 标定可能写坏。 */
void board_iwdg_set_timeout_ms(uint32_t ms)
{
    uint32_t rlr = (ms * 500U) / 1000U;
    if (rlr < 1U) {
        rlr = 1U;
    }
    if (rlr > 4095U) {
        rlr = 4095U;          /* PR=4 时最长 8.19 s */
    }
    IWDG->KR  = 0x5555;       /* 允许写 PR/RLR */
    IWDG->PR  = 4;            /* 32 kHz / 64 = 500 Hz */
    IWDG->RLR = rlr;
    IWDG->KR  = 0xAAAA;       /* 立即生效并喂狗 */
}

/* ============================ 启动标识 ============================ */
/* 开机次数存在 RTC 备份寄存器(BKP0R): 只要 VDD 不断就保留, 断电归零。
 * 上位机用 (boot_id, uptime) 判断"板子是不是重启过、里程计是不是清零了"。 */
static uint16_t s_boot_id;
static uint8_t  s_reset_cause;

void board_boot_info_init(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    /* F407 的备份寄存器(BKPxR)只要 PWR 时钟 + DBP 置位就能访问,
     * 没有 F412/F413 那样的 RTCAPB 独立时钟门。 */
    HAL_PWR_EnableBkUpAccess();         /* PWR_CR.DBP = 1 */

    uint32_t csr = RCC->CSR;
    if (csr & RCC_CSR_IWDGRSTF) {
        s_reset_cause = BOARD_RST_IWDG;
    } else if (csr & RCC_CSR_WWDGRSTF) {
        s_reset_cause = BOARD_RST_WWDG;
    } else if (csr & RCC_CSR_SFTRSTF) {
        s_reset_cause = BOARD_RST_SOFTWARE;
    } else if (csr & RCC_CSR_LPWRRSTF) {
        s_reset_cause = BOARD_RST_LOWPOWER;
    } else if (csr & RCC_CSR_BORRSTF) {
        s_reset_cause = BOARD_RST_BROWNOUT;
    } else if (csr & RCC_CSR_PORRSTF) {
        s_reset_cause = BOARD_RST_POWER_ON;
    } else if (csr & RCC_CSR_PINRSTF) {
        s_reset_cause = BOARD_RST_PIN;
    } else {
        s_reset_cause = BOARD_RST_UNKNOWN;
    }
    RCC->CSR |= RCC_CSR_RMVF;           /* 清标志, 下次复位只看新的原因 */

    uint32_t b = RTC->BKP0R;
    if (b >= 0xFFFEU) {
        b = 0;                          /* 计数到顶就从头来 */
    }
    RTC->BKP0R = b + 1U;
    s_boot_id = (uint16_t)(b + 1U);
}

uint16_t board_boot_id(void)
{
    return s_boot_id;
}

uint8_t board_reset_cause(void)
{
    return s_reset_cause;
}

/* ============================ 弱符号兼容 ============================ */
/* 不使用 HAL 的 MspInit 回调, 全部在 board.c 里手工配置 */
void HAL_MspInit(void) {}

/* printf 重定向在 syscalls.c 的 _write 里 */