/**
 * @file bsp_uart.c
 * @brief 串口驱动: 中断驱动的发送环形缓冲 + USART3 的 DMA 接收
 *
 * 三个口的分工:
 *   USART1  115200  调试日志(只发)
 *   USART3  1 Mbps  上位机协议(DMA 循环接收 + IDLE 断帧)
 *   USART6  115200  总线舵机(半双工, 收发方向由 PE7/PE8 控制)
 */
#include "board.h"
#include "config.h"
#include "ringbuf.h"
#include "app_tasks.h"      /* TaskHandle_t g_comm_task_handle */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define COMM_DMA_RX_SIZE 512

/* 上位机口收到数据就唤醒 task_comm, 不用等 1 ms 轮询。
 * 注意: 只有优先级号 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(=5)
 * 的中断才允许调用 FreeRTOS 的 FromISR API，nvic_init 里已按这个配好。 */
static inline void comm_notify_task(void)
{
    TaskHandle_t h = g_comm_task_handle;
    if (h != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(h, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

typedef struct {
    UART_HandleTypeDef *hu;
    ringbuf_t tx;
    ringbuf_t rx;
    volatile uint8_t tx_busy;
    volatile uint32_t tx_dropped;
    void (*on_tx_done)(void);
} uart_port_t;

static uint8_t dbg_tx_buf[1024];
static uint8_t comm_tx_buf[COMM_TX_RING_SIZE];
static uint8_t comm_rx_buf[COMM_RX_RING_SIZE];
static uint8_t servo_tx_buf[256];
static uint8_t servo_rx_buf[256];

static uart_port_t port_dbg;
static uart_port_t port_comm;
static uart_port_t port_servo;

/* USART3 DMA 接收 */
static uint8_t  dma_rx_buf[COMM_DMA_RX_SIZE];
static uint16_t dma_rx_last;

static void uart_tx_kick(uart_port_t *p)
{
    if (!p->tx_busy) {
        p->tx_busy = 1;
        SET_BIT(p->hu->Instance->CR1, USART_CR1_TXEIE);
    }
}

static void uart_port_setup(uart_port_t *p, UART_HandleTypeDef *hu,
                            uint8_t *tx_storage, uint16_t tx_size,
                            uint8_t *rx_storage, uint16_t rx_size)
{
    p->hu = hu;
    p->tx_busy = 0;
    p->tx_dropped = 0;
    p->on_tx_done = NULL;
    rb_init(&p->tx, tx_storage, tx_size);
    rb_init(&p->rx, rx_storage, rx_size);
}

void bsp_uart_init(void)
{
    uart_port_setup(&port_dbg, &huart1, dbg_tx_buf, sizeof(dbg_tx_buf), NULL, 0);
    uart_port_setup(&port_comm, &huart3, comm_tx_buf, sizeof(comm_tx_buf), comm_rx_buf, sizeof(comm_rx_buf));
    uart_port_setup(&port_servo, &huart6, servo_tx_buf, sizeof(servo_tx_buf), servo_rx_buf, sizeof(servo_rx_buf));

    /* USART1: 只开 TXE/TC 中断 */
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_TXE);
    CLEAR_BIT(USART1->CR1, USART_CR1_TXEIE);   /* 先关, 有数据再开 */

    /* USART6: TXE + RXNE */
    CLEAR_BIT(USART6->CR1, USART_CR1_TXEIE);
    SET_BIT(USART6->CR1, USART_CR1_RXNEIE);

    /* USART3: RX 用 DMA 循环 + IDLE 断帧 */
    HAL_DMA_Start(&hdma_usart3_rx, (uint32_t)&(USART3->DR), (uint32_t)dma_rx_buf, COMM_DMA_RX_SIZE);
    /* 打开半满/全满中断: 长时间连续收数时也能及时搬走, 不依赖 IDLE */
    __HAL_DMA_ENABLE_IT(&hdma_usart3_rx, DMA_IT_TC | DMA_IT_HT);
    SET_BIT(USART3->CR3, USART_CR3_DMAR);
    SET_BIT(USART3->CR1, USART_CR1_IDLEIE);
    dma_rx_last = 0;

    /* USART6 默认: 关闭发送缓冲, 打开接收缓冲 */
    HAL_GPIO_WritePin(SERVO_TX_EN_GPIO_PORT, SERVO_TX_EN_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SERVO_RX_EN_GPIO_PORT, SERVO_RX_EN_GPIO_PIN, GPIO_PIN_RESET);
}

/* ============================ 通用发送 ============================ */
uint16_t uart_send(uart_port_t *p, const uint8_t *data, uint16_t len)
{
    /* 整帧写入: 空间不够就整帧丢弃。
     * 不能"能写多少写多少"——那会把一帧截断成半帧, 上位机永远解析不出来,
     * 而且半帧垃圾会一直堵在缓冲里。流式数据丢一帧无所谓, 断帧不行。 */
    if (len == 0) {
        return 0;
    }
    if (rb_space(&p->tx) < len) {
        p->tx_dropped++;
        return 0;
    }
    uint16_t n = rb_write(&p->tx, data, len);
    if (n) {
        uart_tx_kick(p);
    }
    return n;
}

uint16_t uart_send_str(uart_port_t *p, const char *s)
{
    return uart_send(p, (const uint8_t *)s, (uint16_t)strlen(s));
}

/* ============================ 对外 API ============================ */
void log_write(const char *s, uint32_t len)
{
    uart_send(&port_dbg, (const uint8_t *)s, (uint16_t)len);
}

void log_printf(const char *fmt, ...)
{
#if LOG_ENABLE
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        uart_send(&port_dbg, (const uint8_t *)buf, (uint16_t)((n < (int)sizeof(buf)) ? n : (int)sizeof(buf) - 1));
    }
#else
    (void)fmt;
#endif
}

void log_init(void)
{
    log_printf("\r\n\r\n=== RRC Controller FW %d.%d.%d (HW V1.1) ===\r\n",
               FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH);
    log_printf("[clk] SYSCLK=%lu Hz, HSE=%lu Hz\r\n",
               (unsigned long)SystemCoreClock, (unsigned long)BOARD_HSE_HZ);
}

void comm_send(const uint8_t *data, uint16_t len)
{
    uart_send(&port_comm, data, len);
}

uint16_t comm_rx_available(void)
{
    return rb_count(&port_comm.rx);
}

uint16_t comm_rx_read(uint8_t *dst, uint16_t len)
{
    return rb_read(&port_comm.rx, dst, len);
}

void comm_rx_flush(void)
{
    rb_reset(&port_comm.rx);
}

/* ---- 总线舵机口 ---- */
void servo_uart_tx_mode(bool tx)
{
    if (tx) {
        HAL_GPIO_WritePin(SERVO_RX_EN_GPIO_PORT, SERVO_RX_EN_GPIO_PIN, GPIO_PIN_SET);   /* 关接收 */
        HAL_GPIO_WritePin(SERVO_TX_EN_GPIO_PORT, SERVO_TX_EN_GPIO_PIN, GPIO_PIN_RESET); /* 开发送 */
    } else {
        HAL_GPIO_WritePin(SERVO_TX_EN_GPIO_PORT, SERVO_TX_EN_GPIO_PIN, GPIO_PIN_SET);   /* 关发送 */
        HAL_GPIO_WritePin(SERVO_RX_EN_GPIO_PORT, SERVO_RX_EN_GPIO_PIN, GPIO_PIN_RESET); /* 开接收 */
    }
}

uint16_t servo_uart_send(const uint8_t *data, uint16_t len)
{
    return uart_send(&port_servo, data, len);
}

uint16_t servo_uart_read(uint8_t *dst, uint16_t len)
{
    return rb_read(&port_servo.rx, dst, len);
}

void servo_uart_flush(void)
{
    rb_reset(&port_servo.rx);
}

bool servo_uart_tx_idle(void)
{
    return (port_servo.tx_busy == 0) && (rb_count(&port_servo.tx) == 0);
}

void servo_uart_set_tx_done_cb(void (*cb)(void))
{
    port_servo.on_tx_done = cb;
}

/* ============================ 中断服务 ============================ */
static void uart_irq_tx(uart_port_t *p)
{
    USART_TypeDef *u = p->hu->Instance;
    uint32_t sr = u->SR;

    if ((sr & USART_SR_TXE) && (u->CR1 & USART_CR1_TXEIE)) {
        uint8_t b;
        if (rb_get(&p->tx, &b)) {
            u->DR = b;
        } else {
            CLEAR_BIT(u->CR1, USART_CR1_TXEIE);
            SET_BIT(u->CR1, USART_CR1_TCIE);   /* 等最后一位发完 */
        }
    }

    if ((sr & USART_SR_TC) && (u->CR1 & USART_CR1_TCIE)) {
        CLEAR_BIT(u->CR1, USART_CR1_TCIE);
        p->tx_busy = 0;
        if (p->on_tx_done) {
            p->on_tx_done();
        }
        if (rb_count(&p->tx)) {
            uart_tx_kick(p);
        }
    }
}

static void uart_irq_rx_push(uart_port_t *p)
{
    USART_TypeDef *u = p->hu->Instance;
    while (u->SR & USART_SR_RXNE) {
        uint8_t b = (uint8_t)(u->DR & 0xFFU);
        rb_put(&p->rx, b);
    }
}

void USART1_IRQHandler(void)
{
    uart_irq_tx(&port_dbg);
    /* 调试口收到的数据直接丢弃 */
    if (USART1->SR & USART_SR_RXNE) {
        (void)USART1->DR;
    }
}

void USART3_IRQHandler(void)
{
    USART_TypeDef *u = USART3;
    uint32_t sr = u->SR;
    uart_irq_tx(&port_comm);

    /* IDLE 断帧: 把 DMA 已收到的数据搬进环形缓冲 */
    if ((sr & USART_SR_IDLE) && (u->CR1 & USART_CR1_IDLEIE)) {
        /* 读 SR 再读 DR 清 IDLE 标志 */
        volatile uint32_t tmp;
        tmp = u->SR;
        tmp = u->DR;
        (void)tmp;

        uint16_t pos = (uint16_t)(COMM_DMA_RX_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart3_rx));
        if (pos != dma_rx_last) {
            uint16_t n = (pos > dma_rx_last) ? (uint16_t)(pos - dma_rx_last)
                                             : (uint16_t)(COMM_DMA_RX_SIZE - dma_rx_last + pos);
            if (n <= COMM_DMA_RX_SIZE) {
                for (uint16_t i = 0; i < n; i++) {
                    rb_put(&port_comm.rx, dma_rx_buf[(dma_rx_last + i) % COMM_DMA_RX_SIZE]);
                }
            }
            dma_rx_last = pos;
            comm_notify_task();
        }
    }

    /* 溢出/噪声/帧错误: 清标志, 统计 */
    if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        volatile uint32_t tmp = u->DR;
        (void)tmp;
    }
}

void USART6_IRQHandler(void)
{
    uart_irq_tx(&port_servo);
    uart_irq_rx_push(&port_servo);

    if (USART6->SR & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        volatile uint32_t tmp = USART6->DR;
        (void)tmp;
    }
}

/* DMA1 Stream1 (USART3 RX) 中断: 半满/全满时也搬一次, 避免 IDLE 间隔太长丢数据 */
void DMA1_Stream1_IRQHandler(void)
{
    if (__HAL_DMA_GET_FLAG(&hdma_usart3_rx, DMA_FLAG_TCIF1_5) ||
        __HAL_DMA_GET_FLAG(&hdma_usart3_rx, DMA_FLAG_HTIF1_5)) {
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, DMA_FLAG_TCIF1_5);
        __HAL_DMA_CLEAR_FLAG(&hdma_usart3_rx, DMA_FLAG_HTIF1_5);

        uint16_t pos = (uint16_t)(COMM_DMA_RX_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart3_rx));
        if (pos != dma_rx_last) {
            uint16_t n = (pos > dma_rx_last) ? (uint16_t)(pos - dma_rx_last)
                                             : (uint16_t)(COMM_DMA_RX_SIZE - dma_rx_last + pos);
            for (uint16_t i = 0; i < n; i++) {
                rb_put(&port_comm.rx, dma_rx_buf[(dma_rx_last + i) % COMM_DMA_RX_SIZE]);
            }
            dma_rx_last = pos;
            comm_notify_task();
        }
    }
}
