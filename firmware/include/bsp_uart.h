/**
 * @file bsp_uart.h
 * @brief 串口 BSP
 */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include <stdbool.h>

void     bsp_uart_init(void);

/* 调试口(USART1) */
void     log_init(void);
void     log_write(const char *s, uint32_t len);
void     log_printf(const char *fmt, ...);

/* 上位机口(USART3) */
void     comm_send(const uint8_t *data, uint16_t len);
uint16_t comm_rx_available(void);
uint16_t comm_rx_read(uint8_t *dst, uint16_t len);
void     comm_rx_flush(void);

/* 总线舵机口(USART6, 半双工) */
void     servo_uart_tx_mode(bool tx);
uint16_t servo_uart_send(const uint8_t *data, uint16_t len);
uint16_t servo_uart_read(uint8_t *dst, uint16_t len);
void     servo_uart_flush(void);
bool     servo_uart_tx_idle(void);
void     servo_uart_set_tx_done_cb(void (*cb)(void));

#endif /* BSP_UART_H */