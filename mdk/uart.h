#ifndef __UART_H_
#define __UART_H_

#include "stm32f10x.h"
#include <stdint.h>

#define UART_PRINT_BAUDRATE    115200U
#define UART_RX_BUF_SIZE       16U     /* 接收缓冲区大小，根据最大帧长调整 */

/* 仅声明，定义在 uart.c 中 */
extern volatile uint8_t  UART_RX_FLAG;      /* 一帧接收完成标志 */
extern volatile uint8_t  RX_BUFF[UART_RX_BUF_SIZE]; /* 接收数据缓冲区 */
extern volatile uint16_t uart_rx_len;       /* 当前已接收字节数 */

void uart_init(void);
void uart_send(const uint8_t *data, uint16_t len);   /* 必须带长度 */
void uart_send_str(const char *s);                   /* 发 C 字符串 */
void uart_clear_rx(void);          /* 清空接收缓冲区 */

#endif
