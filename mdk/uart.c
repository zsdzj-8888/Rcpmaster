
//CR2（停止位）→ CR1（字长 + 校验 + 收发使能）→ CR3（硬件流控）→ 根据 PCLK 计算并设置 BRR 波特率寄存器
//cmd -> cr1里面的UE

//DR是发送寄存器

/**
 * uart.c — USART1 中断收发，用于向上位机打印调试信息
 * MCU : STM32F103C8T6  72MHz  标准库
 * 引脚: PA9 = USART1_TX  -> 接 CH340/上位机的 RX
 *       PA10 = USART1_RX <- 接 CH340/上位机的 TX
 */
#include "uart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

volatile uint8_t  UART_RX_FLAG = 0;
volatile uint8_t  RX_BUFF[UART_RX_BUF_SIZE] = {0};
volatile uint16_t uart_rx_len = 0;

#define UARTx           USART1
#define UART_IRQn       USART1_IRQn
#define UART_IRQHandler USART1_IRQHandler

#define UART_GPIO       GPIOA
#define UART_GPIO_CLK   RCC_APB2Periph_GPIOA
#define UART_CLK        RCC_APB2Periph_USART1
#define UART_TX_PIN     GPIO_Pin_9
#define UART_RX_PIN     GPIO_Pin_10



void uart_init(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_APB2PeriphClockCmd(UART_GPIO_CLK | UART_CLK, ENABLE);

    /* TX 复用推挽输出 */
    gpio.GPIO_Pin   = UART_TX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(UART_GPIO, &gpio);

    /* RX 上拉输入 */
    gpio.GPIO_Pin   = UART_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(UART_GPIO, &gpio);

    usart.USART_BaudRate            = UART_PRINT_BAUDRATE;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UARTx, &usart);

    USART_ITConfig(UARTx, USART_IT_RXNE, ENABLE);         
		USART_ITConfig(UARTx, USART_IT_IDLE, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic.NVIC_IRQChannel                   = UART_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(UARTx, ENABLE);
}


void uart_send(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if((data == 0) || (len == 0)) return;

    for(i = 0; i < len; i++)
    {
        while(USART_GetFlagStatus(UARTx, USART_FLAG_TXE) == RESET);
        USART_SendData(UARTx, data[i]);
    }
    while(USART_GetFlagStatus(UARTx, USART_FLAG_TC) == RESET);
}

void uart_send_str(const char *s)
{
    uart_send((const uint8_t *)s, (uint16_t)strlen(s));
}


void USART1_IRQHandler(void)
{
    uint8_t dat;
    volatile uint16_t tmp;

    /* 1. 收到字节：一次中断把 RXNE 里积压的字节全部取走 */
    while(USART_GetFlagStatus(UARTx, USART_FLAG_RXNE) != RESET)
    {
        dat = (uint8_t)USART_ReceiveData(UARTx);   /* 读 DR 自动清 RXNE / ORE */

        /* 防溢出：缓冲区没满才存，满了丢弃但不清标志外的数据 */
        if(uart_rx_len < (UART_RX_BUF_SIZE - 1U))
        {
            RX_BUFF[uart_rx_len++] = dat;
        }
    }

    /* 2. 总线空闲：一帧接收结束，置标志（必须在 RXNE 处理之后） */
    if(USART_GetITStatus(UARTx, USART_IT_IDLE) != RESET)
    {
        /* 硬件规定：先读 SR，再读 DR，清除 IDLE 标志 */
        tmp = UARTx->SR;
        tmp = UARTx->DR;
        (void)tmp;

        if(uart_rx_len > 0U)
        {
            RX_BUFF[uart_rx_len] = 0x00;   /* 方便当字符串看 */
            UART_RX_FLAG = 1;              /* 标记一帧收完 */
        }
    }
}

void uart_clear_rx(void)
{
    uart_rx_len = 0;       // 长度清零，相当于清空有效数据
    UART_RX_FLAG = 0;      // 标志复位
}






