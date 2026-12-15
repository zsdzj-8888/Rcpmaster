#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"
#include <stdint.h>

/* ============================================================
 * 四路编码器读取（接线来自板子的 O 脚）
 *
 * 编码器   引脚             方式
 *  E1    PA15 / PB3       软件 4 倍频（EXTI3 + EXTI15_10）
 *  E2    PB4  / PB5       软件 4 倍频（EXTI4 + EXTI9_5）
 *  E3    PB6  / PB7       硬件编码器接口（TIM4_CH1/CH2，4 倍频）
 *  E4    PB8  / PB9       软件 4 倍频（EXTI9_5）
 *
 * 为什么只有 E3 能用硬件：TIM2 被 M1/M2 的 PWM 占着（PA0~PA3），
 * TIM3 被 M3/M4 的 PWM 占着（PA6/PA7/PB0/PB1），只剩 TIM4 空闲，
 * 而一个定时器只能解一路正交编码器（CH1/CH2）。所以 E1/E2/E4 走 EXTI 软件解码。
 *
 * 注意：PA15 / PB3 / PB4 是 JTAG 脚，encoder_init() 里已 GPIO_Remap_SWJ_JTAGDisable（SWD 保留）。
 * ============================================================ */

/* 方向取反掩码：某一路计数方向反了就把它对应位置 1
 * bit0=E1  bit1=E2  bit2=E3  bit3=E4 */
#ifndef ENC_REVERSE_MASK
#define ENC_REVERSE_MASK    0x00u
#endif

void    encoder_init(void);

/* m = 1~4，返回累计计数（4 倍频，带符号）。越界返回 0 */
int32_t encoder_get(uint8_t m);

/* 取走自上次调用以来的增量（PID 直接用这个） */
int32_t encoder_take_delta(uint8_t m);

/* 清零：m = 0 全部，1~4 单路 */
void    encoder_reset(uint8_t m);

/* 该路是否走硬件编码器接口：1 = 硬件（E3），0 = 软件 */
uint8_t encoder_is_hw(uint8_t m);

#endif
