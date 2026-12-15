#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

/* ============================================================
 * 四路直流电机（DRV8833 类双输入驱动：IN1/IN2 直接吃 PWM）
 *
 * 电机   引脚           定时器通道
 *  M1   PA0 / PA1      TIM2_CH1 / TIM2_CH2
 *  M2   PA2 / PA3      TIM2_CH3 / TIM2_CH4
 *  M3   PA6 / PA7      TIM3_CH1 / TIM3_CH2
 *  M4   PB0 / PB1      TIM3_CH3 / TIM3_CH4
 *
 * 动作：
 *   正转  IN1 = PWM  IN2 = 低      占空比决定转速
 *   反转  IN1 = 低   IN2 = PWM
 *   滑行  IN1 = 低   IN2 = 低
 *   刹车  IN1 = 高   IN2 = 高      （两相短接）
 *
 * 说明：
 *   1. 不做任何重映射，PA15/PB3/PB4/PB5/PB6~PB9 全部空着，留给四路编码器
 *   2. PWM: 72MHz / (ARR+1=3600) = 20kHz，CCR 0~3600
 * ============================================================ */

#define MOTOR_PWM_FREQ_HZ   20000u
#define MOTOR_SPEED_FULL    1000        /* 速度满量程 ±1000（千分之） */

/* 初始化引脚与定时器，上电四路均为滑行 */
void motor_init(void);

/* motor 取 1~4，speed 取 -1000~1000（千分之占空比）
 *   >0 正转，<0 反转，0 滑行；越界钳位，非法通道忽略 */
void motor_set(uint8_t motor, int16_t speed);

/* 读回最近一次下发的目标速度（PID 用） */
int16_t motor_get_speed(uint8_t motor);

/* 刹车：两相满占空比短接制动 */
void motor_brake(uint8_t motor);

/* 滑行：两相都不驱动 */
void motor_coast(uint8_t motor);

/* 四个电机全部滑行 */
void motor_stop_all(void);

#endif
