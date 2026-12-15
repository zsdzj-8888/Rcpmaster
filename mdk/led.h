#ifndef __LED_H
#define __LED_H

#include <stdint.h>

/* ============================================================
 * PA8 -> TIM1_CH1 PWM 呼吸灯
 *
 * 板载 LED 低电平点亮，所以：
 *   亮度 100% -> CCR = 0      -> 引脚恒低 -> 最亮
 *   亮度 0%   -> CCR = ARR+1  -> 引脚恒高 -> 全灭
 *
 * TIM1 是高级定时器，除了 TIM_Cmd 还必须 TIM_CtrlPWMOutputs 打开
 * 主输出（BDTR 的 MOE 位），否则通道上完全没有波形。
 * ============================================================ */

/* 初始化 PA8 的 PWM 输出，上电默认熄灭（引脚高电平） */
void led_pwm_init(void);

/* 设置亮度，percent 取 0~100，超出自动钳位 */
void led_set_brightness(uint8_t percent);

/* 走一次完整的呼吸：暗->亮->暗，step_ms 为每 1% 的间隔（10 约等于 2s 一个来回） */
void led_breathe_once(uint16_t step_ms);

/* 开关接口：开 = 100% 亮度，关 = 0%（供协议功能码 0x02 调用） */
void    led_on(void);
void    led_off(void);
uint8_t led_is_on(void);

#endif
