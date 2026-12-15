#ifndef __BUZZER_H_
#define __BUZZER_H_
#include <stdint.h>

#define buzzer_gpio GPIOA
#define buzzer_pin  GPIO_Pin_4      /* PA4，低电平导通 */

#define BUZZER_DEFAULT_HZ   4000U

/* 初始化：GPIO 推挽输出 + SysTick 16kHz 时基（必须先调用，delay_ms 才有效） */
void buzzer_init(void);

/* 无源蜂鸣器：给方波才响。hz = 音调，例如 2700 最响、4000 偏尖 */
void buzzer_start(uint16_t hz);     /* 开始持续响（非阻塞） */
void buzzer_stop(void);             /* 停止 */
uint8_t buzzer_is_on(void);         /* 1 = 正在响 */

void buzzer_state(uint8_t val);     /* 1 = 响，0 = 停（兼容旧接口） */
void buzzer_beep(uint16_t hz, uint16_t ms);   /* 响 ms 毫秒后自动停（阻塞） */

void delay_ms(uint16_t ms);         /* 基于 SysTick 的毫秒延时 */

#endif
