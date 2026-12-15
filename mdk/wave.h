#ifndef __WAVE_H
#define __WAVE_H

#include <stdint.h>

/* ============================================================
 * 定时器方波输出（通道可切换）
 *
 *   WAVE_CH_PA0 -> TIM2_CH1（通用定时器）
 *   WAVE_CH_PA8 -> TIM1_CH1（高级定时器，需额外打开主输出 MOE）
 *
 * 两个定时器的计数时钟都是 72MHz，所以输出频率 = 72MHz / (PSC+1) / (ARR+1)，
 * 分频总数必须是整数。能被 72 整除的频率都是精确的（例如 1MHz = 72/72），
 * 不能被整除的只能取最接近值（例如 5MHz 需要 14.4，实际得到 5.142857MHz）。
 * ============================================================ */

#define WAVE_CH_PA0     0u
#define WAVE_CH_PA8     1u

/* 初始化并启动波形输出
 *   ch           : WAVE_CH_PA0 或 WAVE_CH_PA8
 *   freq_hz      : 目标频率（Hz）
 *   duty_percent : 占空比 0~100
 * 返回实际输出频率（Hz），ch 非法时返回 0 */
uint32_t wave_out_init(uint8_t ch, uint32_t freq_hz, uint8_t duty_percent);

/* 运行时修改占空比 */
void wave_out_set_duty(uint8_t ch, uint8_t duty_percent);

/* 读取实际频率 */
uint32_t wave_out_get_freq(uint8_t ch);

/* 启动 / 停止；停止后引脚保持低电平 */
void wave_out_start(uint8_t ch);
void wave_out_stop(uint8_t ch);

/* ---------------- 更新中断计数（用于自测频率） ----------------
 * TIM1 每产生一次更新事件（即一个波形周期）累加 g_wave_update_cnt。
 * 注意：这是软件中断计数，上限约 1MHz；再高 CPU 来不及进中断，
 * 计数会明显偏小，不代表定时器出错。
 * ------------------------------------------------------------ */
extern volatile uint32_t g_wave_update_cnt;

void     wave_irq_cnt_start(void);   /* 清计数并使能 TIM1 更新中断 */
void     wave_irq_cnt_start_div(uint16_t div);  /* 带分频：中断率 = f/(div+1)，div 取 0~255 */
void     wave_irq_cnt_stop(void);    /* 关闭中断 */
uint32_t wave_irq_cnt_get(void);     /* 读当前累计值 */

/* ---------------- 外部脉冲硬件计数（TIM3_CH1 = PA6） ----------------
 * 把被测信号用杜邦线接到 PA6，TIM3 工作在外部时钟模式1，
 * 纯硬件数上升沿，不占 CPU，可以用来测几十 MHz 的引脚真实波形。
 * 计数器 16 位会溢出，内部已用更新中断累加溢出次数。
 * ------------------------------------------------------------------ */
void     wave_extcnt_init(void);     /* 配置 PA6 = TIM3_CH1 外部时钟输入 */
void     wave_extcnt_start(void);    /* 清零并启动计数 */
uint32_t wave_extcnt_read(void);     /* 读累计脉冲数（已处理溢出） */
void     wave_extcnt_stop(void);     /* 停止计数 */

/* ---------------- PA4 软件 PWM（PA4 没有定时器通道） ----------------
 * PA4 在 STM32F103 上只有 ADC/SPI1_NSS/USART2_CK 功能，没有任何
 * TIMx_CHx 复用，所以出不了硬件 PWM，只能用定时器中断软件翻转。
 * 用 TIM4 做时基，中断率 = carrier_hz * steps。
 * ------------------------------------------------------------------ */
#define SWPWM_STEPS     20u          /* 一个载波周期的台阶数，占空比分辨率 5% */

void wave_swpwm_init(uint32_t carrier_hz, uint8_t duty_percent);
void wave_swpwm_set_duty(uint8_t duty_percent);
void wave_swpwm_stop(void);

#endif
