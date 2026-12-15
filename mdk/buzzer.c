/**
 * buzzer.c — PA4 无源蜂鸣器（低电平导通）
 * 无源蜂鸣器给直流只会"哒"一声，必须持续给方波。
 * PA4 在 F103 上没有定时器通道（TIM2 是 PA0~PA3），所以用 SysTick 中断翻转 IO。
 */
#include "stm32f10x.h"
#include "buzzer.h"

#define BUZZ_TICK_HZ    16000U          /* SysTick 中断频率，决定音调分辨率 */
#define BUZZ_MS_DIV     (BUZZ_TICK_HZ / 1000U)   /* 多少次中断算 1ms */

static volatile uint8_t  buz_on  = 0;    /* 1 = 正在响 */
static volatile uint8_t  buz_div = 2;    /* 每 buz_div 次中断翻转一次电平 */
static volatile uint32_t ms_tick = 0;    /* 毫秒计数 */

static uint8_t div_cnt = 0;
static uint8_t ms_cnt  = 0;

/* SysTick 中断：既产生方波，也做毫秒计数（不阻塞主循环） */
void SysTick_Handler(void)
{
    if(buz_on)
    {
        if(++div_cnt >= buz_div)
        {
            div_cnt = 0;
            if(GPIO_ReadOutputDataBit(buzzer_gpio, buzzer_pin) == Bit_SET)
            {
                GPIO_ResetBits(buzzer_gpio, buzzer_pin);   /* 低电平导通 */
            }
            else
            {
                GPIO_SetBits(buzzer_gpio, buzzer_pin);
            }
        }
    }

    if(++ms_cnt >= BUZZ_MS_DIV)
    {
        ms_cnt = 0;
        ms_tick++;
    }
}

void buzzer_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = buzzer_pin;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(buzzer_gpio, &gpio);

    GPIO_SetBits(buzzer_gpio, buzzer_pin);   /* 上电先拉高 = 静音 */

    /* SysTick 配成 16kHz 中断，给方波分频 + 毫秒计数 */
    SysTick->CTRL = 0;
    SysTick->LOAD = (SystemCoreClock / BUZZ_TICK_HZ) - 1U;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void buzzer_start(uint16_t hz)
{
    uint32_t d;

    if(hz == 0U) hz = BUZZER_DEFAULT_HZ;

    d = BUZZ_TICK_HZ / (2U * hz);      /* 翻转频率 = 2 倍音调 */
    if(d == 0U)   d = 1U;
    if(d > 255U)  d = 255U;

    buz_div = (uint8_t)d;
    div_cnt = 0;
    buz_on  = 1;
}

void buzzer_stop(void)
{
    buz_on = 0;
    GPIO_SetBits(buzzer_gpio, buzzer_pin);   /* 停在拉高 = 静音 */
}

uint8_t buzzer_is_on(void)
{
    return buz_on;
}

void buzzer_state(uint8_t val)
{
    if(val) buzzer_start(BUZZER_DEFAULT_HZ);
    else    buzzer_stop();
}

void buzzer_beep(uint16_t hz, uint16_t ms)
{
    buzzer_start(hz);
    delay_ms(ms);
    buzzer_stop();
}

void delay_ms(uint16_t ms)
{
    uint32_t start = ms_tick;

    while((uint32_t)(ms_tick - start) < ms);
}
