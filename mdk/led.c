#include "led.h"
#include "stm32f10x.h"

/* 72MHz / (71+1) = 1MHz 计数时钟，1MHz / (999+1) = 1kHz PWM */
#define LED_PSC   71u
#define LED_ARR   999u

extern void delay_ms(uint16_t ms);

void led_pwm_init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef       oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_TIM1, ENABLE);

    /* PA8 复用推挽，接 TIM1_CH1 */
    gpio.GPIO_Pin   = GPIO_Pin_8;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    tim.TIM_Prescaler         = LED_PSC;
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = LED_ARR;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(TIM1, &tim);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = LED_ARR + 1u;      /* 上电引脚恒高 -> 灯灭 */
    TIM_OC1Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);

    /* 高级定时器必须打开主输出，否则 CH1/CH2/CH3 一律无波形 */
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

void led_set_brightness(uint8_t percent)
{
    uint32_t ccr;

    if (percent > 100u) { percent = 100u; }

    /* 低电平点亮：亮度越大，高电平占比越小，CCR 越小 */
    ccr = (uint32_t)(100u - percent) * (LED_ARR + 1u) / 100u;
    TIM_SetCompare1(TIM1, (uint16_t)ccr);
}

static uint8_t led_on_flag = 0u;        /* 开关状态，供协议回报 */

void led_on(void)
{
    led_set_brightness(100u);
    led_on_flag = 1u;
}

void led_off(void)
{
    led_set_brightness(0u);
    led_on_flag = 0u;
}

uint8_t led_is_on(void)
{
    return led_on_flag;
}

void led_breathe_once(uint16_t step_ms)
{
    uint8_t i;

    for (i = 0u; i <= 100u; i++)       /* 暗 -> 亮 */
    {
        led_set_brightness(i);
        delay_ms(step_ms);
    }

    for (i = 100u; i > 0u; i--)        /* 亮 -> 暗 */
    {
        led_set_brightness(i);
        delay_ms(step_ms);
    }

    led_set_brightness(0u);            /* 收在全灭 */
}
