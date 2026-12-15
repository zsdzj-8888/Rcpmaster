#include "wave.h"
#include "stm32f10x.h"

/* TIM1 挂 APB2(72MHz)，TIM2 挂 APB1(36MHz，但定时器时钟由硬件×2 得 72MHz)，
 * 两个定时器的计数时钟都是 72MHz */
#define WAVE_TIM_CLK   72000000u

static uint32_t s_arr[2]  = { 1u, 1u };        /* [0]=PA0  [1]=PA8 */
static uint32_t s_freq[2] = { 0u, 0u };

/* 在 PSC 0~255 范围内搜索误差最小的 PSC / ARR 组合 */
static void wave_pick_divider(uint32_t freq_hz, uint32_t *out_psc, uint32_t *out_arr)
{
    uint32_t psc;
    uint32_t k;
    uint32_t q, n, arr, div;
    uint32_t f, err;
    uint32_t best_err = 0xFFFFFFFFu;
    uint32_t best_psc = 0u;
    uint32_t best_arr = 1u;
    unsigned long long den;

    for (psc = 0u; psc <= 255u; psc++)
    {
        den = (unsigned long long)freq_hz * (unsigned long long)(psc + 1u);
        if (den == 0ull)
        {
            continue;
        }

        q = (uint32_t)((unsigned long long)WAVE_TIM_CLK / den);

        /* 理想分频总数 N 在 q 附近，向下取整和向上进位各试一次 */
        for (k = 0u; k < 2u; k++)
        {
            n = q + k;
            if (n < 2u)
            {
                continue;
            }
            if (n > 65536u)
            {
                continue;
            }

            arr = n / (psc + 1u);
            if (arr < 1u)
            {
                continue;
            }
            arr -= 1u;
            if (arr > 65535u)
            {
                continue;
            }

            div = (psc + 1u) * (arr + 1u);
            if (div == 0u)
            {
                continue;
            }

            f   = WAVE_TIM_CLK / div;
            err = (f > freq_hz) ? (f - freq_hz) : (freq_hz - f);

            if (err < best_err)
            {
                best_err = err;
                best_psc = psc;
                best_arr = arr;
            }
        }
    }

    *out_psc = best_psc;
    *out_arr = best_arr;
}

uint32_t wave_out_init(uint8_t ch, uint32_t freq_hz, uint8_t duty_percent)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef       oc;
    uint32_t psc = 0u;
    uint32_t arr = 1u;
    uint32_t ccr;

    if (ch > WAVE_CH_PA8)
    {
        return 0u;
    }
    if (freq_hz == 0u)
    {
        freq_hz = 1000u;
    }
    if (duty_percent > 100u)
    {
        duty_percent = 100u;
    }

    wave_pick_divider(freq_hz, &psc, &arr);

    s_arr[ch]  = arr;
    s_freq[ch] = WAVE_TIM_CLK / ((psc + 1u) * (arr + 1u));

    ccr = ((arr + 1u) * (uint32_t)duty_percent) / 100u;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    if (ch == WAVE_CH_PA0)
    {
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

        gpio.GPIO_Pin = GPIO_Pin_0;
        GPIO_Init(GPIOA, &gpio);

        tim.TIM_Prescaler         = (uint16_t)psc;
        tim.TIM_CounterMode       = TIM_CounterMode_Up;
        tim.TIM_Period            = (uint16_t)arr;
        tim.TIM_ClockDivision     = TIM_CKD_DIV1;
        tim.TIM_RepetitionCounter = 0u;
        TIM_TimeBaseInit(TIM2, &tim);

        TIM_OCStructInit(&oc);
        oc.TIM_OCMode      = TIM_OCMode_PWM1;
        oc.TIM_OutputState = TIM_OutputState_Enable;
        oc.TIM_OCPolarity  = TIM_OCPolarity_High;
        oc.TIM_Pulse       = (uint16_t)ccr;
        TIM_OC1Init(TIM2, &oc);

        TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Disable);
        TIM_ARRPreloadConfig(TIM2, DISABLE);

        TIM_Cmd(TIM2, ENABLE);
        TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    }
    else
    {
        RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

        gpio.GPIO_Pin = GPIO_Pin_8;
        GPIO_Init(GPIOA, &gpio);

        tim.TIM_Prescaler         = (uint16_t)psc;
        tim.TIM_CounterMode       = TIM_CounterMode_Up;
        tim.TIM_Period            = (uint16_t)arr;
        tim.TIM_ClockDivision     = TIM_CKD_DIV1;
        tim.TIM_RepetitionCounter = 0u;
        TIM_TimeBaseInit(TIM1, &tim);

        TIM_OCStructInit(&oc);
        oc.TIM_OCMode      = TIM_OCMode_PWM1;
        oc.TIM_OutputState = TIM_OutputState_Enable;
        oc.TIM_OCPolarity  = TIM_OCPolarity_High;
        oc.TIM_Pulse       = (uint16_t)ccr;
        TIM_OC1Init(TIM1, &oc);

        TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Disable);
        TIM_ARRPreloadConfig(TIM1, DISABLE);

        TIM_Cmd(TIM1, ENABLE);
        /* 高级定时器必须打开主输出 MOE，否则通道上没有波形 */
        TIM_CtrlPWMOutputs(TIM1, ENABLE);
        TIM_GenerateEvent(TIM1, TIM_EventSource_Update);
    }

    return s_freq[ch];
}

void wave_out_set_duty(uint8_t ch, uint8_t duty_percent)
{
    uint32_t ccr;

    if (ch > WAVE_CH_PA8)
    {
        return;
    }
    if (duty_percent > 100u)
    {
        duty_percent = 100u;
    }

    ccr = ((s_arr[ch] + 1u) * (uint32_t)duty_percent) / 100u;

    if (ch == WAVE_CH_PA0)
    {
        TIM_SetCompare1(TIM2, (uint16_t)ccr);
    }
    else
    {
        TIM_SetCompare1(TIM1, (uint16_t)ccr);
    }
}

uint32_t wave_out_get_freq(uint8_t ch)
{
    if (ch > WAVE_CH_PA8)
    {
        return 0u;
    }
    return s_freq[ch];
}

void wave_out_start(uint8_t ch)
{
    if (ch == WAVE_CH_PA0)
    {
        TIM_Cmd(TIM2, ENABLE);
    }
    else if (ch == WAVE_CH_PA8)
    {
        TIM_Cmd(TIM1, ENABLE);
        TIM_CtrlPWMOutputs(TIM1, ENABLE);
    }
}

void wave_out_stop(uint8_t ch)
{
    if (ch == WAVE_CH_PA0)
    {
        TIM_Cmd(TIM2, DISABLE);
        TIM_SetCompare1(TIM2, 0u);
    }
    else if (ch == WAVE_CH_PA8)
    {
        TIM_SetCompare1(TIM1, 0u);
        TIM_CtrlPWMOutputs(TIM1, DISABLE);
        TIM_Cmd(TIM1, DISABLE);
    }
}

/* ============================================================
 * TIM1 更新中断计数
 * 每个 PWM 周期硬件产生一次 UPDATE 事件，这里在中断里累加一次。
 * 用途：不想用逻辑分析仪时，用"每秒脉冲数"反过来验证频率对不对。
 * ============================================================ */

volatile uint32_t g_wave_update_cnt = 0u;

void wave_irq_cnt_start_div(uint16_t div)
{
    if (div > 255u)
    {
        div = 255u;
    }

    /* RCR：每 RCR+1 个 PWM 周期才产生一次更新事件，
     * 于是中断率 = f / (RCR+1)，波形本身不受影响 */
    TIM1->RCR          = (uint16_t)div;
    g_wave_update_cnt  = 0u;

    TIM1->SR = (uint16_t)~TIM_SR_UIF;          /* 清掉挂起的更新标志 */
    TIM1->DIER |= (uint16_t)TIM_DIER_UIE;      /* 使能更新中断 */

    NVIC_SetPriority(TIM1_UP_IRQn, 1u);        /* 让 SysTick(优先级0) 能抢占 */
    NVIC_EnableIRQ(TIM1_UP_IRQn);
}

void wave_irq_cnt_start(void)
{
    wave_irq_cnt_start_div(0u);
}

void wave_irq_cnt_stop(void)
{
    TIM1->DIER &= (uint16_t)~TIM_DIER_UIE;
    NVIC_DisableIRQ(TIM1_UP_IRQn);
    TIM1->SR = (uint16_t)~TIM_SR_UIF;
}

uint32_t wave_irq_cnt_get(void)
{
    return g_wave_update_cnt;
}

/* 直接操作寄存器，把中断开销压到最小（约十几个周期） */
void TIM1_UP_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_UIF) != 0u)
    {
        TIM1->SR = (uint16_t)~TIM_SR_UIF;      /* rc_w0：写0清标志 */
        g_wave_update_cnt++;
    }
}

/* ============================================================
 * PA4 软件 PWM
 * PA4 没有任何 TIMx_CHx 复用功能，只能靠 TIM4 中断驱动 GPIO 翻转。
 * TIM4 中断率 = carrier_hz * SWPWM_STEPS
 *   20kHz * 20 = 400kHz，72MHz 下每 180 个周期进一次，开销可控。
 * 占空比分辨率 = 1/20 = 5%
 * ============================================================ */

static volatile uint8_t  s_sw_duty = 0u;    /* 0 ~ SWPWM_STEPS */
static volatile uint8_t  s_sw_phase = 0u;
static volatile uint8_t  s_sw_run = 0u;

void wave_swpwm_init(uint32_t carrier_hz, uint8_t duty_percent)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    uint32_t                isr_rate;
    uint32_t                arr;

    if (carrier_hz == 0u)
    {
        carrier_hz = 20000u;
    }
    if (duty_percent > 100u)
    {
        duty_percent = 100u;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_4;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);

    isr_rate = carrier_hz * SWPWM_STEPS;         /* 400kHz @20kHz */
    arr      = (WAVE_TIM_CLK / isr_rate);
    if (arr < 2u)
    {
        arr = 2u;
    }
    arr -= 1u;

    tim.TIM_Prescaler         = 0u;
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = (uint16_t)arr;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(TIM4, &tim);

    TIM4->SR = (uint16_t)~TIM_SR_UIF;
    TIM4->DIER |= (uint16_t)TIM_DIER_UIE;

    NVIC_SetPriority(TIM4_IRQn, 1u);
    NVIC_EnableIRQ(TIM4_IRQn);

    s_sw_duty  = (uint8_t)((uint32_t)duty_percent * SWPWM_STEPS / 100u);
    s_sw_phase = 0u;
    s_sw_run   = 1u;

    TIM_Cmd(TIM4, ENABLE);
}

void wave_swpwm_set_duty(uint8_t duty_percent)
{
    if (duty_percent > 100u)
    {
        duty_percent = 100u;
    }
    s_sw_duty = (uint8_t)((uint32_t)duty_percent * SWPWM_STEPS / 100u);
}

void wave_swpwm_stop(void)
{
    s_sw_run = 0u;
    TIM_Cmd(TIM4, DISABLE);
    TIM4->DIER &= (uint16_t)~TIM_DIER_UIE;
    NVIC_DisableIRQ(TIM4_IRQn);
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);
}

/* 400kHz 中断，只做"计数 → 比占空比 → 写 BSRR/BRR" */
void TIM4_IRQHandler(void)
{
    uint8_t phase;

    if ((TIM4->SR & TIM_SR_UIF) == 0u)
    {
        return;
    }
    TIM4->SR = (uint16_t)~TIM_SR_UIF;

    if (s_sw_run == 0u)
    {
        return;
    }

    phase = s_sw_phase;
    s_sw_phase = (uint8_t)((phase + 1u >= SWPWM_STEPS) ? 0u : (phase + 1u));

    if (phase < s_sw_duty)
    {
        GPIOA->BSRR = (uint32_t)GPIO_BSRR_BS4;   /* PA4 = 1 */
    }
    else
    {
        GPIOA->BRR  = (uint16_t)GPIO_Pin_4;      /* PA4 = 0 */
    }
}
