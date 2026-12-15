/**
 * encoder.c — 四路编码器：E3 用 TIM4 硬件编码器接口，E1/E2/E4 用 EXTI 软件 4 倍频
 *
 * 引脚（板子 O 脚）：
 *   E1  A = PA15  B = PB3
 *   E2  A = PB4   B = PB5
 *   E3  A = PB6   B = PB7   （TIM4_CH1/CH2 硬件）
 *   E4  A = PB8   B = PB9
 *
 * 软件解码用标准正交状态表：index = (prevAB << 2) | nowAB，非法跳变（丢步）加 0
 */
#include "encoder.h"

/* 正序 00->01->11->10->00 每步 +1，反序 -1 */
static const int8_t quad_tab[16] =
{
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0
};

static volatile int32_t enc_cnt[4] = {0, 0, 0, 0};   /* 累计计数 */
static int32_t enc_last[4] = {0, 0, 0, 0};           /* 上次取增量时的值 */
static uint8_t enc_state[4] = {0, 0, 0, 0};          /* 软件解码的 AB 状态 */
static int16_t enc3_hw = 0;                          /* E3 上一次读到的 TIM4 计数 */

static uint8_t enc_read_ab(uint8_t m)
{
    uint8_t a = 0u;
    uint8_t b = 0u;

    switch(m)
    {
        case 1u:
            a = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15);
            b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
            break;
        case 2u:
            a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);
            b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_5);
            break;
        case 4u:
            a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_8);
            b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9);
            break;
        default:
            break;
    }

    return (uint8_t)(((a & 1u) << 1) | (b & 1u));
}

/* 任一边沿后调用：读两相实际电平，和上次比较，查表加减 */
static void enc_poll(uint8_t m)
{
    uint8_t now;
    uint8_t prev;
    uint8_t idx;

    if((m < 1u) || (m > 4u) || (m == 3u)) return;

    now  = enc_read_ab(m);
    prev = enc_state[m - 1u];

    if(now == prev) return;                 /* 只是抖动或另一相没变 */

    idx = (uint8_t)(((prev & 0x03u) << 2) | (now & 0x03u));
    enc_cnt[m - 1u] += quad_tab[idx & 0x0Fu];
    enc_state[m - 1u] = now;
}

/* E3：把 TIM4 的 16 位计数搬到 32 位里（处理回绕） */
static void enc3_sync(void)
{
    int16_t now = (int16_t)TIM_GetCounter(TIM4);
    int32_t d = (int32_t)((int16_t)(now - enc3_hw));

    enc_cnt[2] += d;
    enc3_hw = now;
}

void encoder_init(void)
{
    GPIO_InitTypeDef        gpio;
    EXTI_InitTypeDef        exti;
    NVIC_InitTypeDef        nvic;
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef       ic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    /* PA15 / PB3 / PB4 是 JTAG 脚，必须关 JTAG（SWD 保留，还能下载调试） */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /* 八路编码器输入：上拉输入（编码器多为开漏/推挽输出，上拉更稳） */
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = GPIO_Pin_15;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 |
                      GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_Init(GPIOB, &gpio);

    /* ---------- E3：TIM4 硬件编码器接口（CH1=PB6 / CH2=PB7） ---------- */
    tb.TIM_Prescaler         = 0u;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 0xFFFFu;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(TIM4, &tb);

    /* TI12 模式：A/B 两相都参与，等于 4 倍频 */
    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12,
                              TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    /* 输入滤波 = 6（约 1.3us），能压掉编码器线抖动又不影响正常脉冲 */
    TIM_ICStructInit(&ic);
    ic.TIM_Channel = TIM_Channel_1;
    ic.TIM_ICPolarity = TIM_ICPolarity_Rising;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter = 6u;
    TIM_ICInit(TIM4, &ic);
    ic.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(TIM4, &ic);

    TIM_SetCounter(TIM4, 0u);
    TIM_Cmd(TIM4, ENABLE);

    /* ---------- E1/E2/E4：EXTI 双边沿中断软件解码 ---------- */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource15);   /* E1 A */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource3);    /* E1 B */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource4);    /* E2 A */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource5);    /* E2 B */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource8);    /* E4 A */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource9);    /* E4 B */

    EXTI_StructInit(&exti);
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;

    exti.EXTI_Line = EXTI_Line3;  EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line4;  EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line5;  EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line8;  EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line9;  EXTI_Init(&exti);
    exti.EXTI_Line = EXTI_Line15; EXTI_Init(&exti);

    nvic.NVIC_IRQChannelPreemptionPriority = 1u;
    nvic.NVIC_IRQChannelSubPriority        = 1u;
    nvic.NVIC_IRQChannelCmd                = ENABLE;

    nvic.NVIC_IRQChannel = EXTI3_IRQn;      NVIC_Init(&nvic);
    nvic.NVIC_IRQChannel = EXTI4_IRQn;      NVIC_Init(&nvic);
    nvic.NVIC_IRQChannel = EXTI9_5_IRQn;    NVIC_Init(&nvic);
    nvic.NVIC_IRQChannel = EXTI15_10_IRQn;  NVIC_Init(&nvic);

    /* 记录初始相位，避免上电第一拍算错 */
    enc_state[0] = enc_read_ab(1u);
    enc_state[1] = enc_read_ab(2u);
    enc_state[3] = enc_read_ab(4u);
}

int32_t encoder_get(uint8_t m)
{
    int32_t v;

    if((m < 1u) || (m > 4u)) return 0;

    if(m == 3u)
    {
        __disable_irq();
        enc3_sync();
        __enable_irq();
    }

    v = enc_cnt[m - 1u];

#if (ENC_REVERSE_MASK != 0u)
    if(ENC_REVERSE_MASK & (1u << (m - 1u)))
    {
        v = -v;
    }
#endif

    return v;
}

int32_t encoder_take_delta(uint8_t m)
{
    int32_t now;
    int32_t d;

    if((m < 1u) || (m > 4u)) return 0;

    now = encoder_get(m);
    d = now - enc_last[m - 1u];
    enc_last[m - 1u] = now;

    return d;
}

void encoder_reset(uint8_t m)
{
    uint8_t k;

    if(m == 0u)
    {
        for(k = 0u; k < 4u; k++)
        {
            enc_cnt[k]  = 0;
            enc_last[k] = 0;
        }
        TIM_SetCounter(TIM4, 0u);
        enc3_hw = 0;
        return;
    }

    if(m > 4u) return;

    enc_cnt[m - 1u]  = 0;
    enc_last[m - 1u] = 0;

    if(m == 3u)
    {
        TIM_SetCounter(TIM4, 0u);
        enc3_hw = 0;
    }
}

uint8_t encoder_is_hw(uint8_t m)
{
    return (m == 3u) ? 1u : 0u;
}

/* ================= EXTI 中断 ================= */

void EXTI3_IRQHandler(void)          /* E1 B  PB3 */
{
    if(EXTI_GetITStatus(EXTI_Line3) != RESET)
    {
        enc_poll(1u);
        EXTI_ClearITPendingBit(EXTI_Line3);
    }
}

void EXTI4_IRQHandler(void)          /* E2 A  PB4 */
{
    if(EXTI_GetITStatus(EXTI_Line4) != RESET)
    {
        enc_poll(2u);
        EXTI_ClearITPendingBit(EXTI_Line4);
    }
}

void EXTI9_5_IRQHandler(void)        /* E2 B PB5 / E4 A PB8 / E4 B PB9 */
{
    if(EXTI_GetITStatus(EXTI_Line5) != RESET)
    {
        enc_poll(2u);
        EXTI_ClearITPendingBit(EXTI_Line5);
    }
    if(EXTI_GetITStatus(EXTI_Line8) != RESET)
    {
        enc_poll(4u);
        EXTI_ClearITPendingBit(EXTI_Line8);
    }
    if(EXTI_GetITStatus(EXTI_Line9) != RESET)
    {
        enc_poll(4u);
        EXTI_ClearITPendingBit(EXTI_Line9);
    }
}

void EXTI15_10_IRQHandler(void)      /* E1 A  PA15 */
{
    if(EXTI_GetITStatus(EXTI_Line15) != RESET)
    {
        enc_poll(1u);
        EXTI_ClearITPendingBit(EXTI_Line15);
    }
}
