#include "motor.h"
#include "stm32f10x.h"

/* 72MHz / (3599+1) = 20kHz */
#define MOTOR_ARR       3599u
/* 100% 占空比对应的 CCR：ARR+1，此时 CCR > ARR，PWM1 模式输出恒高 */
#define MOTOR_CCR_100   3600u

static uint8_t  motor_ready = 0u;
static int16_t  motor_spd[4] = {0, 0, 0, 0};

/*---------------- A 相（每组的第一路，正转用）----------------*/
static void motor_write_a(uint8_t m, uint16_t ccr)
{
    switch (m)
    {
        case 1u: TIM_SetCompare1(TIM2, ccr); break;   /* PA0 */
        case 2u: TIM_SetCompare3(TIM2, ccr); break;   /* PA2 */
        case 3u: TIM_SetCompare1(TIM3, ccr); break;   /* PA6 */
        case 4u: TIM_SetCompare3(TIM3, ccr); break;   /* PB0 */
        default: break;
    }
}

/*---------------- B 相（每组的第二路，反转用）----------------*/
static void motor_write_b(uint8_t m, uint16_t ccr)
{
    switch (m)
    {
        case 1u: TIM_SetCompare2(TIM2, ccr); break;   /* PA1 */
        case 2u: TIM_SetCompare4(TIM2, ccr); break;   /* PA3 */
        case 3u: TIM_SetCompare2(TIM3, ccr); break;   /* PA7 */
        case 4u: TIM_SetCompare4(TIM3, ccr); break;   /* PB1 */
        default: break;
    }
}

/* 速度 -> CCR：|speed| 0~1000 映射到 0~3600 */
static uint16_t motor_speed_to_ccr(int16_t speed)
{
    uint32_t s = (uint32_t)((speed >= 0) ? speed : -speed);

    return (uint16_t)((s * MOTOR_CCR_100) / (uint32_t)MOTOR_SPEED_FULL);
}

static void motor_timebase(TIM_TypeDef *tim)
{
    TIM_TimeBaseInitTypeDef t;

    t.TIM_Prescaler         = 0u;
    t.TIM_CounterMode       = TIM_CounterMode_Up;
    t.TIM_Period            = MOTOR_ARR;
    t.TIM_ClockDivision     = TIM_CKD_DIV1;
    t.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(tim, &t);
}

static void motor_oc_config(TIM_TypeDef *tim)
{
    TIM_OCInitTypeDef oc;

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = 0u;

    TIM_OC1Init(tim, &oc);
    TIM_OC2Init(tim, &oc);
    TIM_OC3Init(tim, &oc);
    TIM_OC4Init(tim, &oc);

    /* CCR 不启用预装载：写 CCR 立即生效，不依赖更新事件搬运 */
    TIM_OC1PreloadConfig(tim, TIM_OCPreload_Disable);
    TIM_OC2PreloadConfig(tim, TIM_OCPreload_Disable);
    TIM_OC3PreloadConfig(tim, TIM_OCPreload_Disable);
    TIM_OC4PreloadConfig(tim, TIM_OCPreload_Disable);
    TIM_ARRPreloadConfig(tim, DISABLE);
}

void motor_init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);

    /* 八路 PWM 脚全部复用推挽：PA0 PA1 PA2 PA3 PA6 PA7 / PB0 PB1
       注意：不做任何重映射，PA15/PB3/PB4/PB5/PB6~PB9 一律不动（留给编码器） */
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 |
                      GPIO_Pin_3 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &gpio);

    motor_timebase(TIM2);
    motor_timebase(TIM3);

    motor_oc_config(TIM2);           /* CH1~CH4 */
    motor_oc_config(TIM3);           /* CH1~CH4 */

    TIM_Cmd(TIM2, ENABLE);
    TIM_Cmd(TIM3, ENABLE);

    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    TIM_GenerateEvent(TIM3, TIM_EventSource_Update);

    motor_ready = 1u;

    motor_stop_all();
}

void motor_set(uint8_t motor, int16_t speed)
{
    uint16_t ccr;

    if (motor_ready == 0u)          { return; }
    if (motor < 1u || motor > 4u)   { return; }

    if (speed > MOTOR_SPEED_FULL)   { speed = MOTOR_SPEED_FULL;  }
    if (speed < -MOTOR_SPEED_FULL)  { speed = -MOTOR_SPEED_FULL; }

    motor_spd[motor - 1u] = speed;

    if (speed == 0)
    {
        motor_write_a(motor, 0u);          /* 两相都低 = 滑行 */
        motor_write_b(motor, 0u);
        return;
    }

    ccr = motor_speed_to_ccr(speed);

    if (speed > 0)
    {
        motor_write_b(motor, 0u);          /* 先归零另一相，避免换向瞬间双高刹车 */
        motor_write_a(motor, ccr);
    }
    else
    {
        motor_write_a(motor, 0u);
        motor_write_b(motor, ccr);
    }
}

int16_t motor_get_speed(uint8_t motor)
{
    if (motor < 1u || motor > 4u) return 0;

    return motor_spd[motor - 1u];
}

void motor_brake(uint8_t motor)
{
    if (motor_ready == 0u)          { return; }
    if (motor < 1u || motor > 4u)   { return; }

    /* 两相都满占空比 = 双高，绕组短接制动 */
    motor_write_a(motor, MOTOR_CCR_100);
    motor_write_b(motor, MOTOR_CCR_100);
    motor_spd[motor - 1u] = 0;
}

void motor_coast(uint8_t motor)
{
    if (motor_ready == 0u)          { return; }
    if (motor < 1u || motor > 4u)   { return; }

    motor_write_a(motor, 0u);
    motor_write_b(motor, 0u);
    motor_spd[motor - 1u] = 0;
}

void motor_stop_all(void)
{
    uint8_t m;

    for (m = 1u; m <= 4u; m++)
    {
        motor_coast(m);
    }
}
