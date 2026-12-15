/**
 * i2c.c — STM32F103C8T6 硬件 I2C2（PB10/PB11）阻塞轮询驱动
 * 特点：不开任何中断、无 DMA，读写都带超时；总线异常会自动发 9 个时钟解锁
 */
#include "i2c.h"

#define I2Cx            I2C2
#define I2C_GPIO        GPIOB
#define I2C_SCL_PIN     GPIO_Pin_10
#define I2C_SDA_PIN     GPIO_Pin_11
#define I2C_GPIO_CLK    RCC_APB2Periph_GPIOB
#define I2C_CLK         RCC_APB1Periph_I2C2
#define I2C_TIMEOUT     20000u

static void i2c_dly(void)
{
    volatile uint32_t d;
    for (d = 0; d < 20u; d++)
    {
    }
}

/* GPIO 复用开漏 + I2C 外设初始化（init 与总线恢复后都调用它） */
static void i2c_hw_config_at(uint32_t hz)
{
    GPIO_InitTypeDef gpio;
    I2C_InitTypeDef  i2c;

    gpio.GPIO_Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_GPIO, &gpio);

    I2C_DeInit(I2Cx);
    i2c.I2C_Mode                = I2C_Mode_I2C;
    i2c.I2C_DutyCycle           = I2C_DutyCycle_2;      /* 400kHz 快速模式 Tlow/Thigh = 2 */
    i2c.I2C_OwnAddress1         = 0x00u;
    i2c.I2C_Ack                 = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress  = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed          = hz;
    I2C_Init(I2Cx, &i2c);
    I2C_Cmd(I2Cx, ENABLE);
}

static void i2c_hw_config(void)
{
    i2c_hw_config_at(I2C2_SPEED_HZ);
}

/* 总线卡住时：把 SCL 打成 GPIO 手动敲 9 个时钟，再从机发 STOP */
static void i2c_bus_recover(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t i;

    I2C_Cmd(I2Cx, DISABLE);
    I2C_DeInit(I2Cx);

    gpio.GPIO_Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_GPIO, &gpio);

    GPIO_SetBits(I2C_GPIO, I2C_SDA_PIN);
    for (i = 0; i < 9; i++)
    {
        GPIO_ResetBits(I2C_GPIO, I2C_SCL_PIN);
        i2c_dly();
        GPIO_SetBits(I2C_GPIO, I2C_SCL_PIN);
        i2c_dly();
    }
    /* 人工 STOP：SCL 高电平期间 SDA 由低到高 */
    GPIO_ResetBits(I2C_GPIO, I2C_SDA_PIN);
    i2c_dly();
    GPIO_SetBits(I2C_GPIO, I2C_SCL_PIN);
    i2c_dly();
    GPIO_SetBits(I2C_GPIO, I2C_SDA_PIN);
    i2c_dly();

    i2c_hw_config();
}

static uint8_t i2c_wait_event(uint32_t event)
{
    uint32_t t = I2C_TIMEOUT;

    while (I2C_CheckEvent(I2Cx, event) == RESET)
    {
        if (I2C_GetFlagStatus(I2Cx, I2C_FLAG_AF) != RESET)   /* 从机 NACK */
        {
            I2C_ClearFlag(I2Cx, I2C_FLAG_AF);
            I2C_GenerateSTOP(I2Cx, ENABLE);
            return I2C_ERR_NACK;
        }
        if (--t == 0u)
        {
            i2c_bus_recover();
            return I2C_ERR_TIMEOUT;
        }
    }
    return I2C_OK;
}

static uint8_t i2c_wait_rxne(void)
{
    uint32_t t = I2C_TIMEOUT;

    while (I2C_GetFlagStatus(I2Cx, I2C_FLAG_RXNE) == RESET)
    {
        if (--t == 0u)
        {
            i2c_bus_recover();
            return I2C_ERR_TIMEOUT;
        }
    }
    return I2C_OK;
}

void i2c2_init(void)
{
    RCC_APB2PeriphClockCmd(I2C_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(I2C_CLK, ENABLE);
    i2c_hw_config();
}

uint8_t i2c2_write(uint8_t dev7, uint8_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t err;
    uint8_t i;

    I2C_GenerateSTART(I2Cx, ENABLE);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) != I2C_OK)
    {
        return err;
    }

    I2C_Send7bitAddress(I2Cx, (uint16_t)(dev7 << 1), I2C_Direction_Transmitter);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) != I2C_OK)
    {
        return err;
    }

    I2C_SendData(I2Cx, reg);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTING)) != I2C_OK)
    {
        return err;
    }

    for (i = 0; i < len; i++)
    {
        I2C_SendData(I2Cx, buf[i]);
        if ((err = i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTING)) != I2C_OK)
        {
            return err;
        }
    }

    /* 最后一个字节真正移位完成，再发 STOP */
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) != I2C_OK)
    {
        return err;
    }
    I2C_GenerateSTOP(I2Cx, ENABLE);
    return I2C_OK;
}

uint8_t i2c2_read(uint8_t dev7, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t err;

    if ((buf == NULL) || (len == 0u))
    {
        return I2C_OK;
    }

    /* 第一段：写寄存器地址 */
    I2C_GenerateSTART(I2Cx, ENABLE);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) != I2C_OK)
    {
        return err;
    }

    I2C_Send7bitAddress(I2Cx, (uint16_t)(dev7 << 1), I2C_Direction_Transmitter);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) != I2C_OK)
    {
        return err;
    }

    I2C_SendData(I2Cx, reg);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTING)) != I2C_OK)
    {
        return err;
    }

    /* 第二段：重复起始 + 读方向 */
    I2C_GenerateSTART(I2Cx, ENABLE);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) != I2C_OK)
    {
        return err;
    }

    I2C_Send7bitAddress(I2Cx, (uint16_t)(dev7 << 1), I2C_Direction_Receiver);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)) != I2C_OK)
    {
        return err;
    }

    while (len > 0u)
    {
        if (len == 1u)                    /* 最后一个字节：先关 ACK 再给 STOP */
        {
            I2C_AcknowledgeConfig(I2Cx, DISABLE);
            I2C_GenerateSTOP(I2Cx, ENABLE);
        }
        if ((err = i2c_wait_rxne()) != I2C_OK)
        {
            I2C_AcknowledgeConfig(I2Cx, ENABLE);
            return err;
        }
        *buf = (uint8_t)I2C_ReceiveData(I2Cx);
        buf++;
        len--;
    }

    I2C_AcknowledgeConfig(I2Cx, ENABLE);  /* 恢复 ACK，供下一次读使用 */
    return I2C_OK;
}

uint8_t i2c2_write_reg(uint8_t dev7, uint8_t reg, uint8_t val)
{
    return i2c2_write(dev7, reg, &val, 1);
}

uint8_t i2c2_read_reg(uint8_t dev7, uint8_t reg, uint8_t *val)
{
    return i2c2_read(dev7, reg, val, 1);
}

uint8_t i2c2_probe(uint8_t dev7)
{
    uint8_t err;

    I2C_GenerateSTART(I2Cx, ENABLE);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) != I2C_OK)
    {
        return err;
    }

    I2C_Send7bitAddress(I2Cx, (uint16_t)(dev7 << 1), I2C_Direction_Transmitter);
    if ((err = i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) != I2C_OK)
    {
        return err;
    }

    I2C_GenerateSTOP(I2Cx, ENABLE);
    return I2C_OK;
}

void i2c2_set_speed(uint32_t hz)
{
    i2c_hw_config_at(hz);
}

/* 只发地址不写数据，能收到 ACK 就算该地址有器件 */
static uint8_t i2c_addr_ack(uint8_t dev7)
{
    uint32_t t;

    I2C_GenerateSTART(I2Cx, ENABLE);
    t = I2C_TIMEOUT;
    while (I2C_CheckEvent(I2Cx, I2C_EVENT_MASTER_MODE_SELECT) == RESET)
    {
        if (--t == 0u)
        {
            i2c_bus_recover();
            return 0u;
        }
    }

    I2C_Send7bitAddress(I2Cx, (uint16_t)(dev7 << 1), I2C_Direction_Transmitter);

    t = I2C_TIMEOUT;
    while (t > 0u)
    {
        if (I2C_GetFlagStatus(I2Cx, I2C_FLAG_AF) != RESET)   /* 无应答 */
        {
            I2C_ClearFlag(I2Cx, I2C_FLAG_AF);
            I2C_GenerateSTOP(I2Cx, ENABLE);
            return 0u;
        }
        if (I2C_CheckEvent(I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED) != RESET)
        {
            I2C_GenerateSTOP(I2Cx, ENABLE);
            return 1u;
        }
        t--;
    }

    i2c_bus_recover();
    return 0u;
}

uint8_t i2c2_scan(uint8_t *found, uint8_t max)
{
    uint8_t addr;
    uint8_t n = 0u;

    for (addr = 0x08u; addr <= 0x77u; addr++)
    {
        if (i2c_addr_ack(addr) != 0u)
        {
            if ((found != NULL) && (n < max))
            {
                found[n] = addr;
            }
            n++;
        }
    }
    return n;
}

void i2c2_line_levels(uint8_t *scl, uint8_t *sda)
{
    GPIO_InitTypeDef gpio;
    volatile uint32_t d;
    uint8_t s = 0u;
    uint8_t sda_lv = 0u;

    gpio.GPIO_Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;          /* 内部上拉，读真实线电平 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_GPIO, &gpio);

    for (d = 0u; d < 2000u; d++)
    {
    }

    s      = (GPIO_ReadInputDataBit(I2C_GPIO, I2C_SCL_PIN) != Bit_RESET) ? 1u : 0u;
    sda_lv = (GPIO_ReadInputDataBit(I2C_GPIO, I2C_SDA_PIN) != Bit_RESET) ? 1u : 0u;

    i2c_hw_config();                          /* 恢复复用开漏 */

    if (scl != NULL)
    {
        *scl = s;
    }
    if (sda != NULL)
    {
        *sda = sda_lv;
    }
}

void i2c2_get_regs(uint16_t *cr1, uint16_t *sr1, uint16_t *sr2)
{
    if (cr1 != NULL)
    {
        *cr1 = I2Cx->CR1;
    }
    if (sr1 != NULL)
    {
        *sr1 = I2Cx->SR1;
    }
    if (sr2 != NULL)
    {
        *sr2 = I2Cx->SR2;
    }
}
