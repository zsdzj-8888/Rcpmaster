/**
 * mmc5983ma.c — MMC5983MA 三轴磁力计，只读原始数据
 * 不做滤波、不做 SET/RESET 差分补偿、不做量程换算
 * 寄存器参考：datasheet Rev A
 *   0x00~0x06 输出（Xout0/1, Yout0/1, Zout0/1, XYZout2）
 *   0x08      Status
 *   0x09      Control0（bit0 触发测量，bit3 SET，bit4 RESET）
 *   0x0A      Control1（bit7 软复位，bit3:2 带宽）
 *   0x2F      Product ID（0x30）
 */
#include "mmc5983ma.h"
#include "i2c.h"

#define REG_XOUT0   0x00u
#define REG_STATUS  0x08u
#define REG_CTRL0   0x09u
#define REG_CTRL1   0x0Au
#define REG_PID     0x2Fu

#define STATUS_MEAS_M_DONE  0x01u
#define CTRL0_TM_M          0x01u       /* 触发一次磁场测量 */
#define CTRL0_SET           0x08u       /* SET：给传感桥做磁化定向 */

static uint8_t mmc_write(uint8_t reg, uint8_t val)
{
    return i2c2_write_reg(MMC5983MA_ADDR, reg, val);
}

static void mmc_short_delay(void)
{
    volatile uint32_t d;
    for (d = 0; d < 20000u; d++)
    {
    }
}

/* SET 之后 AMR 桥需要恢复时间，实测约 10ms 才稳定 */
static void mmc_settle_delay(void)
{
    volatile uint32_t d;
    for (d = 0; d < 180000u; d++)
    {
    }
}

uint8_t mmc5983ma_init(void)
{
    uint8_t id = 0u;
    uint8_t ctrl1 = 0u;

    /* 1. 读 Product ID 确认器件在线 */
    if (i2c2_read_reg(MMC5983MA_ADDR, REG_PID, &id) != I2C_OK)
    {
        return 1u;
    }
    if (id != 0x30u)
    {
        return 2u;
    }

    /* 2. 确认 Control1 的软复位位为 0（上电默认就是 0，这里只读回校验） */
    if (i2c2_read_reg(MMC5983MA_ADDR, REG_CTRL1, &ctrl1) != I2C_OK)
    {
        return 3u;
    }
    if ((ctrl1 & 0x80u) != 0u)
    {
        if (mmc_write(REG_CTRL1, (uint8_t)(ctrl1 & 0x7Fu)) != I2C_OK)
        {
            return 3u;
        }
        mmc_short_delay();
    }

    /* 3. 做一次 SET，让 AMR 桥进入已知磁化状态（之后每帧直接读，不做差分） */
    if (mmc_write(REG_CTRL0, CTRL0_SET) != I2C_OK)
    {
        return 4u;
    }
    mmc_settle_delay();

    return 0u;
}

uint8_t mmc5983ma_read_raw(uint32_t *x, uint32_t *y, uint32_t *z)
{
    uint8_t  buf[7];
    uint8_t  status = 0u;
    uint32_t t;

    if ((x == NULL) || (y == NULL) || (z == NULL))
    {
        return 5u;
    }

    /* 1. 触发单次磁场测量 */
    if (mmc_write(REG_CTRL0, CTRL0_TM_M) != I2C_OK)
    {
        return 1u;
    }

    /* 2. 先等约 1ms，让 Status 的 Meas_M_Done 被新测量清掉，
          避免读到上一次残留的 1 而误判“已完成” */
    mmc_short_delay();

    /* 3. 轮询 Status 等 Meas_M_Done（带宽 00 时一次测量 8ms，给约 30ms 余量） */
    for (t = 0u; t < 300u; t++)
    {
        if (i2c2_read_reg(MMC5983MA_ADDR, REG_STATUS, &status) != I2C_OK)
        {
            return 2u;
        }
        if ((status & STATUS_MEAS_M_DONE) != 0u)
        {
            break;
        }
    }
    if (t >= 300u)
    {
        return 3u;
    }

    /* 4. 一次性读 7 字节：0x00~0x06 */
    if (i2c2_read(MMC5983MA_ADDR, REG_XOUT0, buf, 7u) != I2C_OK)
    {
        return 4u;
    }

    /* 5. 拼 18 位原始值（0~262143），XYZout2 = [5:4]Z[1:0] [3:2]Y[1:0] [1:0]X[1:0] */
    *x = ((uint32_t)buf[0] << 10) | ((uint32_t)buf[1] << 2) | ((uint32_t)buf[6] & 0x03u);
    *y = ((uint32_t)buf[2] << 10) | ((uint32_t)buf[3] << 2) | (((uint32_t)buf[6] >> 2) & 0x03u);
    *z = ((uint32_t)buf[4] << 10) | ((uint32_t)buf[5] << 2) | (((uint32_t)buf[6] >> 4) & 0x03u);

    return 0u;
}
