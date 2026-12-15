/**
 * qmi8658a.c — QMI8658A 六轴 IMU，只读原始数据
 * 不开 FIFO、不开中断、不开低通滤波、不做姿态解算
 * 寄存器参考：QMI8658A Datasheet (2022-06-20)
 *   0x00 WHO_AM_I = 0x05
 *   0x02 CTRL1   bit6 ADDR_AI(地址自增，多字节读必须开)，bit5 BE(大小端)
 *   0x03 CTRL2   bit6:4 aFS，bit3:0 aODR
 *   0x04 CTRL3   bit6:4 gFS，bit3:0 gODR
 *   0x06 CTRL5   低通滤波
 *   0x08 CTRL7   bit0 aEN，bit1 gEN
 *   0x33 温度，0x35~0x3A 加速度，0x3B~0x40 角速度
 */
#include "qmi8658a.h"
#include "i2c.h"

#define REG_WHO_AM_I    0x00u
#define REG_CTRL1       0x02u
#define REG_CTRL2       0x03u
#define REG_CTRL3       0x04u
#define REG_CTRL5       0x06u
#define REG_CTRL7       0x08u
#define REG_DATA_START  0x35u       /* AX_L */

#define WHO_AM_I_VALUE  0x05u

/* CTRL1：ADDR_AI=1（多字节自增），BE=0（小端，低字节在前） */
#define CTRL1_VALUE     0x40u
/* CTRL2：aFS=000(±2g)，aODR=0011(1000Hz 加速度单独工作时的档位) */
#define CTRL2_VALUE     0x03u
/* CTRL3：gFS=101(±512dps)，gODR=0100(6DOF 下约 448.4Hz) */
#define CTRL3_VALUE     0x54u
/* CTRL5：0x00 = 关闭低通滤波，保持原始数据 */
#define CTRL5_VALUE     0x00u
/* CTRL7：aEN=1 + gEN=1，不开 SyncSample */
#define CTRL7_VALUE     0x03u

static int16_t qmi_combine(uint8_t low, uint8_t high)
{
    return (int16_t)(((uint16_t)high << 8) | (uint16_t)low);
}

uint8_t qmi8658a_detect(void)
{
    uint8_t id = 0u;

    if (i2c2_read_reg(QMI8658A_ADDR_SA0_1, REG_WHO_AM_I, &id) == I2C_OK)
    {
        if (id == WHO_AM_I_VALUE)
        {
            return QMI8658A_ADDR_SA0_1;
        }
    }

    id = 0u;
    if (i2c2_read_reg(QMI8658A_ADDR_SA0_0, REG_WHO_AM_I, &id) == I2C_OK)
    {
        if (id == WHO_AM_I_VALUE)
        {
            return QMI8658A_ADDR_SA0_0;
        }
    }

    return 0u;
}

uint8_t qmi8658a_init(uint8_t addr7)
{
    uint8_t id = 0u;

    if (i2c2_read_reg(addr7, REG_WHO_AM_I, &id) != I2C_OK)
    {
        return 1u;
    }
    if (id != WHO_AM_I_VALUE)
    {
        return 2u;
    }

    /* 配置顺序：CTRL1 接口 -> CTRL2 加速度 -> CTRL3 陀螺 -> CTRL5 滤波 -> CTRL7 使能 */
    if ((i2c2_write_reg(addr7, REG_CTRL1, CTRL1_VALUE) != I2C_OK) ||
        (i2c2_write_reg(addr7, REG_CTRL2, CTRL2_VALUE) != I2C_OK) ||
        (i2c2_write_reg(addr7, REG_CTRL3, CTRL3_VALUE) != I2C_OK) ||
        (i2c2_write_reg(addr7, REG_CTRL5, CTRL5_VALUE) != I2C_OK) ||
        (i2c2_write_reg(addr7, REG_CTRL7, CTRL7_VALUE) != I2C_OK))
    {
        return 3u;
    }

    /* 使能后等约 10ms，让第一帧数据有效 */
    {
        volatile uint32_t d;
        for (d = 0u; d < 100000u; d++)
        {
        }
    }

    return 0u;
}

uint8_t qmi8658a_read_raw(uint8_t addr7,
                          int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[12];

    if ((ax == NULL) || (ay == NULL) || (az == NULL) ||
        (gx == NULL) || (gy == NULL) || (gz == NULL))
    {
        return 2u;
    }

    /* 0x35~0x3A 加速度（AX_L..AZ_H），0x3B~0x40 角速度（GX_L..GZ_H），共 12 字节 */
    if (i2c2_read(addr7, REG_DATA_START, buf, 12u) != I2C_OK)
    {
        return 1u;
    }

    *ax = qmi_combine(buf[0], buf[1]);
    *ay = qmi_combine(buf[2], buf[3]);
    *az = qmi_combine(buf[4], buf[5]);

    *gx = qmi_combine(buf[6], buf[7]);
    *gy = qmi_combine(buf[8], buf[9]);
    *gz = qmi_combine(buf[10], buf[11]);

    return 0u;
}
