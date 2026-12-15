/**
 * imu.c — 九轴（QMI8658A + MMC5983MA）统一入口
 * 只封装“初始化 / 读原始值”，协议层用 imu_read9() 一把拿走 9 轴
 */
#include "imu.h"
#include "i2c.h"
#include "qmi8658a.h"
#include "mmc5983ma.h"

#define QMI_REG_WHO_AM_I    0x00u
#define MMC_REG_PID         0x2Fu

static uint8_t i2c_done = 0u;
static uint8_t qmi_addr = 0u;          /* 0 = 没找到 */
static uint8_t qmi_ready = 0u;
static uint8_t mmc_ready = 0u;

static void ensure_i2c(void)
{
    if(!i2c_done)
    {
        i2c2_init();
        i2c_done = 1u;
    }
}

static uint8_t ensure_qmi(void)
{
    ensure_i2c();

    if(qmi_ready) return 0u;

    qmi_addr = qmi8658a_detect();
    if(qmi_addr == 0u) return 1u;

    if(qmi8658a_init(qmi_addr) != 0u)
    {
        qmi_addr = 0u;
        return 2u;
    }

    qmi_ready = 1u;
    return 0u;
}

static uint8_t ensure_mmc(void)
{
    ensure_i2c();

    if(mmc_ready) return 0u;
    if(mmc5983ma_init() != 0u) return 1u;

    mmc_ready = 1u;
    return 0u;
}

uint8_t imu_init(void)
{
    uint8_t st = 0u;

    ensure_i2c();

    if(ensure_qmi() != 0u) st |= IMU_ST_QMI;
    if(ensure_mmc() != 0u) st |= IMU_ST_MMC;

    return st;
}

uint8_t imu_accel(int16_t *x, int16_t *y, int16_t *z)
{
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;

    if(!x || !y || !z) return 9u;

    if(ensure_qmi() != 0u)
    {
        *x = *y = *z = 0;
        return 1u;
    }

    if(qmi8658a_read_raw(qmi_addr, &ax, &ay, &az, &gx, &gy, &gz) != 0u)
    {
        *x = *y = *z = 0;
        return 2u;
    }

    *x = ax;
    *y = ay;
    *z = az;
    return 0u;
}

uint8_t imu_gyro(int16_t *x, int16_t *y, int16_t *z)
{
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;

    if(!x || !y || !z) return 9u;

    if(ensure_qmi() != 0u)
    {
        *x = *y = *z = 0;
        return 1u;
    }

    if(qmi8658a_read_raw(qmi_addr, &ax, &ay, &az, &gx, &gy, &gz) != 0u)
    {
        *x = *y = *z = 0;
        return 2u;
    }

    *x = gx;
    *y = gy;
    *z = gz;
    return 0u;
}

uint8_t imu_mag(uint32_t *x, uint32_t *y, uint32_t *z)
{
    if(!x || !y || !z) return 9u;

    if(ensure_mmc() != 0u)
    {
        *x = *y = *z = 0u;
        return 1u;
    }

    if(mmc5983ma_read_raw(x, y, z) != 0u)
    {
        /* 偶发超时（刚触发测量 / SET 恢复期内）：重试一次 */
        if(mmc5983ma_read_raw(x, y, z) != 0u)
        {
            *x = *y = *z = 0u;
            return 2u;
        }
    }

    return 0u;
}

uint8_t imu_read9(int16_t a[3], int16_t g[3], uint32_t m[3])
{
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;
    uint8_t st = 0u;

    if(ensure_qmi() != 0u)
    {
        st |= IMU_ST_QMI;
    }
    else if(qmi8658a_read_raw(qmi_addr, &ax, &ay, &az, &gx, &gy, &gz) != 0u)
    {
        st |= IMU_ST_QMI;
    }

    if(ensure_mmc() != 0u)
    {
        st |= IMU_ST_MMC;
        m[0] = m[1] = m[2] = 0u;
    }
    else if((mmc5983ma_read_raw(&m[0], &m[1], &m[2]) != 0u) &&
            (mmc5983ma_read_raw(&m[0], &m[1], &m[2]) != 0u))
    {
        st |= IMU_ST_MMC;
        m[0] = m[1] = m[2] = 0u;
    }

    a[0] = ax; a[1] = ay; a[2] = az;
    g[0] = gx; g[1] = gy; g[2] = gz;

    return st;
}

uint8_t imu_read_ag(int16_t a[3], int16_t g[3])
{
    if(ensure_qmi() != 0u)
    {
        a[0] = a[1] = a[2] = 0;
        g[0] = g[1] = g[2] = 0;
        return IMU_ST_QMI;
    }

    if(qmi8658a_read_raw(qmi_addr, &a[0], &a[1], &a[2], &g[0], &g[1], &g[2]) != 0u)
    {
        a[0] = a[1] = a[2] = 0;
        g[0] = g[1] = g[2] = 0;
        return IMU_ST_QMI;
    }

    return 0u;
}

uint8_t imu_temp(int16_t *raw)
{
    uint8_t buf[2];

    if(!raw) return 9u;

    *raw = 0;

    if(ensure_qmi() != 0u) return 1u;

    /* 0x33 = TEMP_L，0x34 = TEMP_H，16 位有符号，1 LSB = 1/256 ℃ */
    if(i2c2_read(qmi_addr, 0x33u, buf, 2u) != I2C_OK) return 2u;

    *raw = (int16_t)(((uint16_t)buf[1] << 8) | (uint16_t)buf[0]);
    return 0u;
}

uint8_t imu_ids(uint8_t *qmi_id, uint8_t *mmc_id)
{
    uint8_t v = 0u;
    uint8_t st = 0u;

    if(qmi_id) *qmi_id = 0u;
    if(mmc_id) *mmc_id = 0u;

    ensure_i2c();

    if(qmi_id)
    {
        if(ensure_qmi() != 0u)
        {
            st |= IMU_ST_QMI;
        }
        else if(i2c2_read_reg(qmi_addr, QMI_REG_WHO_AM_I, &v) == I2C_OK)
        {
            *qmi_id = v;
        }
        else
        {
            st |= IMU_ST_QMI;
        }
    }

    if(mmc_id)
    {
        v = 0u;
        if(i2c2_read_reg(MMC5983MA_ADDR, MMC_REG_PID, &v) == I2C_OK)
        {
            *mmc_id = v;
        }
        else
        {
            st |= IMU_ST_MMC;
        }
    }

    return st;
}
