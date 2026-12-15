#ifndef __IMU_H_
#define __IMU_H_

#include "stm32f10x.h"
#include <stdint.h>

/* 九轴 = QMI8658A（加速度 + 陀螺，I2C2 PB10/PB11）+ MMC5983MA（磁力计，0x30）
 * 只出原始码值，不做姿态解算、不做单位换算 */

/* 状态位（可以按位或）：bit0 = QMI8658A 有问题，bit1 = MMC5983MA 有问题 */
#define IMU_ST_QMI      0x01u
#define IMU_ST_MMC      0x02u

/* 初始化：内部会先 i2c2_init()，然后探测并配置两颗芯片
 * 返回 0 = 九轴都正常；按位看 IMU_ST_xxx */
uint8_t imu_init(void);

/* 单读：返回 0 = 成功，非 0 = 失败（同时把输出清零） */
uint8_t imu_accel(int16_t *x, int16_t *y, int16_t *z);        /* ±2g，16384 LSB/g */
uint8_t imu_gyro(int16_t *x, int16_t *y, int16_t *z);         /* ±512dps，64 LSB/dps */
uint8_t imu_mag(uint32_t *x, uint32_t *y, uint32_t *z);       /* 18 位无符号，16384 LSB/G，中点 131072 */

/* 一次读全九轴，返回按位状态（0 = 全部成功） */
uint8_t imu_read9(int16_t a[3], int16_t g[3], uint32_t m[3]);

/* 只读加速度 + 角速度（一次 I2C 连读 12 字节，约 0.5ms，姿态解算高频轮询用） */
uint8_t imu_read_ag(int16_t a[3], int16_t g[3]);

/* 片上温度（QMI8658A 0x33/0x34），raw 为 1/256 ℃ 定点：℃ = raw / 256 */
uint8_t imu_temp(int16_t *raw);

/* 读器件 ID：QMI8658A 的 WHO_AM_I（正常 0x05）、MMC5983MA 的 PID（正常 0x30）
 * 读不到对应位置填 0 */
uint8_t imu_ids(uint8_t *qmi_id, uint8_t *mmc_id);

#endif
