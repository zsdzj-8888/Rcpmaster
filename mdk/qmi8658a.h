#ifndef __QMI8658A_H_
#define __QMI8658A_H_

#include <stdint.h>
#include <stddef.h>

/* QMI8658A 7 位 I2C 地址（datasheet：SA0=1 -> 0x6A，SA0=0 -> 0x6B） */
#define QMI8658A_ADDR_SA0_1     0x6Au
#define QMI8658A_ADDR_SA0_0     0x6Bu

/* 探测器件：返回 0x6A / 0x6B，找不到返回 0 */
uint8_t qmi8658a_detect(void);

/* 初始化（WHO_AM_I 校验 + 配置 CTRL1/2/3/5/7）
 * 返回 0=成功；1=I2C 无应答；2=ID 不对；3=写配置失败 */
uint8_t qmi8658a_init(uint8_t addr7);

/* 读原始值：加速度/角速度均为 16 位有符号补码，不做单位换算
 * 返回 0=成功；1=I2C 读失败 */
uint8_t qmi8658a_read_raw(uint8_t addr7,
                          int16_t *ax, int16_t *ay, int16_t *az,
                          int16_t *gx, int16_t *gy, int16_t *gz);

#endif
