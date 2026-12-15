#ifndef __I2C_H_
#define __I2C_H_

#include "stm32f10x.h"
#include <stdint.h>
#include <stddef.h>

/* ===== 硬件 I2C2：PB10 = SCL，PB11 = SDA，400kHz，全轮询无中断 ===== */
#define I2C2_SPEED_HZ       400000U

/* 返回码 */
#define I2C_OK              0u
#define I2C_ERR_TIMEOUT     1u      /* 总线卡死/超时 */
#define I2C_ERR_NACK        2u      /* 从机不应答（器件没接、地址错、上拉缺失） */

void    i2c2_init(void);

/* 寄存器读写：len 为数据字节数，dev7 为 7 位地址（不含读写位） */
uint8_t i2c2_write(uint8_t dev7, uint8_t reg, const uint8_t *buf, uint8_t len);
uint8_t i2c2_read(uint8_t dev7, uint8_t reg, uint8_t *buf, uint8_t len);

/* 单字节封装 */
uint8_t i2c2_write_reg(uint8_t dev7, uint8_t reg, uint8_t val);
uint8_t i2c2_read_reg(uint8_t dev7, uint8_t reg, uint8_t *val);

/* 只发地址探测器件是否存在，0 = 有应答 */
uint8_t i2c2_probe(uint8_t dev7);

/* ===== 诊断用（定位总线问题，正常读数据时不需要） ===== */
/* 把 SCL/SDA 临时切成上拉输入读电平，1 = 高；读完自动恢复为复用开漏 */
void    i2c2_line_levels(uint8_t *scl, uint8_t *sda);
/* 读外设寄存器快照，用于看 BUSY / AF / SB 状态 */
void    i2c2_get_regs(uint16_t *cr1, uint16_t *sr1, uint16_t *sr2);
/* 运行中改速率，自动重新初始化 I2C2 */
void    i2c2_set_speed(uint32_t hz);
/* 扫描 0x08~0x77 全部 7 位地址，把有 ACK 的地址写进 found[]，返回个数 */
uint8_t i2c2_scan(uint8_t *found, uint8_t max);

#endif
