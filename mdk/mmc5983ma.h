#ifndef __MMC5983MA_H_
#define __MMC5983MA_H_

#include <stdint.h>
#include <stddef.h>

/* MMC5983MA：7 位地址固定 0x30（写 0x60 / 读 0x61） */
#define MMC5983MA_ADDR      0x30u

/* 初始化：读 Product ID(0x2F) 校验 = 0x30，并做一次 SET
 * 返回 0=成功；1=I2C 无应答；2=ID 不对；3=写控制寄存器失败；4=SET 失败 */
uint8_t mmc5983ma_init(void);

/* 读三轴原始值（18 位无符号，0~262143，中点 131072 对应零磁场）
 * 返回 0=成功；1=触发测量失败；2=读状态失败；3=等测量完成超时；4=读数据失败 */
uint8_t mmc5983ma_read_raw(uint32_t *x, uint32_t *y, uint32_t *z);

#endif
