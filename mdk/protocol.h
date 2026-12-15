#ifndef __PROTOCOL_H_
#define __PROTOCOL_H_

#include "stm32f10x.h"

/* 上位机协议帧格式
   FF | ADDR | LEN | FUNC | DATA...(LEN-3 字节) | CHK
   LEN = 3 + 数据长度      （帧总长 = LEN + 2）
   CHK = (LEN + FUNC + sum(DATA)) & 0xFF     地址不参与校验
*/
#define FRAME_HEAD      0xFF
#define ADDR_CMD        0xFC    /* 上位机 -> 单片机 */
#define ADDR_REPLY      0xFB    /* 单片机 -> 上位机 */

/* 主循环里轮询调用：收到整帧就在 RX_BUFF 上解析并回包 */
void proto_task(void);

#endif
