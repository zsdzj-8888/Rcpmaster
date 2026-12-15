/**
 * protocol.c — 直接在 RX_BUFF 上做协议解析
 * 一帧由 UART 的 IDLE 中断判定结束（UART_RX_FLAG + uart_rx_len）
 *
 * FF | ADDR | LEN | FUNC | DATA...(LEN-3) | CHK
 * LEN = 3 + 数据长度        CHK = (LEN + FUNC + sum(DATA)) & 0xFF
 *
 * 功能码：
 *   0x01 蜂鸣器   DATA[0] = 01 开 / 02 关，回包 DATA[0] = 实际状态
 *   0x02 LED      DATA[0] = 01 亮 / 02 灭，回包 DATA[0] = 实际状态
 *   0x03 九轴     DATA[0] = 子命令 01 加速度 / 02 角速度 / 03 磁场 / 04 全部 / 05 ID / 06 温度
 *                 07 加速度+角速度（高频姿态轮询用，不含磁场）
 *                 回包 DATA = [子命令, 状态, 数据...]（状态 0 正常，0xE0 子命令不支持）
 *                 04 全部 = 加速度6 + 角速度6 + 磁场9 + 温度2 = 23 字节
 *   0x10 单电机   DATA = [m, spdL, spdH]      m = 1~4，spd = int16 -1000~1000
 *   0x11 四电机   DATA = M1..M4 各 2 字节（小端 int16）
 *   0x12 刹车     DATA = [m]                  m = 0 全部 / 1~4 单个
 *   0x13 滑行     DATA = [m]                  同上
 *   0x14 查询     DATA 为空，回 M1..M4 目标速度各 2 字节
 *   0x20 读编码器 DATA = [m]，回 [m, cnt 4 字节小端]
 *   0x21 读四路   回 16 字节（E1..E4 累计，int32 小端）
 *   0x22 编码器清零 DATA = [m]，0 = 全部
 *   0x23 取增量   DATA = [m]，0 = 全部；回增量并更新基准
 */
#include "protocol.h"
#include "uart.h"
#include "buzzer.h"
#include "led.h"
#include "imu.h"
#include "motor.h"
#include "encoder.h"

static uint8_t tx_buf[UART_RX_BUF_SIZE];

/* 应答帧独立缓冲：九轴回包最长 28 字节，超过 RX_BUFF 的 16 字节 */
static uint8_t rsp_buf[40];

/* 组一帧应答：func + data(dlen 字节)，返回整帧长度 */
static uint8_t rsp_build(uint8_t func, const uint8_t *data, uint8_t dlen)
{
    uint8_t i;
    uint8_t chk;

    rsp_buf[0] = FRAME_HEAD;
    rsp_buf[1] = ADDR_REPLY;
    rsp_buf[2] = (uint8_t)(3u + dlen);
    rsp_buf[3] = func;

    chk = (uint8_t)(rsp_buf[2] + rsp_buf[3]);
    for(i = 0u; i < dlen; i++)
    {
        rsp_buf[4u + i] = data[i];
        chk = (uint8_t)(chk + data[i]);
    }
    rsp_buf[4u + dlen] = chk;

    return (uint8_t)(5u + dlen);
}

/* 九轴查询：按子命令读对应数据并直接回包
 * 数据一律小端：int16 = 低字节在前；磁场 18 位 = 3 字节小端 */
static void imu_reply(uint8_t sub)
{
    int16_t  a[3] = {0, 0, 0};
    int16_t  g[3] = {0, 0, 0};
    uint32_t m[3] = {0u, 0u, 0u};
    int16_t  t = 0;
    uint8_t  id_q = 0u;
    uint8_t  id_m = 0u;
    uint8_t  d[28];
    uint8_t  n = 0u;
    uint8_t  st = 0u;
    uint8_t  i;

    switch(sub)
    {
        case 0x01: st = imu_accel(&a[0], &a[1], &a[2]); break;
        case 0x02: st = imu_gyro (&g[0], &g[1], &g[2]); break;
        case 0x03: st = imu_mag  (&m[0], &m[1], &m[2]); break;
        case 0x04: st = imu_read9(a, g, m);             break;
        case 0x05: st = imu_ids(&id_q, &id_m);          break;
        case 0x06: st = imu_temp(&t);                   break;
        case 0x07: st = imu_read_ag(a, g);              break;   /* 只读加计+陀螺，高频用 */
        default:   st = 0xE0u;                          break;   /* 子命令不支持 */
    }

    d[n++] = sub;
    d[n++] = st;

    if((sub == 0x01) || (sub == 0x04) || (sub == 0x07))
    {
        for(i = 0u; i < 3u; i++)
        {
            d[n++] = (uint8_t)((uint16_t)a[i] & 0xFFu);
            d[n++] = (uint8_t)(((uint16_t)a[i] >> 8) & 0xFFu);
        }
    }

    if((sub == 0x02) || (sub == 0x04) || (sub == 0x07))
    {
        for(i = 0u; i < 3u; i++)
        {
            d[n++] = (uint8_t)((uint16_t)g[i] & 0xFFu);
            d[n++] = (uint8_t)(((uint16_t)g[i] >> 8) & 0xFFu);
        }
    }

    if((sub == 0x03) || (sub == 0x04))
    {
        for(i = 0u; i < 3u; i++)
        {
            d[n++] = (uint8_t)(m[i] & 0xFFu);
            d[n++] = (uint8_t)((m[i] >> 8) & 0xFFu);
            d[n++] = (uint8_t)((m[i] >> 16) & 0xFFu);
        }
    }

    if(sub == 0x05)
    {
        d[n++] = id_q;
        d[n++] = id_m;
    }

    /* 温度：0x06 单独读；0x04 里跟在磁场后面一起回（1/256 ℃ 定点） */
    if((sub == 0x04) || (sub == 0x06))
    {
        d[n++] = (uint8_t)((uint16_t)t & 0xFFu);
        d[n++] = (uint8_t)(((uint16_t)t >> 8) & 0xFFu);
    }

    uart_send(rsp_buf, rsp_build(0x03u, d, n));
}

/* 在 RX_BUFF 上判断是不是一帧合法命令帧 */
static uint8_t frame_ok(uint8_t len)
{
    uint8_t i;
    uint8_t chk = 0;

    if(len < 5)                                 return 0;   /* 最短 FF ADDR LEN FUNC CHK */
    if(RX_BUFF[0] != FRAME_HEAD)                return 0;
    if(RX_BUFF[1] != ADDR_CMD)                  return 0;
    if(RX_BUFF[2] != (uint8_t)(len - 2))        return 0;

    chk = (uint8_t)(RX_BUFF[2] + RX_BUFF[3]);
    for(i = 4; i < (uint8_t)(len - 1); i++)
    {
        chk += RX_BUFF[i];
    }
    if(chk != RX_BUFF[len - 1])                 return 0;

    return 1;
}

/* 改过数据后重算校验 */
static void frame_rechecksum(uint8_t *buf, uint8_t len)
{
    uint8_t i;
    uint8_t chk = (uint8_t)(buf[2] + buf[3]);

    for(i = 4; i < (uint8_t)(len - 1); i++)
    {
        chk += buf[i];
    }
    buf[len - 1] = chk;
}

void proto_task(void)
{
    uint8_t len;
    uint8_t i;
    uint8_t ok;

    if(!UART_RX_FLAG) return;               /* 没有新帧 */

    /* 关中断把整帧拷出来并解析，避免中途被新字节覆盖 */
    __disable_irq();
    UART_RX_FLAG = 0;
    len = uart_rx_len;
    uart_rx_len = 0;
    for(i = 0; i < len; i++)
    {
        tx_buf[i] = RX_BUFF[i];
    }
    ok = frame_ok(len);                     /* <-- 解析就发生在 RX_BUFF 上 */
    __enable_irq();

    if(len == 0) return;

    /* 不是合法帧（字符串测试、发错的帧）：原样回显 */
    if(!ok)
    {
        uart_send(tx_buf, len);
        return;
    }

    tx_buf[1] = ADDR_REPLY;                 /* 地址换成应答，校验不含地址 */

    switch(tx_buf[3])
    {
        case 0x01:                          /* 蜂鸣器：无源，必须给方波 */
            if(len >= 6)
            {
                if(tx_buf[4] == 0x01)
                {
                    buzzer_start(BUZZER_DEFAULT_HZ);     /* 持续响，非阻塞 */
                }
                else if(tx_buf[4] == 0x02)
                {
                    buzzer_stop();
                }

                /* 回报真实状态：01 正在响 / 02 已停 */
                tx_buf[4] = buzzer_is_on() ? 0x01 : 0x02;
                frame_rechecksum(tx_buf, len);
            }
            break;

        case 0x02:                          /* LED：PA8 / TIM1_CH1，DATA[0] = 01 亮 / 02 灭 */
            if(len >= 6)
            {
                if(tx_buf[4] == 0x01)
                {
                    led_on();                       /* 100% 亮度 */
                }
                else if(tx_buf[4] == 0x02)
                {
                    led_off();
                }

                /* 回报真实状态：01 亮 / 02 灭 */
                tx_buf[4] = led_is_on() ? 0x01 : 0x02;
                frame_rechecksum(tx_buf, len);
            }
            break;

        case 0x03:                          /* 九轴：DATA[0] 为子命令，自己构造变长回包 */
            if(len >= 5)
            {
                imu_reply(tx_buf[4]);
                return;                     /* 已用 rsp_buf 发完，不再走下面的回显 */
            }
            break;

        case 0x10:                          /* 单电机调速：DATA = [m, spdL, spdH] */
            if(len >= 8u)
            {
                uint8_t d[3];
                uint8_t m = tx_buf[4];
                int16_t spd = 0;

                if((m >= 1u) && (m <= 4u))
                {
                    spd = (int16_t)(((uint16_t)tx_buf[6] << 8) | (uint16_t)tx_buf[5]);
                    motor_set(m, spd);
                    spd = motor_get_speed(m);          /* 回实际生效值（可能被钳位） */
                }

                d[0] = m;
                d[1] = (uint8_t)((uint16_t)spd & 0xFFu);
                d[2] = (uint8_t)(((uint16_t)spd >> 8) & 0xFFu);

                uart_send(rsp_buf, rsp_build(0x10u, d, 3u));
                return;
            }
            break;

        case 0x11:                          /* 四电机一起：DATA = M1..M4 各 2 字节 */
            if(len >= 13u)
            {
                uint8_t d[8];
                uint8_t k;
                int16_t spd;

                for(k = 0u; k < 4u; k++)
                {
                    spd = (int16_t)(((uint16_t)tx_buf[5u + (k * 2u)] << 8) |
                                    (uint16_t)tx_buf[4u + (k * 2u)]);
                    motor_set((uint8_t)(k + 1u), spd);
                }

                for(k = 0u; k < 4u; k++)
                {
                    spd = motor_get_speed((uint8_t)(k + 1u));
                    d[k * 2u]      = (uint8_t)((uint16_t)spd & 0xFFu);
                    d[k * 2u + 1u] = (uint8_t)(((uint16_t)spd >> 8) & 0xFFu);
                }

                uart_send(rsp_buf, rsp_build(0x11u, d, 8u));
                return;
            }
            break;

        case 0x12:                          /* 刹车：DATA = [m]，0 = 全部 */
            if(len >= 6u)
            {
                uint8_t d[1];
                uint8_t m = tx_buf[4];

                if(m == 0u)
                {
                    for(i = 1u; i <= 4u; i++) motor_brake(i);
                }
                else if(m <= 4u)
                {
                    motor_brake(m);
                }

                d[0] = m;
                uart_send(rsp_buf, rsp_build(0x12u, d, 1u));
                return;
            }
            break;

        case 0x13:                          /* 滑行：DATA = [m]，0 = 全部 */
            if(len >= 6u)
            {
                uint8_t d[1];
                uint8_t m = tx_buf[4];

                if(m == 0u)
                {
                    motor_stop_all();
                }
                else if(m <= 4u)
                {
                    motor_coast(m);
                }

                d[0] = m;
                uart_send(rsp_buf, rsp_build(0x13u, d, 1u));
                return;
            }
            break;

        case 0x14:                          /* 查询四路目标速度 */
        {
            uint8_t d[8];
            uint8_t k;
            int16_t spd;

            for(k = 0u; k < 4u; k++)
            {
                spd = motor_get_speed((uint8_t)(k + 1u));
                d[k * 2u]      = (uint8_t)((uint16_t)spd & 0xFFu);
                d[k * 2u + 1u] = (uint8_t)(((uint16_t)spd >> 8) & 0xFFu);
            }

            uart_send(rsp_buf, rsp_build(0x14u, d, 8u));
            return;
        }

        case 0x20:                          /* 读单路编码器累计：DATA = [m] */
            if(len >= 6u)
            {
                uint8_t d[5];
                uint8_t m = tx_buf[4];
                int32_t c = encoder_get(m);

                d[0] = m;
                d[1] = (uint8_t)((uint32_t)c & 0xFFu);
                d[2] = (uint8_t)(((uint32_t)c >> 8) & 0xFFu);
                d[3] = (uint8_t)(((uint32_t)c >> 16) & 0xFFu);
                d[4] = (uint8_t)(((uint32_t)c >> 24) & 0xFFu);

                uart_send(rsp_buf, rsp_build(0x20u, d, 5u));
                return;
            }
            break;

        case 0x21:                          /* 读四路累计：回 16 字节 */
        {
            uint8_t d[16];
            uint8_t k;
            int32_t c;

            for(k = 0u; k < 4u; k++)
            {
                c = encoder_get((uint8_t)(k + 1u));
                d[k * 4u]      = (uint8_t)((uint32_t)c & 0xFFu);
                d[k * 4u + 1u] = (uint8_t)(((uint32_t)c >> 8) & 0xFFu);
                d[k * 4u + 2u] = (uint8_t)(((uint32_t)c >> 16) & 0xFFu);
                d[k * 4u + 3u] = (uint8_t)(((uint32_t)c >> 24) & 0xFFu);
            }

            uart_send(rsp_buf, rsp_build(0x21u, d, 16u));
            return;
        }

        case 0x22:                          /* 编码器清零：DATA = [m]，0 = 全部 */
            if(len >= 6u)
            {
                uint8_t d[1];
                uint8_t m = tx_buf[4];

                encoder_reset((m <= 4u) ? m : 0u);

                d[0] = m;
                uart_send(rsp_buf, rsp_build(0x22u, d, 1u));
                return;
            }
            break;

        case 0x23:                          /* 取增量：DATA = [m]，0 = 全部 */
            if(len >= 6u)
            {
                uint8_t d[17];
                uint8_t n = 0u;
                uint8_t m = tx_buf[4];
                uint8_t k;
                int32_t v;

                d[n++] = m;

                if(m == 0u)
                {
                    for(k = 0u; k < 4u; k++)
                    {
                        v = encoder_take_delta((uint8_t)(k + 1u));
                        d[n++] = (uint8_t)((uint32_t)v & 0xFFu);
                        d[n++] = (uint8_t)(((uint32_t)v >> 8) & 0xFFu);
                        d[n++] = (uint8_t)(((uint32_t)v >> 16) & 0xFFu);
                        d[n++] = (uint8_t)(((uint32_t)v >> 24) & 0xFFu);
                    }
                }
                else if(m <= 4u)
                {
                    v = encoder_take_delta(m);
                    d[n++] = (uint8_t)((uint32_t)v & 0xFFu);
                    d[n++] = (uint8_t)(((uint32_t)v >> 8) & 0xFFu);
                    d[n++] = (uint8_t)(((uint32_t)v >> 16) & 0xFFu);
                    d[n++] = (uint8_t)(((uint32_t)v >> 24) & 0xFFu);
                }

                uart_send(rsp_buf, rsp_build(0x23u, d, n));
                return;
            }
            break;

        default:                            /* 未定义功能码：原样回，方便调试 */
            break;
    }
    uart_send(tx_buf, len);
}
