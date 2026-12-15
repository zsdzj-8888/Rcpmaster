#include "stm32f10x.h"

#include "uart.h"
#include "buzzer.h"
#include "led.h"
#include "imu.h"
#include "motor.h"
#include "encoder.h"
#include "protocol.h"

int main(void)
{
		uint8_t imu_st;

		uart_init();
		buzzer_init();                          /* PA4 + SysTick 16kHz 时基 */
		led_pwm_init();                         /* PA8 / TIM1_CH1，上电熄灭 */
		motor_init();                           /* 四路 PWM，上电全滑行 */
		encoder_init();                         /* E3 硬件 / E1 E2 E4 软件 4 倍频 */

		imu_st = imu_init();                    /* I2C2 + QMI8658A + MMC5983MA */
		if(imu_st == 0u)
		{
				uart_send_str("UART echo ready | IMU 9-axis OK\r\n");
		}
		else
		{
				uart_send_str("UART echo ready | IMU FAIL\r\n");
		}

    while (1)
    {
				proto_task();        /* 收帧 -> 解析 -> 执行 -> 回包 */
    }
}
