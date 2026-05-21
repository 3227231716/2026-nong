#include "bsp_uart.h"
#include "tim.h"
#include "freertos.h"
#include "dma.h"
#include "usart.h"
#include "cmsis_os.h"
#include "HWT101CT.h"

uint8_t Rx8_Buffer[5];
uint8_t Tx8_Buffer[8];

uint8_t Rx6_Buffer[7];
uint8_t Tx6_Buffer[8];

uint8_t uart8_rx_count = 0;
uint8_t uart8_flag = 0;
uint8_t openmv_flag = 0;

uint16_t openmv_xdata = 0;
uint16_t openmv_ydata = 0;

uint8_t openmv_xl = 0;
uint8_t openmv_xh = 0;
uint8_t openmv_yl = 0;
uint8_t openmv_yh = 0;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart8)
	{
		if (uart8_flag == 0x55)
		{
			openmv_flag = 1;
		}
		else if (openmv_flag == 1)
		{
			Rx8_Buffer[uart8_rx_count++] = uart8_flag;
			if (uart8_rx_count >= 5)
			{
				uart8_rx_count = 0;
				openmv_flag = 0;

				openmv_xl = Rx8_Buffer[1];
				openmv_xh = Rx8_Buffer[2];
				openmv_yl = Rx8_Buffer[3];
				openmv_yh = Rx8_Buffer[4];
				
				openmv_xdata = ((uint16_t)openmv_xh << 8) | openmv_xl;
				openmv_ydata = ((uint16_t)openmv_yh << 8) | openmv_yl;
				
			}
		}
		HAL_UART_Receive_IT(&huart8, (uint8_t *)&uart8_flag, 1);
		
	}
	if (huart->Instance == UART7) // 接收回调函数
	{
		HWT_GetValue();
		HAL_UART_Receive_IT(&huart7, (uint8_t *)&value_IMU, 1);
	}

}

