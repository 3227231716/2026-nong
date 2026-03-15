#include "bsp_uart.h"
#include "tim.h"
#include "freertos.h"
#include "dma.h"
#include "usart.h"
#include "cmsis_os.h"
#include "HWT101CT.h"


uint8_t Rx6_Buffer[7];
uint8_t Tx6_Buffer[8];

osSemaphoreId_t uart_rx_sem;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart8)
			{
        osSemaphoreRelease(uart_rx_sem); // 数据接收完成，释放信号量
    }
		if (huart->Instance == UART7) //接收回调函数
			{
				HWT_GetValue();
				HAL_UART_Receive_IT(&huart7,(uint8_t *)&value_IMU,1);
     }
        
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart8)
	{
		//HAL_UART_Receive_DMA(&huart6, Rx6_Buffer, 7);
	}
}
