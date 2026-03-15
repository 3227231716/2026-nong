#ifndef __BSP_UART_H__
#define __BSP_UART_H__

#include "main.h"
#include "usart.h"
#include "TOF050.h"
#include "cmsis_os.h"

extern uint8_t uart6_rx_count;
extern uint8_t	uart6_rx[7];
extern uint8_t Rx6_Buffer[7];
extern uint8_t Tx6_Buffer[8];
extern osSemaphoreId_t uart_rx_sem;

void UART6_Rx_CallBack(void);




#endif
