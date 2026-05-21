#ifndef __BSP_UART_H__
#define __BSP_UART_H__

#include "main.h"
#include "usart.h"
#include "TOF050.h"
#include "cmsis_os.h"

extern uint8_t uart8_rx_count;
extern uint8_t uart8_flag;

extern uint8_t Rx6_Buffer[7];
extern uint8_t Tx6_Buffer[8];

extern uint8_t Rx8_Buffer[5];
extern uint8_t Tx8_Buffer[8];

extern uint16_t openmv_xdata;
extern uint16_t openmv_ydata;

void UART8_Rx_CallBack(void);

#endif
