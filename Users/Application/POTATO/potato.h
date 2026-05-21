#ifndef __PATATO_H__
#define __PATATO_H__

#include "main.h"
#include "bsp_uart.h"

extern uint8_t claw_switch_flag;
extern uint8_t turn_slow_flag;
extern float claw_angle;

void Potato_Get_Value(void);
void Claw_Control(void);
void Claw_Grab_And_Return(void);
void Potato_Get_Value_y(void);


#endif
