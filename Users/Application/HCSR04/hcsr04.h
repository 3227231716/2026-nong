#ifndef __HCSR04_H
#define __HCSR04_H

#include "main.h"

extern float dist[4];

void HCSR04_Init(void);
float Get_Distance(uint8_t id);
void HCSR04_Get_Value_Task_Init(void);
void HCSR04_Get_Value_Task(void *argument);
void HCSR04_GetValue(void);


#endif
