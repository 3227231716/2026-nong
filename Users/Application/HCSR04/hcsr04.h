#ifndef __HCSR04_H
#define __HCSR04_H

#include "main.h"

extern float dist[5];
extern float ridge_dist[5];
extern volatile uint8_t dist_updated;

void HCSR04_Init(void);
float Get_Distance(uint8_t id);
void HCSR04_Get_Value_Task_Init(void);
void HCSR04_Get_Value_Task(void *argument);
void HCSR04_GetValue(void);

#endif
