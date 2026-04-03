#ifndef __HCSR04_H
#define __HCSR04_H

#include "main.h"

extern float dist[4];
extern volatile uint8_t dist_updated;

typedef struct
{
    float x;   // 当前估计值
    float p;   // 估计误差
    float q;   // 过程噪声
    float r;   // 测量噪声
    float k;   // 卡尔曼增益
} Kalman_t;

void HCSR04_Init(void);
float Get_Distance(uint8_t id);
void HCSR04_Get_Value_Task_Init(void);
void HCSR04_Get_Value_Task(void *argument);
void HCSR04_GetValue(void);

#endif
