#ifndef __DS3235_H__
#define __DS3235_H__
#include "main.h"

typedef struct
{
    uint32_t Channel;
    int16_t zero_offset;
	  int16_t angle_90;
	  int max_flag;
}DS3235_Typedef;

typedef enum
{
    MODE_FORWARD,
    MODE_TURN
} DS3235_Mode;

extern DS3235_Typedef DS3235[4];

// 舵机角度控制函数（angle：0~180或0~270，根据实际模式）    
void DS3235_SetAngle(uint8_t id, uint16_t angle);
void DS2325_Init(void);
void DS3235_Angle_Init(void);
void DS3235_Control(DS3235_Mode mode, int angle);

#endif
