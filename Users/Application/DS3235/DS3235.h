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

extern DS3235_Typedef DS3235[4];

// 舵机角度控制函数（angle：0~180或0~270，根据实际模式）    
void DS3235_SetAngle(uint8_t id, uint16_t angle);
void DS2325_Init(void);
void DS3235_Angle_Init(void);

#define DS1_ZERO_OFFSET 30  //加
#define DS2_ZERO_OFFSET 130 //减
#define DS3_ZERO_OFFSET 160	//减
#define DS4_ZERO_OFFSET 32	//加

#endif
