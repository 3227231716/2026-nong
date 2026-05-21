#ifndef __DS3235_H__
#define __DS3235_H__
#include "main.h"

typedef struct
{
    uint32_t Channel;
    int16_t zero_offset;
    int16_t angle_90;
    int max_flag;
} DS3235_Typedef;

typedef enum
{
    MODE_FORWARD,
    MODE_TURN
} DS3235_Mode;

extern DS3235_Typedef DS3235[5];

// 全部舵机统一角度范围: 0~180度
void DS3235_SetAngle(uint8_t id, int16_t angle);
void DS3235_SetServo5Freq(uint16_t freq_hz);
void DS3235_SetServo5Angle(int16_t angle);
void DS3235_ControlServo5(uint16_t freq_hz, int16_t angle);
void DS2325_Init(void);
void DS3235_Angle_Init(void);
void DS3235_Control(DS3235_Mode mode, int angle);

#endif
