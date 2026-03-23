#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include "main.h"
#include "dm_motor.h"
#include "DS3235.h"

typedef enum
{
    OUT_RIDGE,
    IN_RIDGE
} RidgeState;

typedef enum
{
    MODE_FORWARD_START,
    MODE_TURN_RIGHT,
    MODE_BACKWARD,
    MODE_TURN_LEFT
} Chassis_Mode;

typedef enum
{
    SERVO_YAW_RIGHT,
    SERVO_YAW_LEFT,
    SERVO_RIGHT,
    SERVO_LEFT,
    SERVO_INIT
} Servo_State;

void Chassis_Init(void);
void Chassis_Task_Init(void);
void Chassis_Control(void);

#endif
