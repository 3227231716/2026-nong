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
    MODE_TURN_LEFT,
    MODE_END
} Chassis_Mode;

typedef enum
{
    SERVO_YAW_RIGHT,
    SERVO_YAW_LEFT,
    SERVO_RIGHT,
    SERVO_LEFT,
    SERVO_INIT
} Servo_State;

typedef enum {
    PHASE_INIT = 0,    // 刚进入该模式时的初始化阶段 (停机,转舵机,记录时间)
    PHASE_WAIT_SERVO,  // 等待舵机转到位的延时阶段
    PHASE_RUNNING,     // 电机启动,正常运行并检测传感器的阶段
    PHASE_DELAY_STOP   // 触发条件后的缓冲延时阶段
} State_Phase;

 static State_Phase current_phase = PHASE_INIT;



void Chassis_Init(void);
void Chassis_Task_Init(void);
void Chassis_Control(void);
Chassis_Mode Chassis_GetMode(void);
void Chassis_SetMode(Chassis_Mode new_mode);

#endif
