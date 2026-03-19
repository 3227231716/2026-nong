#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include "main.h"
#include "dm_motor.h"
#include "TOF050.h"
#include "DS3235.h"

typedef struct {
    float velocity;     // 轮子线速度 (mm/s)
    float steer_angle;  // 转向角度 (弧度)
    uint8_t direction;  // 驱动方向 (0:正转, 1:反转)
} WheelControl;

typedef struct {
    WheelControl wheels[4];  // 四个轮子的控制量
    float max_velocity;      // 最大线速度
    float max_steer_angle;   // 最大转向角度
} ChassisControl;

typedef struct {
    float vx;       // X方向速度 (mm/s)
    float vy;       // Y方向速度 (mm/s)
    float omega;    // 旋转角速度 (rad/s)
} MotionState;

typedef enum {
    CHASSIS_MODE_STOP,
    CHASSIS_MODE_FORWARD_START,
	CHASSIS_MODE_FORWARD,
    CHASSIS_MODE_LEFT,
    CHASSIS_MODE_RIGHT,
    CHASSIS_MODE_BACKWARD,
} ChassisMode_e;

typedef enum {
    FORWARD,
    BACK,
    RIGHT,
    LEFT,
} Chassis_motor_Mode_e;

void Chassis_Init(void);
uint8_t Chassis_Control(void);
void Chassis_Task_Init(void);
void Speed_Limit(float *speed, float limit);
void Chassis_Task_Init(void);


#endif
