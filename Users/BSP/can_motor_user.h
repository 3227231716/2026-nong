#ifndef __CAN_MOTOR_USER_H__
#define __CAN_MOTOR_USER_H__

#include "main.h"
#include "Can_Motor_drv.h"

#define can2_fifo0_motor_cnt 5		//can2 fifo0上的电机数量

extern Motor_measure_t m_0x201_can2;
extern Motor_measure_t m_0x202_can2;
extern Motor_measure_t m_0x203_can2;
extern Motor_measure_t m_0x204_can2;
extern Motor_measure_t m_0x205_can2;


void can_motor_init(void);
void can_motor_set_speed(Motor_measure_t* pmmt,float speed_rpm);
void can_motor_set_rel_angle(Motor_measure_t* pmmt,float angle);
void can_motor_set_abs_angle(Motor_measure_t* pmmt,float angle);
void can_motor_stop(Motor_measure_t* pmmt);
#endif
