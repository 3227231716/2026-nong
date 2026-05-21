/**
  ******************************************************************************
  * @file     : Can_Motor_user.c
  * @brief    : can电机的用户层代码源文件（仅CAN2）
  ******************************************************************************
  */
#include "can_motor_user.h"
#include "pid.h"

/* 仅保留can2电机参数结构体 */
#if 1
Motor_measure_t m_0x201_can2 = {0};
Motor_measure_t m_0x202_can2 = {0};
Motor_measure_t m_0x203_can2 = {0};
Motor_measure_t m_0x204_can2 = {0};
Motor_measure_t m_0x205_can2 = {0};
Motor_measure_t* pmmt_can2_fifo0[can2_fifo0_motor_cnt] = {
	&m_0x201_can2, &m_0x202_can2,
	&m_0x203_can2, &m_0x204_can2, &m_0x205_can2
};
#endif

/* 仅保留can2的pid参数结构体 */
#if 1
pid_t spid_0x201_can2 = {0};
pid_t spid_0x202_can2 = {0};
pid_t spid_0x203_can2 = {0};
pid_t spid_0x204_can2 = {0};
pid_t spid_0x205_can2 = {0};
pid_t* p_spid_can2_fifo0[can2_fifo0_motor_cnt] = {
	&spid_0x201_can2, &spid_0x202_can2,
	&spid_0x203_can2, &spid_0x204_can2, &spid_0x205_can2
};

pid_t apid_0x201_can2 = {0};
pid_t apid_0x202_can2 = {0};
pid_t apid_0x203_can2 = {0};
pid_t apid_0x204_can2 = {0};
pid_t apid_0x205_can2 = {0};
pid_t* p_apid_can2_fifo0[can2_fifo0_motor_cnt] = {
	&apid_0x201_can2, &apid_0x202_can2,
	&apid_0x203_can2, &apid_0x204_can2, &apid_0x205_can2
};

static void can_motor_measure_init(void)
{
	Can_Motor_measure_t_config(&m_0x201_can2, STOP, ANGLE_NO, 0x201);
	Can_Motor_measure_t_config(&m_0x202_can2, STOP, ANGLE_NO, 0x202);
	Can_Motor_measure_t_config(&m_0x203_can2, STOP, ANGLE_NO, 0x203);
	Can_Motor_measure_t_config(&m_0x204_can2, STOP, ANGLE_NO, 0x204);
	Can_Motor_measure_t_config(&m_0x205_can2, STOP, ANGLE_NO, 0x205);
}

static void can_motor_pid_init(void)
{
	const uint32_t MAX_CURRENT = 12000;
	const uint32_t MAX_SPEED = 3000;
	float speed_p = 2.8f, speed_i = 0.003f, speed_d = 0.0f, speed_f = 0.0f;
	float speed_integral_lim = 5000.0f, speed_deadband = 0.1f;
	float angle_p = 10.5f, angle_i = 0.0f, angle_d = 0.0f, angle_f = 0.0f;
	float angle_integral_lim = 10000.0f, angle_deadband = 0.5f;

	for (int i = 0; i < can2_fifo0_motor_cnt; ++i)
	{
		PID_struct_init(p_spid_can2_fifo0[i], POSITION_PID, D_FIRST_EN,
						MAX_CURRENT, speed_integral_lim, speed_deadband,
						speed_p, speed_i, speed_d, speed_f);

		PID_struct_init(p_apid_can2_fifo0[i], POSITION_PID, D_FIRST_DISEN,
						MAX_SPEED, angle_integral_lim, angle_deadband,
						angle_p, angle_i, angle_d, angle_f);
	}
}
#endif

void can_motor_init(void)
{
	can_motor_measure_init();
	can_motor_pid_init();
	Can_Motor_filter_config();
}

void can_motor_set_speed(Motor_measure_t* pmmt, float speed_rpm)
{
	if (pmmt == NULL)
	{
		return;
	}

	if (pmmt->state != RUN)
	{
		pmmt->state = RUN;
	}
	pmmt->angle_mode = ANGLE_NO;
	pmmt->target_speed = speed_rpm;
}

void can_motor_set_rel_angle(Motor_measure_t* pmmt, float angle)
{
	if (pmmt == NULL)
	{
		return;
	}

	if (pmmt->state != RUN)
	{
		pmmt->state = RUN;
	}
	pmmt->angle_mode = ANGLE_YES;
	pmmt->target_angle = pmmt->angle_now + angle;
	pmmt->angle_total = pmmt->angle_now;
}

void can_motor_set_abs_angle(Motor_measure_t* pmmt, float angle)
{
	if (pmmt == NULL)
	{
		return;
	}

	if (pmmt->state != RUN)
	{
		pmmt->state = RUN;
	}
	pmmt->angle_mode = ANGLE_YES;
	pmmt->target_angle = angle;
	pmmt->angle_total = pmmt->angle_now;
}

void can_motor_stop(Motor_measure_t* pmmt)
{
	if (pmmt == NULL)
	{
		return;
	}

	pmmt->state = STOP;
	pmmt->angle_mode = ANGLE_NO;
	pmmt->target_speed = 0.0f;
	pmmt->target_angle = 0.0f;
	pmmt->angle_total = pmmt->angle_now;
}
