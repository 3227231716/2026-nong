#include "Chassis.h"
#include "math.h"
#include "cmsis_os2.h"
#include "DS3235.h"
#include "bsp_can.h"
#include "math.h"
#include "HWT101CT.h"
#include "hcsr04.h"
#include "can_motor_task.h"
#include "can_motor_user.h"
#include "potato.h"

float speed = 5.5f;
float speed_1 = 20.0f;


uint8_t mode_enum = 0;

uint16_t a = 0;

/*
1 2     1  0
3 4     3  2
*/

extern CAN_TxFrame_TypeDef CAN1_TxFrame; // 声明全局CAN发送帧

uint8_t ridge_count = 0;
uint8_t stable_less_cnt[4] = {0};
uint8_t stable_greater_cnt[4] = {0};

#define RIDGE_IN_THRESHOLD_CM 20.0f
#define RIDGE_OUT_THRESHOLD_CM 35.0f
#define RIDGE_LOW_HOLD_MS 10U
#define RIDGE_IN_MIN_MS 50U
#define RIDGE_COUNT_COOLDOWN_MS 150U
#define RIDGE_OUT_FALLBACK_CM 26.0f
#define RIDGE_IN_FORCE_EXIT_MS 90U
#define RIDGE_IN_STUCK_RESET_MS 260U

/* 后退时传感器几何关系不同，回波峰谷幅度更小，使用更易触发的阈值 */
#define RIDGE_BWD_IN_THRESHOLD_CM 22.0f
#define RIDGE_BWD_OUT_THRESHOLD_CM 30.0f
#define RIDGE_BWD_LOW_HOLD_MS 5U
#define RIDGE_BWD_IN_MIN_MS 5U
#define RIDGE_BWD_OUT_FALLBACK_CM 22.0f
#define RIDGE_BWD_IN_FORCE_EXIT_MS 5U

//
#define Stable_Less_num 7
#define TURN_YAW_KP 0.25f
#define TURN_YAW_MAX_DELTA 1.0f

#define TURN_RIGHT_DIST_SWITCH_CM 16.0f
#define TURN_RIGHT_DIST_DEADBAND_CM 1.0f

#define TURN_RIGHT_DIST_SWITCH_CM_1 4.2f
#define TURN_RIGHT_DIST_DEADBAND_CM_1 1.3f

#define FORWARD_YAW_KP 0.27f
#define FORWARD_YAW_MAX_DELTA 1.0f


uint32_t mode_start_time = 0;
uint8_t mode = 0;
uint8_t direction_cnt = 0;

uint8_t new_state = 0, servo_state = 0;
static float forward_yaw_delta = 0.0f;

RidgeState ridge_state[4] = {OUT_RIDGE, OUT_RIDGE, OUT_RIDGE, OUT_RIDGE};
uint8_t ridge_low_armed[4] = {0};
uint32_t ridge_low_start_tick[4] = {0};
uint32_t ridge_in_start_tick[4] = {0};
uint32_t ridge_last_count_tick[4] = {0};

static void Reset_Ridge_Detector(uint8_t id)
{
    if (id >= 4U)
        return;

    ridge_state[id] = OUT_RIDGE;
    ridge_low_armed[id] = 0U;
    ridge_low_start_tick[id] = HAL_GetTick();
    ridge_in_start_tick[id] = HAL_GetTick();
}

static float Clamp_Value(float value, float min_val, float max_val)
{
    /* 通用限幅函数，避免控制量越界 */
    if (value < min_val)
        return min_val;
    if (value > max_val)
        return max_val;
    return value;
}

static void Get_Turn_Yaw_Corrected_Speed(float base_speed, float *motor_12_speed, float *motor_34_speed)
{
    /* 转向状态下按 yaw 偏差生成两组轮速 */
    float yaw_delta = ac_yaw * TURN_YAW_KP;
    yaw_delta = Clamp_Value(yaw_delta, -TURN_YAW_MAX_DELTA, TURN_YAW_MAX_DELTA);

    *motor_12_speed = Clamp_Value(base_speed + yaw_delta, 0.0f, DM_MOTOR_V_MAX);
    *motor_34_speed = Clamp_Value(base_speed - yaw_delta, 0.0f, DM_MOTOR_V_MAX);
}

static void Get_Forward_Yaw_Corrected_Speed(float base_speed, float *motor_13_speed, float *motor_24_speed)
{
    /* 1&3 一组、2&4 一组做对称差速；后退时反向应用 yaw 修正 */
    float yaw_delta = forward_yaw_delta;
    if (mode == MODE_BACKWARD)
    {
        yaw_delta = -yaw_delta;
    }

    *motor_13_speed = Clamp_Value(base_speed + yaw_delta, 0.0f, DM_MOTOR_V_MAX);
    *motor_24_speed = Clamp_Value(base_speed - yaw_delta, 0.0f, DM_MOTOR_V_MAX);
}

static void Set_Turn_Right_Servo_By_Dist4(void)
{
    /* 转向阶段根据 dist[4] 调整舵机几何姿态 */
    float d4 = dist[4];
		switch (mode)
	{
		case MODE_TURN_RIGHT:
    if (d4 > (TURN_RIGHT_DIST_SWITCH_CM + TURN_RIGHT_DIST_DEADBAND_CM))
    {
        DS3235_SetAngle(2, 45);
        DS3235_SetAngle(3, 45);

    }
    else if (d4 < (TURN_RIGHT_DIST_SWITCH_CM - TURN_RIGHT_DIST_DEADBAND_CM))
    {
        DS3235_SetAngle(2, 75);
        DS3235_SetAngle(3, 75);
    }
    else
    {
        DS3235_SetAngle(1, -62);
        DS3235_SetAngle(2, 60 );
        DS3235_SetAngle(3, 60);
        DS3235_SetAngle(4, -60);
    }
		break;
		
		case MODE_TURN_LEFT:
    if (d4 > (TURN_RIGHT_DIST_SWITCH_CM + TURN_RIGHT_DIST_DEADBAND_CM))
    {
        DS3235_SetAngle(2, 75);
        DS3235_SetAngle(3, 75);
    }
    else if (d4 < (TURN_RIGHT_DIST_SWITCH_CM - TURN_RIGHT_DIST_DEADBAND_CM))
    {
        DS3235_SetAngle(2, 45);
        DS3235_SetAngle(3, 45);
    }
    else
    {
        DS3235_SetAngle(1, -62);
        DS3235_SetAngle(2, 60 );
        DS3235_SetAngle(3, 60);
        DS3235_SetAngle(4, -60);
    }
		break;

		case MODE_BACKWARD:
        if ((direction_cnt == 5U) && (d4 > 30.0f))
        {
                DS3235_SetAngle(1, -62);
                DS3235_SetAngle(2, 60);
                DS3235_SetAngle(3, 60);
                DS3235_SetAngle(4, -60);
        }
		break;
	}
}
static void Set_Turn_Right_Servo_By_Dist1(void)
{
    /* 前进阶段根据 dist[1] 做贴墙舵机修正 */
    float d4 = dist[3];

    if (	(d4 > (TURN_RIGHT_DIST_SWITCH_CM_1 + TURN_RIGHT_DIST_DEADBAND_CM_1)) && (d4 < 80)	)
    {
        DS3235_SetAngle(1, -10);
        DS3235_SetAngle(4, -10);

    }
    else if (	(d4 < (TURN_RIGHT_DIST_SWITCH_CM_1 - TURN_RIGHT_DIST_DEADBAND_CM_1)) 	)
    {
        DS3235_SetAngle(1, 10);
        DS3235_SetAngle(4, 10);
    }
    else
    {
			DS3235_Angle_Init();
    }
}

void Chassis_Motor_Control(Chassis_Mode mode, float speed)
{
    /* 根据底盘模式统一下发四个轮电机速度指令 */
    float speed_set = speed;

    /* 来自 Potato_Get_Value 的减速标志: 仅左右转时将速度降为 1/5 */
    if ((turn_slow_flag != 0U) &&
        ((mode == MODE_TURN_RIGHT) || (mode == MODE_TURN_LEFT)))
    {
        speed_set *= 0.2f;
    }
	
    float motor_12_speed = speed_set;
    float motor_34_speed = speed_set;

    float motor_13_speed_sp = speed_set;
    float motor_24_speed_sp = speed_set;
    switch (mode)
    {
    case MODE_FORWARD_START:
        /* 前桥舵机通过 dist[1] 贴墙，电机差速只负责 yaw 修正 */
        Get_Forward_Yaw_Corrected_Speed(speed_set, &motor_13_speed_sp, &motor_24_speed_sp);

        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, 0, -speed_1, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, 0, speed_1 , 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, -speed, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, speed , 0, 0, 0);
        osDelay(2);
        break;
    case MODE_TURN_RIGHT:
        Get_Turn_Yaw_Corrected_Speed(speed_set, &motor_12_speed, &motor_34_speed);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, motor_12_speed, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, motor_12_speed, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, -motor_34_speed , 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, -motor_34_speed , 0, 0, 0);
        osDelay(2);
        break;
    case MODE_TURN_LEFT:
        Get_Turn_Yaw_Corrected_Speed(speed_set, &motor_12_speed, &motor_34_speed);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, -motor_34_speed , 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, -motor_34_speed , 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, motor_12_speed, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, motor_12_speed, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_BACKWARD:
        Get_Forward_Yaw_Corrected_Speed(speed_set, &motor_13_speed_sp, &motor_24_speed_sp);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, motor_13_speed_sp , 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, -motor_24_speed_sp, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, motor_13_speed_sp , 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, -motor_24_speed_sp, 0, 0, 0);
        osDelay(2);
        break;
    default:
        break;
    }
}

uint8_t Stable_Less(uint8_t id, float threshold)
{
    /* 连续判定距离小于阈值，抑制单次噪声抖动 */
    if (dist[id] < threshold)
    {
        if (stable_less_cnt[id] < 3)
            stable_less_cnt[id]++;
    }
    else
    {
        stable_less_cnt[id] = 0;
    }

    return (stable_less_cnt[id] >= 3);
}

uint8_t Stable_Greater(uint8_t id, float threshold)
{
    /* 连续判定距离大于阈值，抑制单次噪声抖动 */
    if (dist[id] > threshold)
    {
        if (stable_greater_cnt[id] < 3)
            stable_greater_cnt[id]++;
    }
    else
    {
        stable_greater_cnt[id] = 0;
    }

    return (stable_greater_cnt[id] >= 3);
}

void Update_Ridge(uint8_t id1)
{
    if (id1 >= 4U)
        return;

    float d = ridge_dist[id1];
    if (d <= 0.5f)
    {
        /* 启动初期/异常回波时忽略无效值，避免首个有效垄位被状态机吞掉 */
        ridge_low_armed[id1] = 0;
        return;
    }

    uint32_t now = HAL_GetTick();

    switch (ridge_state[id1])
    {
    case OUT_RIDGE:
        if (d < RIDGE_IN_THRESHOLD_CM)
        {
            if (!ridge_low_armed[id1])
            {
                ridge_low_armed[id1] = 1;
                ridge_low_start_tick[id1] = now;
            }

            if ((now - ridge_low_start_tick[id1] >= RIDGE_LOW_HOLD_MS) &&
                (now - ridge_last_count_tick[id1] >= RIDGE_COUNT_COOLDOWN_MS))
            {
                ridge_state[id1] = IN_RIDGE;
                ridge_in_start_tick[id1] = now;
            }
        }
        else
        {
            ridge_low_armed[id1] = 0;
        }
        break;

    case IN_RIDGE:
    {
        uint32_t in_ms = now - ridge_in_start_tick[id1];
        uint8_t normal_exit = ((d > RIDGE_OUT_THRESHOLD_CM) && (in_ms >= RIDGE_IN_MIN_MS));
        uint8_t fallback_exit = ((d > RIDGE_OUT_FALLBACK_CM) && (in_ms >= RIDGE_IN_FORCE_EXIT_MS));

        if (normal_exit || fallback_exit)
        {
            ridge_state[id1] = OUT_RIDGE;
            ridge_low_armed[id1] = 0;
            ridge_last_count_tick[id1] = now;
            ridge_count++;
        }
        else if (in_ms >= RIDGE_IN_STUCK_RESET_MS)
        {
            /* 传感器在低值区卡住时主动解锁状态机，避免后续垄位被连续漏检 */
            ridge_state[id1] = OUT_RIDGE;
            ridge_low_armed[id1] = 0;
            ridge_last_count_tick[id1] = now;
        }
        break;
    }
    }
}

void Update_Ridge_Backward(uint8_t id)
{
    /* 后退专用入垄统计：降低出垄阈值，避免后退时回弹不够导致不计数 */
    if (id >= 4U)
        return;

    float d = ridge_dist[id];
    if (d <= 0.5f)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    switch (ridge_state[id])
    {
    case OUT_RIDGE:
        if (d < RIDGE_BWD_IN_THRESHOLD_CM)
        {
            if (!ridge_low_armed[id])
            {
                ridge_low_armed[id] = 1;
                ridge_low_start_tick[id] = now;
            }

            if ((now - ridge_low_start_tick[id] >= RIDGE_BWD_LOW_HOLD_MS) &&
                (now - ridge_last_count_tick[id] >= RIDGE_COUNT_COOLDOWN_MS))
            {
                ridge_state[id] = IN_RIDGE;
                ridge_in_start_tick[id] = now;
            }
        }
        else
        {
            ridge_low_armed[id] = 0;
        }
        break;

    case IN_RIDGE:
    {
        uint32_t in_ms = now - ridge_in_start_tick[id];
        uint8_t normal_exit = ((d > RIDGE_BWD_OUT_THRESHOLD_CM) && (in_ms >= RIDGE_BWD_IN_MIN_MS));
        uint8_t fallback_exit = ((in_ms >= RIDGE_BWD_IN_FORCE_EXIT_MS) && (d > RIDGE_BWD_OUT_FALLBACK_CM));

        if (normal_exit || fallback_exit)
        {
            ridge_state[id] = OUT_RIDGE;
            ridge_low_armed[id] = 0;
            ridge_last_count_tick[id] = now;
            ridge_count++;
        }
        break;
    }
    }
}

void Set_Mode(Chassis_Mode new_mode)
{
    /* 切换主流程模式并重置该模式起始时间 */
    mode = new_mode;
    mode_start_time = HAL_GetTick();
}

Chassis_Mode Chassis_GetMode(void)
{
    /* 提供当前模式查询接口（供外部任务使用） */
    return (Chassis_Mode)mode;
}

void Chassis_SetMode(Chassis_Mode new_mode)
{
    /* 提供外部设置模式接口 */
    Set_Mode(new_mode);
}

uint8_t Mode_Timeout(uint32_t ms)
{
    /* 判断当前模式是否已超时 */
    return (HAL_GetTick() - mode_start_time > ms);
}

void Yaw_Correct(void)
{
    /* 计算直行/后退模式下的 yaw 差速修正量 */
    if ((mode == MODE_FORWARD_START) || (mode == MODE_BACKWARD))
    {
        forward_yaw_delta = Clamp_Value(ac_yaw * FORWARD_YAW_KP,
                                        -FORWARD_YAW_MAX_DELTA,
                                        FORWARD_YAW_MAX_DELTA);
    }
    else
    {
        forward_yaw_delta = 0.0f;
    }
}

void Chassis_Control(void)
{
    /* 底盘主控制状态机：融合循迹、转向、后退和抓取联动 */
    static uint8_t cnt_flag = 0;
    static uint8_t cnt_back_flag = 0;
    static uint8_t mode_prev = MODE_END;

    if (mode_prev != mode)
    {
        if (mode == MODE_FORWARD_START)
        {
            /* 每次重新进入前进起始段，重置 0 号入垄检测器，确保首个垄位可被统计 */
            Reset_Ridge_Detector(0);
        }
        mode_prev = mode;
    }

    /* 每个周期先刷新 OpenMV 判定结果 */
    Potato_Get_Value();
    /* 左右转过程中若检测到抓取窗口，先执行抓取流程，再回到原转向流程 */
		Claw_Control();

    Yaw_Correct();
    switch (mode)
    {
        //== == == == = 前进 == == == == =
    case MODE_FORWARD_START:
        /* 与墙距离由舵机函数修正，电机差速仅做 yaw 修正 */
        Set_Turn_Right_Servo_By_Dist1();
        Chassis_Motor_Control(MODE_FORWARD_START, speed);
        Update_Ridge(0);
        if (ridge_count >= 6)
        {
            osDelay(100);
            DM_2325_Stop();
            ridge_count = 0;
            Set_Mode(MODE_TURN_RIGHT);
        }
        break;

        //== == == == = 右转 == == == == =
    case MODE_TURN_RIGHT:
        if (cnt_flag == 0)
        {
            direction_cnt++;
            mode_start_time = HAL_GetTick();
            DM_2325_Stop();
            cnt_flag = 1;
        }

        if (HAL_GetTick() - mode_start_time < 500)
        {
            DS3235_Control(MODE_TURN, 60);
        }
        else
        {
            Set_Turn_Right_Servo_By_Dist4();
        }
        if (HAL_GetTick() - mode_start_time < 500)
        {
            break;
        }
        Chassis_Motor_Control(MODE_TURN_RIGHT, speed);
        if (HAL_GetTick() - mode_start_time < 1000)
        {
            break;
        }
        if (Stable_Less(0, Stable_Less_num) && Stable_Less(2, Stable_Less_num))
        {
            DM_2325_Stop();
            cnt_back_flag = 0;
            Set_Mode(MODE_BACKWARD);
        }

        break;

        //== == == == = 左转 == == == == =
    case MODE_TURN_LEFT:
        if (cnt_flag == 1)
        {
            direction_cnt++;
            mode_start_time = HAL_GetTick();
            DM_2325_Stop();
            cnt_flag = 0;
        }

        if (HAL_GetTick() - mode_start_time < 500)
        {
            DS3235_Control(MODE_TURN, 60);
        }
        else
        {
            Set_Turn_Right_Servo_By_Dist4();
        }
        if (HAL_GetTick() - mode_start_time < 500)
        {
            break;
        }
				
        Chassis_Motor_Control(MODE_TURN_LEFT, speed);
        if (HAL_GetTick() - mode_start_time < 1000)
        {
            break;
        }
        if (Stable_Less(1, Stable_Less_num) && Stable_Less(3, Stable_Less_num))
        {
            DM_2325_Stop();
            cnt_back_flag = 0;
            Set_Mode(MODE_BACKWARD);
        }

        break;
        //== == == == = 后退 == == == == =
    case MODE_BACKWARD:
        if (cnt_back_flag == 0)
        {
            mode_start_time = HAL_GetTick();
            DM_2325_Stop();
            cnt_back_flag = 1;
        }
        DS3235_Control(MODE_FORWARD, 0);
        if (HAL_GetTick() - mode_start_time < 500)
        {
            break;
        }

        if (direction_cnt == 5U)
        {
            Set_Turn_Right_Servo_By_Dist4();
        }

        Chassis_Motor_Control(MODE_BACKWARD, speed);
        if (direction_cnt < 5 && direction_cnt % 2 != 0)
        {
            Update_Ridge(1);
            if (ridge_count >= 1)
            {
                osDelay(400);
                DM_2325_Stop();
                ridge_count = 0;
                Set_Mode(MODE_TURN_LEFT);
            }
        }
        else if (direction_cnt < 5 && direction_cnt % 2 == 0)
        {
            Update_Ridge(0);
            if (ridge_count >= 1)
            {
                osDelay(400);
                DM_2325_Stop();
                ridge_count = 0;
                Set_Mode(MODE_TURN_RIGHT); 
            }
        }
        else if (direction_cnt == 5)
        {
            if (Stable_Less(0, 10) && Stable_Less(2, 10))
            {
                Set_Mode(MODE_TURN_LEFT);
            }
        }
        else if (direction_cnt == 6)
        {
            if (Stable_Less(1, 6) && Stable_Less(3, 6))
            {
                osDelay(4500);
                DM_2325_Disable();
            }
        }
        break;
    }
}

void Chassis_Task(void *argument);
osThreadId_t Chassis_TaskHandle;

const osThreadAttr_t Chassis_Task_attributes = {
    .name = "Chassis_Task",
    .stack_size = 1024,
    .priority = (osPriority_t)osPriorityNormal1,
};

void Chassis_Task_Init(void)
{
    /* 创建底盘任务并初始化舵机输出 */
    Chassis_TaskHandle = osThreadNew(Chassis_Task, NULL, &Chassis_Task_attributes);
    DS3235_Angle_Init();
}

void Chassis_Task(void *argument)
{
    /* 底盘线程循环 */
    for (;;)
    {
        Chassis_Control();
			

        osDelay(1);
    }
}
