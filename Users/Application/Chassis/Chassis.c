#include "Chassis.h"
#include "math.h"
#include "cmsis_os2.h"
#include "DS3235.h"
#include "bsp_can.h"
#include "math.h"
#include "HWT101CT.h"
#include "hcsr04.h"

float speed = 4.0f;

uint8_t mode_enum = 0;

/*
1 2     2  3
3 4     0  1
*/

extern CAN_TxFrame_TypeDef CAN1_TxFrame; // 声明全局CAN发送帧

uint8_t ridge_count = 0;
uint8_t stable_cnt[4] = {0};

uint32_t mode_start_time = 0;
uint8_t mode = 0;
uint8_t direction_cnt = 0;

uint8_t new_state = 0, servo_state = 0;

RidgeState chassis_ridge_state = OUT_RIDGE;

void Chassis_Motor_Control(Chassis_Mode mode, float speed)
{
    float speed_set = 7.5;
    switch (mode)
    {
    case MODE_FORWARD_START:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, 0, speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, speed_set, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_TURN_RIGHT:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, speed_set, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_TURN_LEFT:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_BACKWARD:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        break;
    default:
        break;
    }
}

uint8_t Stable_Less(uint8_t id, float threshold)
{
    if (dist[id] < threshold)
    {
        if (stable_cnt[id] < 3)
            stable_cnt[id]++;
    }
    else
    {
        stable_cnt[id] = 0;
    }

    return (stable_cnt[id] >= 3);
}

uint8_t Stable_Greater(uint8_t id, float threshold)
{
    if (dist[id] > threshold)
    {
        if (stable_cnt[id] < 3)
            stable_cnt[id]++;
    }
    else
    {
        stable_cnt[id] = 0;
    }

    return (stable_cnt[id] >= 3);
}

void Update_Ridge(uint8_t id)
{
    switch (chassis_ridge_state)
    {
    case OUT_RIDGE:
        if (Stable_Less(id, 20))
            chassis_ridge_state = IN_RIDGE;
        break;

    case IN_RIDGE:
        if (Stable_Greater(id, 70))
        {
            chassis_ridge_state = OUT_RIDGE;
            ridge_count++;
        }
        break;
    }
}

void Set_Mode(Chassis_Mode new_mode)
{
    mode = new_mode;
    mode_start_time = HAL_GetTick();
}

uint8_t Mode_Timeout(uint32_t ms)
{
    return (HAL_GetTick() - mode_start_time > ms);
}

void Yaw_Correct(void)
{
    if (dist[0] > 6)
    {
        new_state = SERVO_RIGHT;
    }
    else if (dist[2] < 4)
    {
        new_state = SERVO_LEFT;
    }
    else
    {
        new_state = SERVO_INIT;
    }

    /* ---------- IMU航向修正 ---------- */
    if (ac_yaw > 1.5f)
    {
        new_state = SERVO_YAW_LEFT;
    }
    else if (ac_yaw < -1.5f)
    {
        new_state = SERVO_YAW_RIGHT;
    }
    else if (ac_yaw < 0.5f || ac_yaw > -0.5f)
    {
        new_state = SERVO_INIT;
    }
    servo_state = new_state;
    switch (servo_state)
    {
    case SERVO_INIT:
        DS3235_Angle_Init();
        break;
    case SERVO_LEFT:
        DS3235_SetAngle(1, 10);
        break;
    case SERVO_RIGHT:
        DS3235_SetAngle(2, 10);
        break;
    case SERVO_YAW_LEFT:
        DS3235_SetAngle(1, 10);
        break;
    case SERVO_YAW_RIGHT:
        DS3235_SetAngle(2, 10);
        break;
    }
}

void Chassis_Control(void)
{
    static uint8_t cnt_flag = 0;
    static uint8_t cnt_back_flag = 0;
    value();
    switch (mode)
    {
    //== == == == = 前进 == == == == =
                                       case MODE_FORWARD_START:
        Chassis_Motor_Control(MODE_FORWARD_START, speed);
        Update_Ridge(1);

        if (ridge_count >= 5)
        {
            osDelay(550);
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

        DS3235_Control(MODE_TURN, 85);
        if (HAL_GetTick() - mode_start_time < 500)
        {
            break;
        }
        Chassis_Motor_Control(MODE_TURN_RIGHT, speed);
        if (HAL_GetTick() - mode_start_time < 1000)
        {
            break;
        }
        if (Stable_Less(1, 11) && Stable_Less(3, 11))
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

        DS3235_Control(MODE_TURN, 85);
        if (HAL_GetTick() - mode_start_time < 500)
        {
            break;
        }
        Chassis_Motor_Control(MODE_TURN_LEFT, speed);
        if (HAL_GetTick() - mode_start_time < 1000)
        {
            break;
        }
        if (Stable_Less(0, 11) && Stable_Less(2, 11))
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

        Chassis_Motor_Control(MODE_BACKWARD, speed);
        if (direction_cnt < 5 && direction_cnt % 2 != 0)
        {
            Update_Ridge(0);
            while (ridge_count >= 1)
            {
                osDelay(250);
                DM_2325_Stop();
                ridge_count = 0;
                Set_Mode(MODE_TURN_LEFT);
            }
        }
        else if (direction_cnt < 5 && direction_cnt % 2 == 0)
        {
            Update_Ridge(1);
            while (ridge_count >= 1)
            {
                osDelay(250);
                DM_2325_Stop();
                ridge_count = 0;
                Set_Mode(MODE_TURN_RIGHT);
            }
        }
        else if (direction_cnt == 5)
        {
            while (Stable_Less(1, 11) && Stable_Less(3, 11))
            {
                DM_2325_Stop();
                DS3235_Control(MODE_TURN, 85);
                osDelay(600);
                Chassis_Motor_Control(MODE_TURN_LEFT, speed);
                direction_cnt = 6;
            }
        }
        else if (direction_cnt == 6)
        {
            if (Stable_Less(1, 9) && Stable_Less(3, 9))
            {
                DM_2325_Stop();
                Set_Mode(MODE_BACKWARD);
            }
            if (Stable_Less(1, 20) && Stable_Less(3, 20) && Stable_Less(0, 20) && Stable_Less(2, 20))
            {
                DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_1.CANFrameInfo.CAN_ID, Motor_Disable);
                HAL_Delay(2);
                DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_2.CANFrameInfo.CAN_ID, Motor_Disable);
                HAL_Delay(2);
                DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_3.CANFrameInfo.CAN_ID, Motor_Disable);
                HAL_Delay(2);
                DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_4.CANFrameInfo.CAN_ID, Motor_Disable);
                HAL_Delay(2);
            }
        }

        break;
    }
}

void Chassis_Task(void *argument);
osThreadId_t Chassis_TaskHandle;

const osThreadAttr_t Chassis_Task_attributes = {
    .name = "Chassis_Task",
    .stack_size = 512,
    .priority = (osPriority_t)osPriorityNormal1,
};

void Chassis_Task_Init(void)
{
    Chassis_TaskHandle = osThreadNew(Chassis_Task, NULL, &Chassis_Task_attributes);
    DS3235_Angle_Init();
}

void Chassis_Task(void *argument)
{
    for (;;)
    {

        Chassis_Control();
        osDelay(1);
    }
}
