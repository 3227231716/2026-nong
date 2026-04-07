#include "Chassis.h"
#include "math.h"
#include "cmsis_os2.h"
#include "DS3235.h"
#include "bsp_can.h"
#include "math.h"
#include "HWT101CT.h"
#include "hcsr04.h"

float speed = 7.5f;

uint8_t mode_enum = 0;

/*
1 2     2  3
3 4     0  1
*/

extern CAN_TxFrame_TypeDef CAN1_TxFrame; // 声明全局CAN发送帧

uint8_t ridge_count = 0;
uint8_t stable_less_cnt[4] = {0};
uint8_t stable_greater_cnt[4] = {0};

#define RIDGE_IN_THRESHOLD_CM 20.0f
#define RIDGE_OUT_THRESHOLD_CM 70.0f
#define RIDGE_LOW_HOLD_MS 80U
#define RIDGE_IN_MIN_MS 120U
#define RIDGE_COUNT_COOLDOWN_MS 250U

#define YAW_ENTER_THRESHOLD_DEG 0.5f
#define YAW_EXIT_THRESHOLD_DEG 0.2f

uint32_t mode_start_time = 0;
uint8_t mode = 0;
uint8_t direction_cnt = 0;

uint8_t new_state = 0, servo_state = 0;

RidgeState ridge_state[4] = {OUT_RIDGE, OUT_RIDGE, OUT_RIDGE, OUT_RIDGE};
uint8_t ridge_low_armed[4] = {0};
uint32_t ridge_low_start_tick[4] = {0};
uint32_t ridge_in_start_tick[4] = {0};
uint32_t ridge_last_count_tick[4] = {0};

void Chassis_Motor_Control(Chassis_Mode mode, float speed)
{
    float speed_set = speed;
    switch (mode)
    {
    case MODE_FORWARD_START:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, 0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_TURN_RIGHT:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_TURN_LEFT:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, -speed_set, 0, 0, 0);
        osDelay(2);
        break;
    case MODE_BACKWARD:
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, -0, speed_set + 0.1f, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, -0, -speed_set, 0, 0, 0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, speed_set + 0.1f, 0, 0, 0);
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

void Update_Ridge(uint8_t id)
{
    uint32_t now = HAL_GetTick();

    switch (ridge_state[id])
    {
    case OUT_RIDGE:
        if (dist[id] < RIDGE_IN_THRESHOLD_CM)
        {
            if (!ridge_low_armed[id])
            {
                ridge_low_armed[id] = 1;
                ridge_low_start_tick[id] = now;
            }

            if ((now - ridge_low_start_tick[id] >= RIDGE_LOW_HOLD_MS) &&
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
        if ((dist[id] > RIDGE_OUT_THRESHOLD_CM) && (now - ridge_in_start_tick[id] >= RIDGE_IN_MIN_MS))
        {
            ridge_state[id] = OUT_RIDGE;
            ridge_low_armed[id] = 0;
            ridge_last_count_tick[id] = now;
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
    static uint8_t last_cmd_state = SERVO_INIT;

    /* 滞回判断，避免ac_yaw在阈值附近抖动导致频繁切换 */
    if (last_cmd_state == SERVO_YAW_LEFT)
    {
        new_state = (ac_yaw >= YAW_EXIT_THRESHOLD_DEG) ? SERVO_YAW_LEFT : SERVO_INIT;
    }
    else if (last_cmd_state == SERVO_YAW_RIGHT)
    {
        new_state = (ac_yaw <= -YAW_EXIT_THRESHOLD_DEG) ? SERVO_YAW_RIGHT : SERVO_INIT;
    }
    else
    {
        if (ac_yaw > YAW_ENTER_THRESHOLD_DEG)
            new_state = SERVO_YAW_LEFT;
        else if (ac_yaw < -YAW_ENTER_THRESHOLD_DEG)
            new_state = SERVO_YAW_RIGHT;
        else
            new_state = SERVO_INIT;
    }

    servo_state = new_state;
    if (servo_state == last_cmd_state)
    {
        return;
    }

    last_cmd_state = servo_state;

    switch (servo_state)
    {
    case SERVO_INIT:
        /* 运行时回中只改目标角，禁止再次调用带1s延时的初始化函数 */
        DS3235_SetAngle(1, 0);
        DS3235_SetAngle(2, 0);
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
    Yaw_Correct();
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
        if (Stable_Less(1, 6) && Stable_Less(3, 6))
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
        if (Stable_Less(0, 6) && Stable_Less(2, 6))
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
            if (ridge_count >= 1)
            {
                osDelay(325);
                DM_2325_Stop();
                ridge_count = 0;
                Set_Mode(MODE_TURN_LEFT);
            }
        }
        else if (direction_cnt < 5 && direction_cnt % 2 == 0)
        {
            Update_Ridge(1);
            if (ridge_count >= 1)
            {
                osDelay(325);
                DM_2325_Stop();
                ridge_count = 0;
                Set_Mode(MODE_TURN_RIGHT);
            }
        }
        else if (direction_cnt == 5)
        {
            if (Stable_Less(1, 6) && Stable_Less(3, 6))
            {
                Set_Mode(MODE_TURN_LEFT);
            }
        }
        else if (direction_cnt == 6)
        {
            if (Stable_Less(0, 6) && Stable_Less(2, 6))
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
