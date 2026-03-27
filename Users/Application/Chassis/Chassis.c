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
        if (Stable_Greater(id, 50))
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
    current_phase = PHASE_INIT; // 核心：重置子状态
    ridge_count = 0;            // 顺手清空计步器
    DM_2325_Stop();             // 切换状态前强制刹车,防止乱窜
}


uint8_t Mode_Timeout(uint32_t ms)
{
    return (HAL_GetTick() - mode_start_time > ms);
}

void Chassis_Control(void)
{
    value(); // 更新传感器数据

    switch (mode)
    {
    case MODE_FORWARD_START:
        if (current_phase == PHASE_INIT) {
            Chassis_Motor_Control(MODE_FORWARD_START, speed);
            current_phase = PHASE_RUNNING;
        } 
        else if (current_phase == PHASE_RUNNING) {
            Update_Ridge(1);
            if (ridge_count >= 5) {
                
                mode_start_time = HAL_GetTick(); // 记录准备延时的时间
                current_phase = PHASE_DELAY_STOP;
            }
        } 
        else if (current_phase == PHASE_DELAY_STOP) {
            if (Mode_Timeout(750)) { // 完美替代 osDelay(550)
								DM_2325_Stop();
                Set_Mode(MODE_TURN_RIGHT);
            }
        }
        break;

    case MODE_TURN_RIGHT:
    case MODE_TURN_LEFT:
    {
        Chassis_Mode target_dir = (mode == MODE_TURN_RIGHT) ? MODE_TURN_RIGHT : MODE_TURN_LEFT;
        uint8_t sensor_a = (mode == MODE_TURN_RIGHT) ? 1 : 0;
        uint8_t sensor_b = (mode == MODE_TURN_RIGHT) ? 3 : 2;

        if (current_phase == PHASE_INIT) {
            direction_cnt++;
            DS3235_Control(MODE_TURN, 85);
            mode_start_time = HAL_GetTick();
            current_phase = PHASE_WAIT_SERVO;
        } 
        else if (current_phase == PHASE_WAIT_SERVO) {
            if (Mode_Timeout(500)) {
                Chassis_Motor_Control(target_dir, speed);
                mode_start_time = HAL_GetTick(); // 重新计时,用于电机启动缓冲
                current_phase = PHASE_RUNNING;
            }
        } 
        else if (current_phase == PHASE_RUNNING) {
            // 等待电机跑满 500ms (因为上面是500,你原来逻辑是1000,差值就是500) 后再检测传感器
            if (Mode_Timeout(500)) {
                if (Stable_Less(sensor_a, 8) && Stable_Less(sensor_b, 8)) {
                    Set_Mode(MODE_BACKWARD);
                }
            }
        }
        break;
    }

    case MODE_BACKWARD:
        if (current_phase == PHASE_INIT) {
            DS3235_Control(MODE_FORWARD, 0);
            mode_start_time = HAL_GetTick();
            current_phase = PHASE_WAIT_SERVO;
        } 
        else if (current_phase == PHASE_WAIT_SERVO) {
            if (Mode_Timeout(500)) {
                Chassis_Motor_Control(MODE_BACKWARD, speed);
                current_phase = PHASE_RUNNING;
            }
        } 
        else if (current_phase == PHASE_RUNNING) {
            // 正常倒车巡线检测
            if (direction_cnt < 5) {
                uint8_t sensor_id = (direction_cnt % 2 != 0) ? 0 : 1;
                Update_Ridge(sensor_id);
                if (ridge_count >= 1) {
                
                    mode_start_time = HAL_GetTick();
                    current_phase = PHASE_DELAY_STOP; // 进入倒车延时阶段
                }
            } 
            else if (direction_cnt == 5) {
                if (Stable_Less(1, 8) && Stable_Less(3, 8)) {
                    DM_2325_Stop();
                    DS3235_Control(MODE_TURN, 85);
                    mode_start_time = HAL_GetTick();
                    current_phase = PHASE_DELAY_STOP; // 复用延时阶段处理 600ms 等待
                }
            } 
            else if (direction_cnt == 6) {
                if (Stable_Less(0, 9) && Stable_Less(2, 9)) {
                    Set_Mode(MODE_BACKWARD); // 重新触发后退初始化
                }
                if (Stable_Less(1, 20) && Stable_Less(3, 20) && Stable_Less(0, 20) && Stable_Less(2, 20)) {
                    // 四路触发,彻底锁死电机
                    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_1.CANFrameInfo.CAN_ID, Motor_Disable);
                    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_2.CANFrameInfo.CAN_ID, Motor_Disable);
                    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_3.CANFrameInfo.CAN_ID, Motor_Disable);
                    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_4.CANFrameInfo.CAN_ID, Motor_Disable);
                    current_phase = 99; // 挂起状态机
                }
            }
        } 
        else if (current_phase == PHASE_DELAY_STOP) {
            // 处理倒车过程中的各种非阻塞延时
            if (direction_cnt < 5) {
                if (Mode_Timeout(300)) { // 替代原来的 osDelay(250)
										DM_2325_Stop();
                    Set_Mode((direction_cnt % 2 != 0) ? MODE_TURN_LEFT : MODE_TURN_RIGHT);
                }
            } 
            else if (direction_cnt == 5) {
                if (Mode_Timeout(600)) { // 替代原来的 osDelay(600)
                    Chassis_Motor_Control(MODE_TURN_LEFT, speed);
                    direction_cnt = 6;
                    current_phase = PHASE_RUNNING; // 切回运行状态检测停止条件
                }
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
