#ifndef __DM_MOTOR_H__
#define __DM_MOTOR_H__

#include "bsp_can.h"
#include "can.h"

#define DM_MOTOR_P_MAX       12.5f    // 位置最大值
#define DM_MOTOR_V_MAX       200.0f   // 速度最大值
#define DM_MOTOR_T_MAX       10.0f    // 扭矩最大值
#define DM_MOTOR_CHASSIS_NUM 4        // 底盘电机数量

/* 电机反馈数据结构体 */
typedef struct {
    uint8_t State;
    int16_t Position_Int;
    int16_t Velocity_Int;
    int16_t Torque_Int;
    float Temperature_MOS;
    float Temperature_Rotor;
    float Position;
    float Velocity;
    float Torque;
} DM_Motor_Data_Typedef;

/* 电机控制参数结构体（用于调试或外部给定） */
typedef struct {
    float KP;
    float KD;
    float Position;
    float Velocity;
    float Torque;
} DM_Motor_Control_Typedef;

/* CAN通信信息结构体（包含CAN ID和Master ID） */
typedef struct {
    uint16_t CAN_ID;
    uint16_t Master_ID;
    // 可扩展队列等（若使用RTOS）
} Motor_CANFrameInfo_typedef;

/* 电机主信息结构体 */
typedef struct {
    uint16_t ID;                            // 电机ID（从反馈中获取）
    Motor_CANFrameInfo_typedef CANFrameInfo;
    DM_Motor_Data_Typedef Data;
} DM_Motor_Info_Typedef;

/* 电机控制模式枚举 */
typedef enum {
    MIT_Mode,
    Position_Velocity_Mode,
    Velocity_Mode,
    DM_Motor_Mode_Type_Num,
} DM_Motor_Mode_e;

/* 电机命令枚举（使能、失能等） */
typedef enum {
    Motor_Enable,
    Motor_Disable,
    Motor_Save_Zero_Position,
    Motor_Clear_Error,
    DM_Motor_CMD_Type_Num,
} DM_Motor_CMD_e;

/* 全局变量声明 */
extern DM_Motor_Info_Typedef DM_2325_Motor_1;              
extern DM_Motor_Info_Typedef DM_2325_Motor_2;               
extern DM_Motor_Info_Typedef DM_2325_Motor_3;               
extern DM_Motor_Info_Typedef DM_2325_Motor_4;               

extern DM_Motor_Info_Typedef DM_Chassis_2325[DM_MOTOR_CHASSIS_NUM]; // 多个电机数组（可选）
extern CAN_TxFrame_TypeDef CAN1_TxFrame;                   // CAN发送帧实例

/* 函数声明 */
void DM_Motor_Info_Update(uint8_t *Data, DM_Motor_Info_Typedef *DM_Motor);
void DM_Motor_Command(CAN_TxFrame_TypeDef *TxFrame, uint16_t CAN_ID, uint8_t CMD);
void DM_Motor_CAN_TxMessage(CAN_TxFrame_TypeDef *TxFrame, DM_Motor_Info_Typedef *DM_Motor,
                            uint8_t Mode, float Position, float Velocity,
                            float KP, float KD, float Torque);
void DM_2325_Stop(void);
void DM_2325_Init(void);

#endif
