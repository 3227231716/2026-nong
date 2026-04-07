#include "dm_motor.h"
#include "bsp_can.h"
#include "can.h"
#include "cmsis_os.h"
#include <string.h>

/* 定义DM_2325电机实例（单个电机，ID=0x01，Master_ID=0x00） */
DM_Motor_Info_Typedef DM_2325_Motor_1 = {
    .CANFrameInfo = {
        .CAN_ID = 0x01,
        .Master_ID = 0x11,
    },
};
DM_Motor_Info_Typedef DM_2325_Motor_2 = {
    .CANFrameInfo = {
        .CAN_ID = 0x02,
        .Master_ID = 0x12,
    },
};
DM_Motor_Info_Typedef DM_2325_Motor_3 = {
    .CANFrameInfo = {
        .CAN_ID = 0x03,
        .Master_ID = 0x13,
    },
};
DM_Motor_Info_Typedef DM_2325_Motor_4 = {
    .CANFrameInfo = {
        .CAN_ID = 0x04,
        .Master_ID = 0x14,
    },
};
DM_Motor_Info_Typedef DM_2325_Motor_5 = {
    .CANFrameInfo = {
        .CAN_ID = 0x05,
        .Master_ID = 0x15,
    },
};

/* 私有函数：整型转浮点 */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/* 私有函数：浮点转整型 */
static int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if (x_float > x_max)
        x_float = x_max;
    if (x_float < x_min)
        x_float = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

/**
 * @brief 发送电机使能/失能等命令
 * @param TxFrame   CAN发送帧指针
 * @param CAN_ID    目标电机的CAN_ID
 * @param CMD       命令（见DM_Motor_CMD_e）
 */
void DM_Motor_Command(CAN_TxFrame_TypeDef *TxFrame, uint16_t CAN_ID, uint8_t CMD)
{
    // 配置CAN帧头
    TxFrame->Header.StdId = CAN_ID;
    TxFrame->Header.IDE = CAN_ID_STD;
    TxFrame->Header.RTR = CAN_RTR_DATA;
    TxFrame->Header.DLC = 8;
    TxFrame->Header.TransmitGlobalTime = DISABLE;

    // 填充数据（前7字节全0xFF）
    for (int i = 0; i < 7; i++)
    {
        TxFrame->Data[i] = 0xFF;
    }

    switch (CMD)
    {
    case Motor_Enable:
        TxFrame->Data[7] = 0xFC;
        break;
    case Motor_Disable:
        TxFrame->Data[7] = 0xFD;
        break;
    case Motor_Save_Zero_Position:
        TxFrame->Data[7] = 0xFE;
        break;
    case Motor_Clear_Error:
        TxFrame->Data[7] = 0xFB;
        break;
    default:
        return; // 未知命令，不发送
    }

    // 发送CAN报文（经典CAN）
    HAL_CAN_AddTxMessage(TxFrame->hcan, &TxFrame->Header, TxFrame->Data, NULL);
}

/**
 * @brief 电机数据更新函数（从接收到的反馈帧解析）
 * @param Data      接收到的8字节数据
 * @param DM_Motor  目标电机结构体指针
 */
void DM_Motor_Info_Update(uint8_t *Data, DM_Motor_Info_Typedef *DM_Motor)
{
    DM_Motor->ID = Data[0] & 0x0F;
    DM_Motor->Data.State = Data[0] >> 4;

    DM_Motor->Data.Position_Int = (uint16_t)((Data[1] << 8) | Data[2]);
    DM_Motor->Data.Velocity_Int = (uint16_t)((Data[3] << 4) | (Data[4] >> 4));
    DM_Motor->Data.Torque_Int = (uint16_t)(((Data[4] & 0x0F) << 8) | Data[5]);

    DM_Motor->Data.Position = uint_to_float(DM_Motor->Data.Position_Int,
                                            -DM_MOTOR_P_MAX, DM_MOTOR_P_MAX, 16);
    DM_Motor->Data.Velocity = uint_to_float(DM_Motor->Data.Velocity_Int,
                                            -DM_MOTOR_V_MAX, DM_MOTOR_V_MAX, 12);
    DM_Motor->Data.Torque = uint_to_float(DM_Motor->Data.Torque_Int,
                                          -DM_MOTOR_T_MAX, DM_MOTOR_T_MAX, 12);

    DM_Motor->Data.Temperature_MOS = (float)Data[6];
    DM_Motor->Data.Temperature_Rotor = (float)Data[7];
}

/**
 * @brief 发送电机控制指令（支持三种模式）
 * @param TxFrame   CAN发送帧指针
 * @param DM_Motor  目标电机结构体指针
 * @param Mode      模式（MIT/位置速度/速度）
 * @param Position  期望位置（MIT模式有效）
 * @param Velocity  期望速度
 * @param KP        比例系数（MIT模式有效）
 * @param KD        微分系数（MIT模式有效）
 * @param Torque    期望扭矩（MIT模式有效）
 */
void DM_Motor_CAN_TxMessage(CAN_TxFrame_TypeDef *TxFrame, DM_Motor_Info_Typedef *DM_Motor,
                            uint8_t Mode, float Position, float Velocity,
                            float KP, float KD, float Torque)
{
    // 模式合法性检查
    if (Mode > Velocity_Mode || Mode < MIT_Mode)
        Mode = MIT_Mode;

    // 统一设置CAN帧头的基本属性
    TxFrame->Header.IDE = CAN_ID_STD;
    TxFrame->Header.RTR = CAN_RTR_DATA;
    TxFrame->Header.DLC = 8;
    TxFrame->Header.TransmitGlobalTime = DISABLE;

    if (Mode == MIT_Mode)
    {
        uint16_t Position_Tmp, Velocity_Tmp, Torque_Tmp, KP_Tmp, KD_Tmp;

        // 浮点转整型
        Position_Tmp = float_to_uint(Position, -DM_MOTOR_P_MAX, DM_MOTOR_P_MAX, 16);
        Velocity_Tmp = float_to_uint(Velocity, -DM_MOTOR_V_MAX, DM_MOTOR_V_MAX, 12);
        Torque_Tmp = float_to_uint(Torque, -DM_MOTOR_T_MAX, DM_MOTOR_T_MAX, 12);
        KP_Tmp = float_to_uint(KP, 0, 500, 12);
        KD_Tmp = float_to_uint(KD, 0, 5, 12);

        // 设置CAN ID
        TxFrame->Header.StdId = DM_Motor->CANFrameInfo.CAN_ID;

        // 填充数据
        TxFrame->Data[0] = (uint8_t)(Position_Tmp >> 8);
        TxFrame->Data[1] = (uint8_t)(Position_Tmp);
        TxFrame->Data[2] = (uint8_t)(Velocity_Tmp >> 4);
        TxFrame->Data[3] = (uint8_t)((Velocity_Tmp & 0x0F) << 4) | (KP_Tmp >> 8);
        TxFrame->Data[4] = (uint8_t)(KP_Tmp);
        TxFrame->Data[5] = (uint8_t)(KD_Tmp >> 4);
        TxFrame->Data[6] = (uint8_t)((KD_Tmp & 0x0F) << 4) | (Torque_Tmp >> 8);
        TxFrame->Data[7] = (uint8_t)(Torque_Tmp);
    }
    else if (Mode == Position_Velocity_Mode)
    {
        // 位置速度模式：ID = CAN_ID + 0x100，数据为浮点位置和速度（小端）
        TxFrame->Header.StdId = DM_Motor->CANFrameInfo.CAN_ID + 0x100;

        // 将浮点数按字节复制到Data（低位在前，小端模式）
        uint8_t *p_pos = (uint8_t *)&Position;
        uint8_t *p_vel = (uint8_t *)&Velocity;
        for (int i = 0; i < 4; i++)
        {
            TxFrame->Data[i] = p_pos[i];
            TxFrame->Data[i + 4] = p_vel[i];
        }
    }
    else if (Mode == Velocity_Mode)
    {
        // 速度模式：ID = CAN_ID + 0x200，数据前4字节为速度浮点，后4字节为0
        TxFrame->Header.StdId = DM_Motor->CANFrameInfo.CAN_ID + 0x200;

        uint8_t *p_vel = (uint8_t *)&Velocity;
        for (int i = 0; i < 4; i++)
        {
            TxFrame->Data[i] = p_vel[i];
        }
        // 后4字节清零
        TxFrame->Data[4] = 0;
        TxFrame->Data[5] = 0;
        TxFrame->Data[6] = 0;
        TxFrame->Data[7] = 0;
    }

    // 发送CAN报文
    HAL_CAN_AddTxMessage(TxFrame->hcan, &TxFrame->Header, TxFrame->Data, NULL);
}

void DM_2325_Init(void)
{
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_1.CANFrameInfo.CAN_ID, Motor_Enable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_2.CANFrameInfo.CAN_ID, Motor_Enable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_3.CANFrameInfo.CAN_ID, Motor_Enable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_4.CANFrameInfo.CAN_ID, Motor_Enable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_5.CANFrameInfo.CAN_ID, Motor_Enable);
    HAL_Delay(2);
}

void DM_2325_Stop(void)
{
    DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_1, Velocity_Mode, 0, 0, 0, 0, 0);
    osDelay(2);
    DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_2, Velocity_Mode, 0, 0, 0, 0, 0);
    osDelay(2);
    DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_3, Velocity_Mode, 0, 0, 0, 0, 0);
    osDelay(2);
    DM_Motor_CAN_TxMessage(&CAN1_TxFrame, &DM_2325_Motor_4, Velocity_Mode, 0, 0, 0, 0, 0);
    osDelay(2);
}

void DM_2325_Disable(void)
{
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_1.CANFrameInfo.CAN_ID, Motor_Disable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_2.CANFrameInfo.CAN_ID, Motor_Disable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_3.CANFrameInfo.CAN_ID, Motor_Disable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_4.CANFrameInfo.CAN_ID, Motor_Disable);
    HAL_Delay(2);
    DM_Motor_Command(&CAN1_TxFrame, DM_2325_Motor_5.CANFrameInfo.CAN_ID, Motor_Disable);
    HAL_Delay(2);
}
