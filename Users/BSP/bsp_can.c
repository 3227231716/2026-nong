/**
  ***********************************************************************************************************
  * @file           : bsp_can.c
  * @brief          : can通信BSP源文件（经典CAN版，适配STM32F4）
  ***********************************************************************************************************
  * @attention
  * 通过BSP_CAN_Init函数初始化CAN1，配置过滤器为掩码模式接收所有标准帧，启用FIFO0中断。
  * 使用can_send_msg（或直接调用HAL_CAN_AddTxMessage）发送报文。
  * 在HAL_CAN_RxFifo0MsgPendingCallback中接收数据并交由电机处理函数。
  ***********************************************************************************************************
  */

#include "bsp_can.h"
#include "cmsis_os.h"
#include "string.h"
#include "dm_motor.h"
#include "can.h"

/* 全局CAN接收帧实例（用于存储接收到的数据） */
CAN_RxFrame_TypeDef CAN1_RxFrame = {
    .hcan = &hcan1,
};

/* 全局CAN发送帧实例（可被多个模块使用） */
CAN_TxFrame_TypeDef CAN1_TxFrame = {
    .hcan = &hcan1,
    .Header.IDE = CAN_ID_STD,       // 标准帧
    .Header.RTR = CAN_RTR_DATA,      // 数据帧
    .Header.DLC = 8,                 // 默认数据长度8
    .Header.TransmitGlobalTime = DISABLE,
};


/**
  * @brief CAN1初始化函数（经典CAN）
  *        配置过滤器接收所有标准帧到FIFO0，启动CAN并激活接收中断
  */
void BSP_CAN_Init(void)
{
    CAN_FilterTypeDef can_filter_config;

    // 配置过滤器0：掩码模式，接收所有标准ID
    can_filter_config.FilterBank = 0;                 // 使用过滤器组0
    can_filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_config.FilterIdHigh = 0x0000;          // 不关心具体ID
    can_filter_config.FilterIdLow = 0x0000;
    can_filter_config.FilterMaskIdHigh = 0x0000;      // 掩码全0，接收所有ID
    can_filter_config.FilterMaskIdLow = 0x0000;
    can_filter_config.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    can_filter_config.FilterActivation = ENABLE;
    can_filter_config.SlaveStartFilterBank = 0;       // 不使用CAN2，设置为0

    if (HAL_CAN_ConfigFilter(&hcan1, &can_filter_config) != HAL_OK)
    {
        Error_Handler();
    }

    // 启动CAN
    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }

    // 激活FIFO0消息挂起中断（有新消息时触发回调）
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief 自定义接收数据处理函数（将ID和数据传递给电机模块）
  * @param StdId 标准帧ID
  * @param Data  数据指针
  */

static void CAN1_RxFifo0RxHandler(uint32_t StdId, uint8_t *Data)
{
    switch (StdId) {
        case 0x11: DM_Motor_Info_Update(Data, &DM_2325_Motor_1); break;
        case 0x12: DM_Motor_Info_Update(Data, &DM_2325_Motor_2); break;
        case 0x13: DM_Motor_Info_Update(Data, &DM_2325_Motor_3); break;
        case 0x14: DM_Motor_Info_Update(Data, &DM_2325_Motor_4); break;
        default:
		break;
    }
}

/**
  * @brief CAN接收FIFO0消息挂起回调（由HAL_CAN_IRQHandler自动调用）
  * @param hcan CAN句柄
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 获取接收到的报文
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN1_RxFrame.Header, CAN1_RxFrame.Data) != HAL_OK)
    {
        return;
    }

    // 调用电机数据处理函数（传入标准ID和数据）
    // 注意：经典CAN的标准ID存储在Header.StdId中
    CAN1_RxFifo0RxHandler(CAN1_RxFrame.Header.StdId, CAN1_RxFrame.Data);
}


