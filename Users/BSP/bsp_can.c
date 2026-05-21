/**
 ***********************************************************************************************************
 * @file           : bsp_can.c
 * @brief          : can通信BSP源文件（经典CAN版，适配STM32F4，支持可选CAN2）
 ***********************************************************************************************************
 * @attention
 * 通过BSP_CAN_Init函数初始化CAN1，并可按宏配置同时初始化CAN2。
 * 过滤器默认采用掩码模式接收所有标准帧，并启用FIFO0中断。
 * 使用can_send_msg（或直接调用HAL_CAN_AddTxMessage）发送报文。
 * 在HAL_CAN_RxFifo0MsgPendingCallback中接收数据并交由电机处理函数。
 ***********************************************************************************************************
 */

#include "bsp_can.h"
#include "cmsis_os.h"
#include "string.h"
#include "dm_motor.h"
#include "can_motor_task.h"
#include "can.h"

/* 全局CAN接收帧实例（用于存储接收到的数据） */
CAN_RxFrame_TypeDef CAN1_RxFrame = {
    .hcan = &hcan1,
};

#if BSP_CAN_ENABLE_CAN2
CAN_RxFrame_TypeDef CAN2_RxFrame = {
    .hcan = &hcan2,
};
#endif

/* 全局CAN发送帧实例（可被多个模块使用） */
CAN_TxFrame_TypeDef CAN1_TxFrame = {
    .hcan = &hcan1,
    .Header.IDE = CAN_ID_STD,   // 标准帧
    .Header.RTR = CAN_RTR_DATA, // 数据帧
    .Header.DLC = 8,            // 默认数据长度8
    .Header.TransmitGlobalTime = DISABLE,
};

#if BSP_CAN_ENABLE_CAN2
CAN_TxFrame_TypeDef CAN2_TxFrame = {
    .hcan = &hcan2,
    .Header.IDE = CAN_ID_STD,
    .Header.RTR = CAN_RTR_DATA,
    .Header.DLC = 8,
    .Header.TransmitGlobalTime = DISABLE,
};
#endif

static HAL_StatusTypeDef CAN_ActivateNotification(CAN_HandleTypeDef *hcan)
{
    return HAL_CAN_ActivateNotification(hcan,
                                        CAN_IT_RX_FIFO0_MSG_PENDING |
                                            CAN_IT_RX_FIFO0_FULL |
                                            CAN_IT_RX_FIFO0_OVERRUN |
                                            CAN_IT_BUSOFF |
                                            CAN_IT_ERROR);
}

static void CAN1_Recover(CAN_HandleTypeDef *hcan)
{
    (void)HAL_CAN_Stop(hcan);
    (void)HAL_CAN_Start(hcan);
    (void)CAN_ActivateNotification(hcan);
}

static void BSP_CAN_InitBus(CAN_HandleTypeDef *hcan, uint32_t filter_bank, uint32_t slave_start_filter_bank)
{
    CAN_FilterTypeDef can_filter_config;

    can_filter_config.FilterBank = filter_bank;
    can_filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_config.FilterIdHigh = 0x0000;
    can_filter_config.FilterIdLow = 0x0000;
    can_filter_config.FilterMaskIdHigh = 0x0000;
    can_filter_config.FilterMaskIdLow = 0x0000;
    can_filter_config.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    can_filter_config.FilterActivation = ENABLE;
    can_filter_config.SlaveStartFilterBank = slave_start_filter_bank;

    if (HAL_CAN_ConfigFilter(hcan, &can_filter_config) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_Start(hcan) != HAL_OK)
    {
        Error_Handler();
    }

    if (CAN_ActivateNotification(hcan) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief 使用指定的can外设,以标准ID,数据帧模式来发送can报文
 * @param hcan 		使用的can外设				@args &hcan1 或者 &hcan2
 * @param ID 		发送can报文的地址			@args 0x000~0x7FF
 * @param Data 		指向所要发送报文数据的指针	@args 0x000~0x7FF
 * @param Length 	报文数据长度				@args 0~8
 * @return uint8_t 	执行状态
 */
uint8_t can_send_msg(CAN_HandleTypeDef* hcan,uint16_t ID,uint8_t *Data, uint16_t Length)
{
	CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;
    //检测传参是否正确
    assert_param(hcan != NULL);
	
	//设置ID
    tx_header.StdId = ID;
    tx_header.ExtId = 0;
	//标准ID,数据帧模式
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
	//设置报文数据长度
    tx_header.DLC = Length;
    return (HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox));
}

/**
 * @brief 以标准帧模式配置CAN的过滤器(,默认为数据帧,不包含遥控帧)
 * @param hcan 			CAN句柄指针  @args &hcan1 或者 &hcan2
 * @param filter_num 	过滤器编号	 @args 0-27, 其中CAN1:0-13, CAN2:14-27
 * @param IDx 			ID			 @args 0x000 ~ 0x7ff(标准帧)
 * @param MASKx 		IDx对应掩码	 @args 11位的二进制数(标准帧),想要匹配IDx的哪位就把哪位置1
 * @param Rx_FIFO 		接收FIFO 	 @args CAN_FILTER_FIFO0 或 CAN_FILTER_FIFO1
 */
void can_config_filter_STD(CAN_HandleTypeDef *hcan,
						uint32_t ID1,uint32_t ID2,uint32_t MASK1, uint32_t MASK2, 
						uint32_t filter_num, uint32_t Rx_FIFO)
{
    CAN_FilterTypeDef can_filter = {0};
	//基础固定配置
	can_filter.SlaveStartFilterBank = 14;				//can2的过滤器从14开始(14~28)
	can_filter.FilterMode = CAN_FILTERMODE_IDMASK;		//掩码模式
	can_filter.FilterScale = CAN_FILTERSCALE_16BIT;		//寄存器位宽为16BIT
	can_filter.FilterActivation = CAN_FILTER_ENABLE;	//使能过滤器
	//处理过滤器编号和选择对应的报文FIFO
    can_filter.FilterBank = filter_num;					//过滤器编号
	can_filter.FilterFIFOAssignment = Rx_FIFO;			//报文队列
	
	uint32_t id1_reg = (ID1 & 0x7FF) << 5;          // 确保ID不超过11位
    uint32_t mask1_reg = (MASK1 & 0x7FF) << 5;      
    mask1_reg |= 0x10; // 设置IDE和RTR的掩码位为1和0（0x10 = 00010000b）
    uint32_t id2_reg = (ID2 & 0x7FF) << 5;
    uint32_t mask2_reg = (MASK2 & 0x7FF) << 5;
    mask2_reg |= 0x10; // 同上
	
	
    /* 配置过滤器寄存器 */
    can_filter.FilterIdHigh = id1_reg & 0xFFFF;             // 第一个ID的高16位部分
    can_filter.FilterMaskIdHigh = mask1_reg & 0xFFFF;       // 第一个掩码的低16位部分
    can_filter.FilterIdLow = id2_reg & 0xFFFF;              // 第二个ID的高16位部分
    can_filter.FilterMaskIdLow = mask2_reg & 0xFFFF;        // 第二个掩码的低16位部分
	
	//配置过滤器组
	HAL_CAN_ConfigFilter(hcan,&can_filter);
}

/**
 * @brief CAN1初始化函数（经典CAN）
 *        配置过滤器接收所有标准帧到FIFO0，启动CAN并激活接收中断
 */
void BSP_CAN_Init(void)
{
    BSP_CAN_InitBus(&hcan1, 0, BSP_CAN_ENABLE_CAN2 ? 14U : 0U);

#if BSP_CAN_ENABLE_CAN2
    BSP_CAN_InitBus(&hcan2, 14, 14);
#endif
}

/**
 * @brief 自定义接收数据处理函数（将ID和数据传递给电机模块）
 * @param StdId 标准帧ID
 * @param Data  数据指针
 */

static void CAN1_RxFifo0RxHandler(uint32_t StdId, uint8_t *Data)
{
    switch (StdId)
    {
    case 0x11:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_1);
        break;
    case 0x12:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_2);
        break;
    case 0x13:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_3);
        break;
    case 0x14:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_4);
        break;
    default:
        break;
    }
}

#if BSP_CAN_ENABLE_CAN2
static void CAN2_RxFifo0RxHandler(uint32_t StdId, uint8_t *Data)
{
    switch (StdId)
    {
    case 0x201:
    case 0x202:
    case 0x203:
    case 0x204:
    case 0x205:
        can_motor_can2_rx_fifo0_push(StdId, Data);
        break;
    case 0x11:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_1);
        break;
    case 0x12:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_2);
        break;
    case 0x13:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_3);
        break;
    case 0x14:
        DM_Motor_Info_Update(Data, &DM_2325_Motor_4);
        break;
    default:
        break;
    }
}
#endif

/**
 * @brief CAN接收FIFO0消息挂起回调（由HAL_CAN_IRQHandler自动调用）
 * @param hcan CAN句柄
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxFrame_TypeDef *rx_frame = NULL;

    if (hcan->Instance == CAN1)
    {
        rx_frame = &CAN1_RxFrame;
    }
#if BSP_CAN_ENABLE_CAN2
    else if (hcan->Instance == CAN2)
    {
        rx_frame = &CAN2_RxFrame;
    }
#endif
    else
    {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        // 逐帧取空FIFO，避免消息堆积导致反馈卡死
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_frame->Header, rx_frame->Data) != HAL_OK)
        {
            break;
        }

        if (hcan->Instance == CAN1)
        {
            CAN1_RxFifo0RxHandler(rx_frame->Header.StdId, rx_frame->Data);
        }
#if BSP_CAN_ENABLE_CAN2
        else
        {
            CAN2_RxFifo0RxHandler(rx_frame->Header.StdId, rx_frame->Data);
        }
#endif
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    uint32_t err;

    if (hcan->Instance != CAN1
#if BSP_CAN_ENABLE_CAN2
        && hcan->Instance != CAN2
#endif
    )
    {
        return;
    }

    err = HAL_CAN_GetError(hcan);
    if (err & (HAL_CAN_ERROR_BOF | HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1))
    {
        __HAL_CAN_CLEAR_FLAG(hcan, CAN_FLAG_FOV0);
        __HAL_CAN_CLEAR_FLAG(hcan, CAN_FLAG_FOV1);
        CAN1_Recover(hcan);
    }
}
