#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "can.h"
#include <stdint.h>
#include <string.h>

/*
 * 可选启用CAN2支持。
 * 当前工程未生成hcan2时保持为0；
 * 若已在can.c/can.h启用CAN2，请改为1。
 */
#ifndef BSP_CAN_ENABLE_CAN2
#define BSP_CAN_ENABLE_CAN2 1
#endif

/* 经典CAN接收帧结构体 */
typedef struct
{
    CAN_HandleTypeDef *hcan;
    CAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
} CAN_RxFrame_TypeDef;

/* 经典CAN发送帧结构体 */
typedef struct
{
    CAN_HandleTypeDef *hcan;
    CAN_TxHeaderTypeDef Header;
    uint8_t Data[8];
} CAN_TxFrame_TypeDef;

extern CAN_RxFrame_TypeDef CAN1_RxFrame;
extern CAN_TxFrame_TypeDef CAN1_TxFrame;

#if BSP_CAN_ENABLE_CAN2
extern CAN_HandleTypeDef hcan2;
extern CAN_RxFrame_TypeDef CAN2_RxFrame;
extern CAN_TxFrame_TypeDef CAN2_TxFrame;
#endif

/* 函数声明 */
void BSP_CAN_Init(void);                                         // CAN初始化（过滤器、启动、中断）
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan); // 接收回调
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan);             // 错误回调
uint8_t can_send_msg(CAN_HandleTypeDef* hcan,uint16_t ID,uint8_t *Data, uint16_t Length);
void can_config_filter_STD(CAN_HandleTypeDef *hcan,
						uint32_t ID1,uint32_t ID2,uint32_t MASK1, uint32_t MASK2, 
						uint32_t filter_num, uint32_t Rx_FIFO);

#endif
