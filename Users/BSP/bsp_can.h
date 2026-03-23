#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "can.h"
#include <stdint.h>
#include <string.h>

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

/* 函数声明 */
void BSP_CAN_Init(void);                                         // CAN初始化（过滤器、启动、中断）
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan); // 接收回调

#endif
