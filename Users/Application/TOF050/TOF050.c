#include "TOF050.h"
#include "usart.h"
#include "bsp_uart.h"
#include <string.h>
#include "freertos.h"
#include "cmsis_os.h"
#include "Chassis.h"
#include <hcsr04.h>
#include "math.h"

// 功能号0x06:写寄存器；0x03:读寄存器
#define REG_RD_ADDR 0x0010  // 测量结果寄存器地址 写入数据0x0001，启动测距
#define REG_WR_ADDR 0x0005  // 连续输出控制寄存器地址 写入0xXXXX，XXXX表示连续输出间隔时间，单位ms
#define REG_LEN_ADDR 0x0004 // 量程寄存器地址 写入数据1：高精度模式；写入数据2：中距离模式 ；写入数据3：长距离模式

TOF050_Read_Typedef TOF050_Read[4];
TOF050_Write_Typedef TOF050_Write;

uint8_t crc[2];
uint8_t tof_id;

// 计算Modbus RTU CRC16校验（输入：数据指针，长度；输出：[crcL, crcH]）
void Modbus_CRC16(uint8_t *data, uint8_t len, uint8_t *crc)
{
    uint16_t crc16 = 0xFFFF;
    for (uint8_t i = 0; i < len; i++)
    {
        crc16 ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc16 & 0x0001)
            {
                crc16 = (crc16 >> 1) ^ 0xA001;
            }
            else
            {
                crc16 >>= 1;
            }
        }
    }
    crc[0] = crc16 & 0xFF; // CRC低位
    crc[1] = (crc16 >> 8); // CRC高位
}

/*
    @brief  TOF050写命令函数
    @param  DR:从机地址
    @param  addr:寄存器地址
    @param  RW:功能号
    @param  data:写入数据
    @retval None
*/
void TOF_CMD_Write(uint8_t DR, uint16_t addr, uint8_t RW, uint16_t data)
{
    TOF050_Write.address = DR;                      // 从机地址
    TOF050_Write.rw = RW;                           // 功能号
    TOF050_Write.RegH = addr >> 8;                  // 寄存器地址高8位
    TOF050_Write.RegL = addr & 0xFF;                // 寄存器地址低8位
    TOF050_Write.DataH = data >> 8;                 // 数据高位
    TOF050_Write.DataL = data & 0xFF;               // 数据低位
    Modbus_CRC16((uint8_t *)&TOF050_Write, 6, crc); // 计算CRC16
    TOF050_Write.CRCH = crc[0];                     // CRC高位
    TOF050_Write.CRCL = crc[1];                     // CRC低位
    memcpy(Tx6_Buffer, &TOF050_Write, 8);
    HAL_UART_Transmit_IT(&huart8, Tx6_Buffer, 8);
}

/*
    @brief  TOF050读命令函数
    @param  DR:从机地址
    @retval None
*/
void TOF_CMD_Read(uint8_t DR)
{
    HAL_UART_Receive_IT(&huart8, Rx6_Buffer, 7);
    //	 if (osSemaphoreAcquire(uart_rx_sem, 10) == osOK) {
    osDelay(100);
    TOF050_Read[DR - 1].address = Rx6_Buffer[0];                                     // 从机地址
    TOF050_Read[DR - 1].rw = Rx6_Buffer[1];                                          // 读写标志
    TOF050_Read[DR - 1].datalen = Rx6_Buffer[2];                                     // 功能号
    TOF050_Read[DR - 1].DataH = Rx6_Buffer[3];                                       // 数据高位
    TOF050_Read[DR - 1].DataL = Rx6_Buffer[4];                                       // 数据低位
    TOF050_Read[DR - 1].CRCH = Rx6_Buffer[5];                                        // CRC高位
    TOF050_Read[DR - 1].CRCL = Rx6_Buffer[6];                                        // CRC低位
    TOF050_Read[DR - 1].distance = (uint16_t)((Rx6_Buffer[3] << 8) | Rx6_Buffer[4]); // 距离值
    //	 }
}

void TOF_Init()
{
    tof_id = 1;
    TOF_CMD_Write(tof_id, REG_RD_ADDR, 0x03, 0x0001);
    TOF_CMD_Read(tof_id);
}



void TOF_Get_Value_Task(void *argument);
osThreadId_t TOF_Get_Value_TaskHandle;

const osThreadAttr_t TOF_Get_Value_Task_attributes = {
    .name = "TOF_Get_Value_Task",
    .stack_size = 512,
    .priority = (osPriority_t)osPriorityNormal1,
};

void TOF_Get_Value_Task_Init(void)
{
    TOF_Get_Value_TaskHandle = osThreadNew(TOF_Get_Value_Task, NULL, &TOF_Get_Value_Task_attributes);
    TOF_Init();
}

void TOF_Get_Value_Task(void *argument)
{
    for (;;)
    {

        osDelay(1);
    }
}
