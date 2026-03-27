#ifndef __TOF050_H__
#define __TOF050_H__

#include "main.h"

// 功能号0x06:写寄存器；0x03:读寄存器
#define REG_RD_ADDR 0x0010  // 测量结果寄存器地址 写入数据0x0001，启动测距
#define REG_WR_ADDR 0x0005  // 连续输出控制寄存器地址 写入0xXXXX，XXXX表示连续输出间隔时间，单位ms
#define REG_LEN_ADDR 0x0004 // 量程寄存器地址 写入数据1：高精度模式；写入数据2：中距离模式 ；写入数据3：长距离模式

typedef struct
{
    int16_t address;
    int16_t rw;
    int16_t datalen;
    int16_t DataH;
    int16_t DataL;
    int16_t CRCH;
    int16_t CRCL;
    int16_t distance;
} TOF050_Read_Typedef;

typedef struct
{
    uint8_t address;
    uint8_t rw;
    uint8_t RegH;
    uint8_t RegL;
    uint8_t DataH;
    uint8_t DataL;
    uint8_t CRCH;
    uint8_t CRCL;
} TOF050_Write_Typedef;



extern uint8_t tof_id;

void TOF_CMD_Write(uint8_t DR, uint16_t addr, uint8_t RW, uint16_t data);
void TOF_CMD_Read(uint8_t DR);
void TOF_Init(void);
void Modbus_CRC16(uint8_t *data, uint8_t len, uint8_t *crc);
void Test_Single_Sensor(void);
void TOF_Get_Value_Task_Init(void);

extern TOF050_Read_Typedef TOF050_Read[4];

#endif
