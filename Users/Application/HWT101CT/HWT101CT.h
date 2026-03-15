#ifndef __HWT101CT_H__
#define __HWT101CT_H__

#include "main.h"

extern char hwt_flag;                                            // 判断接收状态
extern char now_IMU_flag;                                    // 陀螺仪当前输入值
extern char last_IMU_flag;                                    // 陀螺仪上一个输入值
extern uint8_t getBuffer[22];                                    // 陀螺仪数据接收暂存
extern float IMU_DATA;                                            // 陀螺仪数据储存
extern uint8_t IMU_DATAL;                                        // 陀螺仪数据低八位
extern uint8_t IMU_DATAH;                                        // 陀螺仪数据高八位
extern float IMU_Z ;                                    //
extern float IMU_init_data  ;                            /* 陀螺仪初始角度*/
extern volatile char first_flag;                            /* 判断第一次录入陀螺仪角度 */
extern uint8_t countOfGetBuffer;    //
extern uint8_t value_IMU;                                // 串口7陀螺仪数据接收暂存
extern float ac_yaw;

void HWT_GetValue(void);
void value(void);

#endif
