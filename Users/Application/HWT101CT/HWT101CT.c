#include "HWT101CT.h"
#include "string.h"
#include "freertos.h"
#include "cmsis_os2.h"

char hwt_flag = 0;                                            // 判断接收状态
char now_IMU_flag = 0;                                    // 陀螺仪当前输入值
char last_IMU_flag = 0;                                    // 陀螺仪上一个输入值
uint8_t getBuffer[22];                                    // 陀螺仪数据接收暂存
float IMU_DATA;                                            // 陀螺仪数据储存
uint8_t IMU_DATAL;                                        // 陀螺仪数据低八位
uint8_t IMU_DATAH;                                        // 陀螺仪数据高八位
float IMU_Z ;                                    //
float IMU_init_data  ;                            /* 陀螺仪初始角度*/
volatile char first_flag = 0;                            /* 判断第一次录入陀螺仪角度 */
uint8_t countOfGetBuffer = 0;    //
uint8_t value_IMU; 
float ac_yaw ;

void HWT_GetValue(void)
{
	    last_IMU_flag = now_IMU_flag;        // 
        now_IMU_flag = value_IMU;            // 
        if(last_IMU_flag == 0x55 && now_IMU_flag == 0x52)        // 
        {

            hwt_flag = 1;        // 接收数据
        }
     
        if(hwt_flag == 1)
        {
            getBuffer[countOfGetBuffer++] = value_IMU; 
            if(countOfGetBuffer == 18)        // 
            {
                hwt_flag = 0;

                IMU_DATAL = getBuffer[16];
                IMU_DATAH = getBuffer[17];
                IMU_DATA = (((short)IMU_DATAH<<8) | IMU_DATAL);        // 高8位低8位
    
                IMU_Z = ((float)IMU_DATA/32768)*180-180;    // 将360°范围改为-180°到180°
    
                if(first_flag == 0)        // 单片机复位第一次获取陀螺仪值设置为初始正向
                {
                    IMU_init_data = IMU_Z;
                    first_flag = 1;
                }    
								
                memset(getBuffer, 0, countOfGetBuffer);        // 清空数组
                countOfGetBuffer = 0;    // 
							}
						}
}

void HWT101CT_Get_Value(void)
{
    static uint32_t last_time = 0;

    if (HAL_GetTick() - last_time < 50)
        return;

    last_time = HAL_GetTick();

    ac_yaw = IMU_Z - IMU_init_data;

    if (ac_yaw > 180)
        ac_yaw -= 360;
    else if (ac_yaw < -180)
        ac_yaw += 360;
}

void HWT101CT_Get_Value_Task(void *argument);
osThreadId_t HWT101CT_Get_Value_Task_TaskHandle;

const osThreadAttr_t HWT101CT_Get_Value_Task_attributes = {
    .name = "HWT101CT_Get_Value_Task",
    .stack_size = 512,
    .priority = (osPriority_t)osPriorityNormal1,
};

void HWT101CT_Get_Value_Task_Init(void)
{
    HWT101CT_Get_Value_Task_TaskHandle = osThreadNew(HWT101CT_Get_Value_Task, NULL, &HWT101CT_Get_Value_Task_attributes);
}

void HWT101CT_Get_Value_Task(void *argument)
{
    for (;;)
    {
			HWT101CT_Get_Value();
			osDelay(1);
    }
}
