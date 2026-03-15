#include "Chassis.h"
#include "math.h"
#include "cmsis_os2.h"
#include "DS3235.h"
#include "TOF050.h"
#include "bsp_can.h"  
#include "math.h"
#include "HWT101CT.h"

#define SERVO_INIT        0
#define SERVO_LEFT        1   // 1 4
#define SERVO_RIGHT       2   // 2 3
#define SERVO_YAW_LEFT    3   // 1
#define SERVO_YAW_RIGHT   4   // 2


uint8_t mode_enum = 0;

/*
1 2     2  3
3 4     0  1
*/
float Speed[4]={10.0f,10.0f,10.0f,10.0f}; // 轮子速度，单位rad/s

extern CAN_TxFrame_TypeDef CAN1_TxFrame;  // 声明全局CAN发送帧

uint8_t position_flag = 0;
uint8_t counter = 0;
int16_t test1 = 0,test2 = 0;
uint8_t distance_flag = 0;


uint8_t Chassis_Control(void)
{
	
		if(TOF050_Read[3].distance < 150 && TOF050_Read[3].distance > 1 && position_flag == 0)
		{
			mode_enum = CHASSIS_MODE_FORWARD_START;
			position_flag = 1;
		}
	else if(TOF050_Read[3].distance == -1 && position_flag == 1)
	{
		position_flag = 0;
		counter ++;
	}
	if(counter == 5)
	{
		osDelay(1500);
		DM_2325_Stop();
	}
		
	

    return mode_enum; 
}

// void Chassis_Stop()
// {
//     for(int i=0;i<4;i++)
//     {
//         DM_Motor_Command(&CAN1TxFrame,DM_Chassis_2325[i].CANFrameInfo.CAN_ID,Motor_Disable);
//     }
// }

void Speed_Limit(float *speed, float limit)
{
    for(int i=0;i<4;i++)
    {
        if(speed[i]>limit) speed[i]=limit;
        if(speed[i]<-limit) speed[i]=-limit;
    }
}


void Chassis_GetValue()
{
    uint8_t mode = Chassis_Control();
    float yaw = IMU_Z - IMU_init_data;

    static uint8_t servo_state = SERVO_INIT;
    static uint32_t servo_time = 0;

    if (mode == CHASSIS_MODE_FORWARD_START)
    {

        /* 电机前进 */
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_1,Position_Velocity_Mode,-2400,7.5f,0,0,0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_2,Position_Velocity_Mode,2400,7.5f,0,0,0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_3,Position_Velocity_Mode,-2400,7.5f,0,0,0);
        osDelay(2);
        DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_4,Position_Velocity_Mode,2400,7.5f,0,0,0);
        osDelay(2);

        value();

        uint16_t dis0 = TOF050_Read[0].distance;
        uint16_t dis2 = TOF050_Read[2].distance;

        uint8_t new_state = servo_state;

        /* ---------- 红外避障 ---------- */
        if(dis0 > 60 || dis2 > 60)
        {
            new_state = SERVO_RIGHT;
        }
        else if(dis0 < 30 || dis2 < 30)
        {
            new_state = SERVO_LEFT;
        }

        /* ---------- IMU航向修正 ---------- */
        else
        {
            if(yaw > 3)
            {
                new_state = SERVO_YAW_LEFT;
            }
            else if(yaw < -3)
            {
                new_state = SERVO_YAW_RIGHT;
            }
            else if(yaw < 2 && yaw > -2)
            {
                new_state = SERVO_INIT;
            }
        }

        /* ---------- 状态改变才执行 ---------- */
        if(new_state != servo_state)
        {
            if(osKernelGetTickCount() - servo_time > 200)
            {
                servo_state = new_state;
                servo_time = osKernelGetTickCount();

                /* 先全部回中 */
                DS3235_Angle_Init();

                switch(servo_state)
                {

                    case SERVO_INIT:
                        break;

                    case SERVO_LEFT:      // 1 4
                        DS3235_SetAngle(1,30);
                        DS3235_SetAngle(4,30);
                        break;

                    case SERVO_RIGHT:     // 2 3
                        DS3235_SetAngle(2,30);
                        DS3235_SetAngle(3,30);
                        break;

                    case SERVO_YAW_LEFT:  // 1
                        DS3235_SetAngle(1,30);
                        break;

                    case SERVO_YAW_RIGHT: // 2
                        DS3235_SetAngle(2,30);
                        break;

                }
            }
        }

    }
}

void Chassis_Task(void *argument);
osThreadId_t	Chassis_TaskHandle;		

const osThreadAttr_t Chassis_Task_attributes = {
  .name = "Chassis_Task",
  .stack_size = 512,
  .priority = (osPriority_t) osPriorityNormal1,	
};


void Chassis_Task_Init(void)
{
	Chassis_TaskHandle = osThreadNew (Chassis_Task , NULL, &Chassis_Task_attributes);
	DS3235_Angle_Init();
}

void Chassis_Task(void *argument)
{
	for(;;)
	{

		Chassis_GetValue();
		osDelay(1);
	}
}


