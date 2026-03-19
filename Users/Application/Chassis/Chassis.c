#include "Chassis.h"
#include "math.h"
#include "cmsis_os2.h"
#include "DS3235.h"
#include "TOF050.h"
#include "bsp_can.h"  
#include "math.h"
#include "HWT101CT.h"
#include "hcsr04.h"

#define SERVO_INIT        0
#define SERVO_LEFT        1   // 1 4
#define SERVO_RIGHT       2   // 2 3
#define SERVO_YAW_LEFT    3   // 1
#define SERVO_YAW_RIGHT   4   // 2


uint8_t servo_state = SERVO_INIT;
uint8_t new_state;

float speed = 4.0f;


uint8_t mode_enum = 0;

/*
1 2     2  3
3 4     0  1
*/

extern CAN_TxFrame_TypeDef CAN1_TxFrame;  // 声明全局CAN发送帧

uint8_t position_flag = 0;
uint8_t counter = 0,long_counter = 0;
int16_t test1 = 0,test2 = 0;

uint8_t start_flag = 0;

void Chassis_Motor_Control(uint8_t mode,float speed)
{
    float speed_set = speed;
    switch (mode)
    {
         case FORWARD:
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_1,Velocity_Mode,-0,-speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_2,Velocity_Mode,0,speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_3,Velocity_Mode,0,-speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_4,Velocity_Mode,0,speed_set,0,0,0);
            osDelay(2);
             break;
        case RIGHT:
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_1,Velocity_Mode,-0,-speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_2,Velocity_Mode,-0,-speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_3,Velocity_Mode,0,speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_4,Velocity_Mode,0,speed_set,0,0,0);
			osDelay(2);
            break;
        case LEFT:
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_1,Velocity_Mode,-0,speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_2,Velocity_Mode,-0,speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_3,Velocity_Mode,0,-speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_4,Velocity_Mode,0,-speed_set,0,0,0);
			osDelay(2);
            break;
        case BACK:
             DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_1,Velocity_Mode,-0,speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_2,Velocity_Mode,-0,-speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_3,Velocity_Mode,0,speed_set,0,0,0);
            osDelay(2);
            DM_Motor_CAN_TxMessage(&CAN1_TxFrame,&DM_2325_Motor_4,Velocity_Mode,0,-speed_set,0,0,0);
			osDelay(2);
            break;
    default:
        break;
    }

}


uint8_t Chassis_Control_HCSR04()
{
	if(start_flag  == 0)
	{
		mode_enum = CHASSIS_MODE_FORWARD_START;
		start_flag = 1;
	}


    if(HCSR_Distance[1] < 20 && position_flag == 0 && mode_enum == CHASSIS_MODE_FORWARD_START)
		{
			position_flag = 1;
		}//起步状态
	else if( HCSR_Distance[1] > 50 && position_flag == 1 && mode_enum == CHASSIS_MODE_FORWARD_START )
	{
		position_flag = 0;
		counter ++;
	}//跑一条垄计数加一
	
	
	if(counter == 5 && mode_enum == CHASSIS_MODE_FORWARD_START)
	{
		osDelay(900);
		DM_2325_Stop();
		mode_enum = CHASSIS_MODE_RIGHT;
    counter = 0;
	}//跑到底右拐

    if(mode_enum == CHASSIS_MODE_RIGHT && HCSR_Distance[1] < 15 )
    {
        DM_2325_Stop();
        mode_enum = CHASSIS_MODE_BACKWARD;
			long_counter ++;
    }//右拐到底
		if(HCSR_Distance[0] < 30 && position_flag == 0 && mode_enum == CHASSIS_MODE_BACKWARD)
	{
		position_flag = 1;
		counter ++;
	}//跑一条垄检测
    if(counter == 1 && position_flag == 1 && HCSR_Distance[0] > 50 &&  mode_enum == CHASSIS_MODE_BACKWARD)
	{
		DM_2325_Stop();
		mode_enum = CHASSIS_MODE_LEFT;
    counter = 0;
	}//跑完左拐
	  if(mode_enum == CHASSIS_MODE_LEFT && HCSR_Distance[0] < 15)
    {
        DM_2325_Stop();
        mode_enum = CHASSIS_MODE_BACKWARD;
			position_flag = 0;
			  long_counter ++;
    }//左拐到底
		if(mode_enum == CHASSIS_MODE_BACKWARD && long_counter == 2)
		{
			if(HCSR_Distance[1] < 30 && position_flag ==  0)
			{		
				counter ++;
				position_flag = 1;
			}
			else if(HCSR_Distance[1] > 50 && position_flag == 1)
			{
				counter = 0;
				mode_enum = CHASSIS_MODE_RIGHT;
				DM_2325_Stop();
			}
		}
	
	
	
    return mode_enum; 
}

void Chassis_GetValue_HCSR04() 
{
    uint8_t mode = Chassis_Control_HCSR04();
		value();
    if(mode == CHASSIS_MODE_FORWARD_START)
		{
        /* 电机前进 */
        Chassis_Motor_Control(FORWARD,speed);
				
		if(HCSR_Distance[0] > 8 ||HCSR_Distance[2] > 8 )
        {
            new_state = SERVO_RIGHT;
        }
     else if(HCSR_Distance[0] < 4 ||HCSR_Distance[2] < 4)
        {
            new_state = SERVO_LEFT;
        }
			else 
			{
					new_state = SERVO_INIT;
			}

//        /* ---------- IMU航向修正 ---------- */
//        else
//        {
//            if(ac_yaw > 1.5f )
//            {
//                new_state = SERVO_YAW_LEFT;
//            }
//            else if(ac_yaw < -1.5f )
//            {
//                new_state = SERVO_YAW_RIGHT;
//            }
//            else if(ac_yaw < 0.5f || ac_yaw > -0.5f)
//            {
//                new_state = SERVO_INIT;
//            }
//						
//        }

                servo_state = new_state;

                switch(servo_state)
                {

                    case SERVO_INIT:
						 DS3235_Angle_Init();
                        break;

                    case SERVO_LEFT:      // 1 4
                        DS3235_SetAngle(1,10);
//                        DS3235_SetAngle(4,30);
                        break;

                    case SERVO_RIGHT:     // 2 3
//                        DS3235_SetAngle(2,30);
                        DS3235_SetAngle(2,10);
                        break;

                    case SERVO_YAW_LEFT:  // 1
                        DS3235_SetAngle(1,10);
                        break;

                    case SERVO_YAW_RIGHT: // 2
                        DS3235_SetAngle(2,10);
                        break;

                }
          }
		if(mode == CHASSIS_MODE_RIGHT)
		{
			
			DS3235_SetAngle(1,85);
			DS3235_SetAngle(2,85);
			DS3235_SetAngle(3,85);
			DS3235_SetAngle(4,85);
			osDelay(1000);
      Chassis_Motor_Control(RIGHT,speed);
			osDelay(2);
		}
		if(mode == CHASSIS_MODE_BACKWARD)
		{
            DS3235_Angle_Init();
						osDelay(1000);
            Chassis_Motor_Control(BACK,speed);
		}
    if(mode == CHASSIS_MODE_LEFT)
     {
            DS3235_SetAngle(1,85);
						DS3235_SetAngle(2,85);
						DS3235_SetAngle(3,85);
						DS3235_SetAngle(4,85);
            osDelay(1000);
            Chassis_Motor_Control(LEFT,speed);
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

		Chassis_GetValue_HCSR04();
		osDelay(1);
	}
}


