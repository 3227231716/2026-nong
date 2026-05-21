/* USER CODE BEGIN Header */
/**
  **************************************************************************************************
  * @file           : can_motor_task.c
  * @brief          : can电机输出控制freertos任务源文件
  **************************************************************************************************
  * @attention
  *	请在 *外部变量&头文件链接区* 内链接电机用户层（can_Motor_user.c）内存储电机参数的结构体
  **************************************************************************************************
  * @needToDo
  * 在main.c中请在osKernelInitialize内核初始化函数之后调用can_motor_task_init	
  **************************************************************************************************
  */
/* USER CODE END Header */
#include "can_motor_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "bsp_can.h"
	

/*	外部变量&头文件链接区 BEGIN	*/
	#include "pid.h"
	#include "Can_Motor_drv.h"
	#include "Can_Motor_user.h"
	//链接电机用户层中存储电机参数的结构体
	extern Motor_measure_t* pmmt_can2_fifo0[can2_fifo0_motor_cnt];//can2
	//链接电机用户层中电机pid参数结构体
	extern pid_t* p_spid_can2_fifo0[can2_fifo0_motor_cnt];//can2
	extern pid_t* p_apid_can2_fifo0[can2_fifo0_motor_cnt];
	
/*	外部变量&头文件链接区 END	*/

can_msg_queue_t queue_can2_fifo0[can2_fifo0_motor_cnt];	//存放can2 FIFO0的can报文队列数组

/**
 * @brief 电机角度环pid更新累计转过角度(angle_total)的函数
 */
static void get_total_angle(Motor_measure_t* pmmt)
{	
    // 计算原始角度差
    float delta =  pmmt->angle_now - pmmt->angle_last;
    // 处理360°边界情况（修正角度差方向）
    if (delta > 180.0f) {
        delta -= 360.0f;  // 正转超过180°视为反转
    } else if (delta < -180.0f) {
        delta += 360.0f;  // 反转超过180°视为正转
    }
    // 累加总角度
    pmmt->angle_total += delta;
}

//RTOS任务参数
void Can2ContrlTask(void *argument);
static void Can2Angle(void);
static void update_motor_measure(void);
osThreadId_t	Can2ContrlHandle;		//can2电机控制任务

const osThreadAttr_t Can2ContrlTask_attributes = {
  .name = "Can2ContrlTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal7,	//优先级belownormal17(比normal低一级)
};

/***************************************************************************/
/*********************************函数定义区********************************/
/***************************************************************************/

void can_motor_task_init(void)
{
	//创建任务
	Can2ContrlHandle = osThreadNew(Can2ContrlTask, NULL, &Can2ContrlTask_attributes);
	
	//创建队列
	for(int i = 0;i < can2_fifo0_motor_cnt;++i)
	{
		queue_can2_fifo0[i].que = osMessageQueueNew(1, sizeof(can_recive_msg_t), NULL);
	}
	{//设置队列的can ID
		queue_can2_fifo0[0].stdID = 0x201;
		queue_can2_fifo0[1].stdID = 0x202;
		queue_can2_fifo0[2].stdID = 0x203;
		queue_can2_fifo0[3].stdID = 0x204;
		queue_can2_fifo0[4].stdID = 0x205;
	}
}

void can_motor_can2_rx_fifo0_push(uint32_t stdID, const uint8_t data[8])
{
	if (data == NULL)
	{
		return;
	}

	for (int i = 0; i < can2_fifo0_motor_cnt; ++i)
	{
		if (queue_can2_fifo0[i].stdID == stdID)
		{
			can_recive_msg_t msg = {0};
			msg.stdID = stdID;
			for (int j = 0; j < 8; ++j)
			{
				msg.data[j] = data[j];
			}
			(void)osMessageQueuePut(queue_can2_fifo0[i].que, &msg, 0, 0);
			break;
		}
	}
}


/**
 * @brief can2电机pid调速任务
 */

void Can2ContrlTask(void *argument)
{
	static int16_t can2_out[can2_fifo0_motor_cnt] = {0};
	for(;;)
	{
		update_motor_measure();	//更新数据
		Can2Angle();				//先算角度环
		
		//速度环计算以及输出
		for(int i = 0;i < can2_fifo0_motor_cnt;++i)
		{
			//是否让电机动
			if(pmmt_can2_fifo0[i] -> state  ==  RUN)
			{
				//判断是否稳定在指定的位置
				if(PID_STABLE_CHECK(p_spid_can2_fifo0[i]) == 1)	//处于稳态
				{
					////*****************************
				}
				
				//由目标转速计算出应输出的电流
				can2_out[i] = pid_calc(p_spid_can2_fifo0[i], 
											pmmt_can2_fifo0[i]-> speed_rpm_now, 
											pmmt_can2_fifo0[i]-> target_speed);
			}
			else
			{
				can2_out[i] = 0;
			}
		}
		
		//0x200发送前4个电机
		Can_Motor_cmd(&hcan2,0x200,can2_out[0],can2_out[1],can2_out[2],can2_out[3]);
		//0x1ff发送第5个电机
		Can_Motor_cmd(&hcan2,0x1ff,can2_out[4],0,0,0);

		osDelay(1);
	}
}

/**
 * @brief can2电机角度环pid,结合速度环实现串级pid,UpLa9yerSpeedTask
 */
static void Can2Angle(void)
{
		for(int i = 0;i < can2_fifo0_motor_cnt;++i)
		{
			if(pmmt_can2_fifo0[i] -> angle_mode  !=  ANGLE_NO)
			{
				//判断是否稳定在指定的位置
				if(PID_STABLE_CHECK(p_apid_can2_fifo0[i]) == 1)	//处于稳态
				{
					////*****************************
				}
				
				get_total_angle(pmmt_can2_fifo0[i]);	//更新总角度
				pmmt_can2_fifo0[i] -> target_speed = pid_calc(p_apid_can2_fifo0[i],
						pmmt_can2_fifo0[i]-> angle_total, 
						pmmt_can2_fifo0[i]-> target_angle);
			}
			else if(pmmt_can2_fifo0[i] -> angle_mode  ==  ANGLE_NO){continue;}
		}
}



/**
 * @brief 更新电机参数
 */
static void update_motor_measure(void)
{
	for (int i = 0;i < can2_fifo0_motor_cnt;++i)
	{
		can_recive_msg_t temp_msg = {0};
		osStatus_t qstatus = osMessageQueueGet(queue_can2_fifo0[i].que,&temp_msg,NULL,0);
		if(qstatus == osOK)
		{
			pmmt_can2_fifo0[i]->speed_rpm_last = pmmt_can2_fifo0[i]->speed_rpm_now;
			int16_t spnow = (int16_t)temp_msg.data[2] << 8 | temp_msg.data[3];
			pmmt_can2_fifo0[i]->speed_rpm_now = spnow;
			//更新角度
			pmmt_can2_fifo0[i]->angle_last = pmmt_can2_fifo0[i]->angle_now;
			int16_t agnow = (int16_t)temp_msg.data[0] << 8 | temp_msg.data[1];
			pmmt_can2_fifo0[i]->angle_now = (float)agnow * 360.0f / 8192.0f;
		}
	}
}
//




