//#include "DS3235.h"
//#include "main.h"
//#include "tim.h"
//#include "cmsis_os.h"

//#define MAX_ANGLE 180

//#define DS1_ZERO_OFFSET 30  //加
//#define DS2_ZERO_OFFSET 130 //减
//#define DS3_ZERO_OFFSET 160	//减
//#define DS4_ZERO_OFFSET 32	//加

//DS3235_Typedef DS3235[4];
//int max_flag = 0;

//void DS2325_Init()
//{
//    DS3235[0].Channel = TIM_CHANNEL_1;
//    DS3235[0].zero_offset = DS1_ZERO_OFFSET;
//    
//    DS3235[1].Channel = TIM_CHANNEL_2;
//    DS3235[1].zero_offset = DS2_ZERO_OFFSET;
//    
//    DS3235[2].Channel = TIM_CHANNEL_3;
//    DS3235[2].zero_offset = DS3_ZERO_OFFSET;
//    
//    DS3235[3].Channel = TIM_CHANNEL_4;
//    DS3235[3].zero_offset = DS4_ZERO_OFFSET;
//}

//void DS3235_SetAngle(uint8_t id, uint16_t angle)
//{
//    uint16_t pulse_width; // 脉宽（500~2500μsec）
//    int32_t calibrated_angle; // 校准后的角度
//    unsigned int channel;
//    
//    switch (id)
//    {
//    case 1:
//        calibrated_angle = (int32_t)angle + DS3235[0].zero_offset;
//        channel = DS3235[0].Channel;
//        break;
//    case 2:
//        calibrated_angle = -(int32_t)angle + DS3235[1].zero_offset;
//        channel = DS3235[1].Channel;
//        break;
//    case 3:
//        calibrated_angle = -(int32_t)angle + DS3235[2].zero_offset;
//        channel = DS3235[2].Channel;
//        break;
//    case 4: 
//        calibrated_angle = (int32_t)angle + DS3235[3].zero_offset;
//        channel = DS3235[3].Channel;
//        break;
//    default:
//        break;
//    }

//    if(calibrated_angle < 0) calibrated_angle = 0;
//    if(calibrated_angle > MAX_ANGLE)
//		{
//			calibrated_angle = MAX_ANGLE;
//			DS3235[id].max_flag = 1;
//		}			

//    pulse_width = 500 + (calibrated_angle * 2000) / MAX_ANGLE; 

//    if(pulse_width < 500) pulse_width = 500;
//    if(pulse_width > 2500) pulse_width = 2500;
//    
//    __HAL_TIM_SET_COMPARE(&htim2, channel, (pulse_width / 20));
//}

//void DS3235_Angle_Init()
//{
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
//    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

//    DS2325_Init();
//	
//	int pulse_width1 = 500 + (DS1_ZERO_OFFSET * 2000) / MAX_ANGLE;
//	int pulse_width2 = 500 + (DS2_ZERO_OFFSET * 2000) / MAX_ANGLE;
//	int pulse_width3 = 500 + (DS3_ZERO_OFFSET * 2000) / MAX_ANGLE;
//	int pulse_width4 = 500 + (DS4_ZERO_OFFSET * 2000) / MAX_ANGLE;
//	
//	DS3235[0].angle_90 = 	pulse_width1;
//	DS3235[1].angle_90 = 	pulse_width2;
//	DS3235[2].angle_90 = 	pulse_width3;
//	DS3235[3].angle_90 = 	pulse_width4;
//	
//  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (pulse_width1 / 20));
//	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (pulse_width2 / 20));
//	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (pulse_width3 / 20));
//	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, (pulse_width4 / 20));
//    osDelay(1000);
//	
//}

#include "DS3235.h"
#include "main.h"
#include "tim.h"
#include "cmsis_os.h"

#define MAX_ANGLE 90  // 最大角度范围，改为-90°到90°

#define DS1_ZERO_OFFSET -63  // 加 61
#define DS2_ZERO_OFFSET 40 // 减 40 
#define DS3_ZERO_OFFSET 65 // 减 65 
#define DS4_ZERO_OFFSET -63  // 加 60

DS3235_Typedef DS3235[4];
int max_flag = 0;

void DS2325_Init()
{
    DS3235[0].Channel = TIM_CHANNEL_1;
    DS3235[0].zero_offset = DS1_ZERO_OFFSET;
    
    DS3235[1].Channel = TIM_CHANNEL_2;
    DS3235[1].zero_offset = DS2_ZERO_OFFSET;
    
    DS3235[2].Channel = TIM_CHANNEL_3;
    DS3235[2].zero_offset = DS3_ZERO_OFFSET;
    
    DS3235[3].Channel = TIM_CHANNEL_4;
    DS3235[3].zero_offset = DS4_ZERO_OFFSET;
}

void DS3235_SetAngle(uint8_t id, uint16_t angle)
{
    uint16_t pulse_width; // 脉宽（500~2500μsec）
    int32_t calibrated_angle; // 校准后的角度
    unsigned int channel;
    
    // 校准角度为-90到90度
    switch (id)
    {
    case 1:
        calibrated_angle = (int32_t)angle + DS3235[0].zero_offset;
        channel = DS3235[0].Channel;
        break;
    case 2:
        calibrated_angle = -(int32_t)angle + DS3235[1].zero_offset;
        channel = DS3235[1].Channel;
        break;
    case 3:
        calibrated_angle = -(int32_t)angle + DS3235[2].zero_offset;
        channel = DS3235[2].Channel;
        break;
    case 4: 
        calibrated_angle = (int32_t)angle + DS3235[3].zero_offset;
        channel = DS3235[3].Channel;
        break;
    default:
        break;
    }

    if (calibrated_angle < -MAX_ANGLE) calibrated_angle = -MAX_ANGLE;
    if (calibrated_angle > MAX_ANGLE) calibrated_angle = MAX_ANGLE;

    // 根据角度计算脉宽值
    pulse_width = 1500 + (calibrated_angle * 1000) / MAX_ANGLE;

    if (pulse_width < 500) pulse_width = 500;
    if (pulse_width > 2500) pulse_width = 2500;
    
    // 设置PWM比较值
    __HAL_TIM_SET_COMPARE(&htim2, channel, (pulse_width / 20));
}

void DS3235_Angle_Init()
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

    DS2325_Init();
    
    // 初始化脉宽值，根据偏移量调整
    int pulse_width1 = 1500 + (DS1_ZERO_OFFSET * 1000) / MAX_ANGLE;
    int pulse_width2 = 1500 + (DS2_ZERO_OFFSET * 1000) / MAX_ANGLE;
    int pulse_width3 = 1500 + (DS3_ZERO_OFFSET * 1000) / MAX_ANGLE;
    int pulse_width4 = 1500 + (DS4_ZERO_OFFSET * 1000) / MAX_ANGLE;
    
    DS3235[0].angle_90 = pulse_width1;
    DS3235[1].angle_90 = pulse_width2;
    DS3235[2].angle_90 = pulse_width3;
    DS3235[3].angle_90 = pulse_width4;
    
    // 设置初始化的PWM值
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (pulse_width1 / 20));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (pulse_width2 / 20));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (pulse_width3 / 20));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, (pulse_width4 / 20));
    
    osDelay(1000);
}
