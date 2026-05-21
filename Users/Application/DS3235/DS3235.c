#include "DS3235.h"
#include "main.h"
#include "tim.h"
#include "cmsis_os.h"

#define DS5_MIN_FREQ_HZ 50U
#define DS5_MAX_FREQ_HZ 330U
#define SERVO_ANGLE_MAX 180U

#define DS1_ZERO_OFFSET 160 //  
#define DS2_ZERO_OFFSET 90  //  
#define DS3_ZERO_OFFSET 90  //  
#define DS4_ZERO_OFFSET 150 //  
#define DS5_ZERO_OFFSET 150 //  

DS3235_Typedef DS3235[5];
int max_flag = 0;
static uint16_t ds5_freq_hz = DS5_MIN_FREQ_HZ;

static uint16_t DS3235_AngleToPulseWidth(int32_t angle)
{
    if (angle < 0)
        angle = 0;
    if (angle > SERVO_ANGLE_MAX)
        angle = SERVO_ANGLE_MAX;

    return (uint16_t)(500U + ((uint32_t)angle * 2000U) / SERVO_ANGLE_MAX);
}

void DS3235_SetServo5Freq(uint16_t freq_hz)
{
    uint32_t period_us;
    uint32_t arr;

    if (freq_hz < DS5_MIN_FREQ_HZ)
        freq_hz = DS5_MIN_FREQ_HZ;
    if (freq_hz > DS5_MAX_FREQ_HZ)
        freq_hz = DS5_MAX_FREQ_HZ;

    ds5_freq_hz = freq_hz;

    /* TIM8 基准 tick 为 20us: 先算周期(us)，再换算 ARR。 */
    period_us = 1000000U / ds5_freq_hz;
    arr = (period_us / 20U);
    if (arr == 0U)
        arr = 1U;

    __HAL_TIM_SET_AUTORELOAD(&htim8, (arr - 1U));
    __HAL_TIM_SET_COUNTER(&htim8, 0U);
}

void DS3235_SetServo5Angle(int16_t angle)
{
    /* 5 号舵机与通用 SetAngle 共享限幅和脉宽映射逻辑 */
    DS3235_SetAngle(5, angle);
}

void DS3235_ControlServo5(uint16_t freq_hz, int16_t angle)
{
    DS3235_SetServo5Freq(freq_hz);
    DS3235_SetServo5Angle(angle);
}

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
	
	  DS3235[4].Channel = TIM_CHANNEL_1;
    DS3235[4].zero_offset = DS5_ZERO_OFFSET;
}

void DS3235_SetAngle(uint8_t id, int16_t angle)
{
    uint16_t pulse_width;     // 脉宽（500~2500μsec）
    int32_t calibrated_angle; // 校准后的角度
    unsigned int channel;

    // 全部舵机统一角度范围为0~180度
    switch (id)
    {
    case 1:
        calibrated_angle = (int32_t)angle + DS1_ZERO_OFFSET;
        channel = DS3235[0].Channel;
        break;
    case 2:
        calibrated_angle = (int32_t)angle + DS2_ZERO_OFFSET;
        channel = DS3235[1].Channel;
        break;
    case 3:
        calibrated_angle = (int32_t)angle + DS3_ZERO_OFFSET;
        channel = DS3235[2].Channel;
        break;
    case 4:
        calibrated_angle = (int32_t)angle + DS4_ZERO_OFFSET;
        channel = DS3235[3].Channel;
				break;
		case 5:
        calibrated_angle = (int32_t)angle ;
        channel = DS3235[4].Channel;
        break;
    default:
            return;
    }

    pulse_width = DS3235_AngleToPulseWidth(calibrated_angle);

    if (pulse_width < 500)
        pulse_width = 500;
    if (pulse_width > 2500)
        pulse_width = 2500;

    // 通道 1~4 走 TIM2，5 号舵机走 TIM8
		if(id <= 4)		__HAL_TIM_SET_COMPARE(&htim2, channel, (pulse_width / 20));
        else	__HAL_TIM_SET_COMPARE(&htim8, channel, (pulse_width / 20));

}

void DS3235_Angle_Init()
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
		HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);

        DS3235_SetServo5Freq(DS5_MIN_FREQ_HZ);

    DS2325_Init();

    // 初始化脉宽值，根据偏移角度(0~180)映射到500~2500us
    int pulse_width1 = (int)DS3235_AngleToPulseWidth(DS1_ZERO_OFFSET);
    int pulse_width2 = (int)DS3235_AngleToPulseWidth(DS2_ZERO_OFFSET);
    int pulse_width3 = (int)DS3235_AngleToPulseWidth(DS3_ZERO_OFFSET);
    int pulse_width4 = (int)DS3235_AngleToPulseWidth(DS4_ZERO_OFFSET);
    int pulse_width5 = (int)DS3235_AngleToPulseWidth(DS5_ZERO_OFFSET);

    DS3235[0].angle_90 = pulse_width1;
    DS3235[1].angle_90 = pulse_width2;
    DS3235[2].angle_90 = pulse_width3;
    DS3235[3].angle_90 = pulse_width4;
		DS3235[4].angle_90 = pulse_width5;

    // 设置初始化的PWM值
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (pulse_width1 / 20));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (pulse_width2 / 20));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (pulse_width3 / 20));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, (pulse_width4 / 20));
		
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, (pulse_width5 / 20));

    osDelay(1000);
}

void DS3235_Control(DS3235_Mode mode, int angle)
{
    switch (mode)
    {
    case MODE_FORWARD:
				DS3235_Angle_Init();
        break;
    case MODE_TURN:
        DS3235_SetAngle(1,  -angle );
        DS3235_SetAngle(2,  angle);
        DS3235_SetAngle(3,  angle);
        DS3235_SetAngle(4,  -angle);
        break;
    default:
        break;
    }
}
