#include "hcsr04.h"
#include "tim.h"
#include "freertos.h"
#include "cmsis_os.h"
#include "math.h"

GPIO_TypeDef *TRIG_PORTS[4] = {GPIOF, GPIOE, GPIOE, GPIOC};
uint16_t TRIG_PINS[4] = {GPIO_PIN_1, GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_2};

GPIO_TypeDef *ECHO_PORTS[4] = {GPIOF, GPIOE, GPIOE, GPIOB};
uint16_t ECHO_PINS[4] = {GPIO_PIN_0, GPIO_PIN_4, GPIO_PIN_12, GPIO_PIN_0};

float dist[4];
float last_dist[4];

void Delay_us(uint16_t us)
{
    __HAL_TIM_SET_COUNTER(&htim4, 0);

    while (__HAL_TIM_GET_COUNTER(&htim4) < us)
        ;
}

void HCSR04_Init(void)
{
    HAL_TIM_Base_Start(&htim4);
}

float Get_Distance(uint8_t id)
{
    //    if (id>=4)return 0;

    uint32_t pulse_width = 0;
    // 发送10us触发脉冲
    HAL_GPIO_WritePin(TRIG_PORTS[id], TRIG_PINS[id], GPIO_PIN_SET);
    Delay_us(10);
    HAL_GPIO_WritePin(TRIG_PORTS[id], TRIG_PINS[id], GPIO_PIN_RESET);

    // 等待Echo变高
    uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(ECHO_PORTS[id], ECHO_PINS[id]) == GPIO_PIN_RESET)
    {
        if (HAL_GetTick() - start > 50)
            break;
    }

    // 清零计数器
    __HAL_TIM_SET_COUNTER(&htim5, 0);

    // 启动定时器
    HAL_TIM_Base_Start(&htim5);

    start = HAL_GetTick();

    // 等待Echo变低
    while (HAL_GPIO_ReadPin(ECHO_PORTS[id], ECHO_PINS[id]) == GPIO_PIN_SET)
    {
        if (HAL_GetTick() - start > 50)
            break;
    }

    // 读取计数值
    pulse_width = __HAL_TIM_GET_COUNTER(&htim5);

    // 停止定时器
    HAL_TIM_Base_Stop(&htim5);

    // 计算距离
    float distance = pulse_width * 0.017f;

    //		if(distance > 400 || distance <= 0)
    //        distance = last_dist[id];
    //    else
    //        last_dist[id] = distance;

    //    if(distance < 2 || distance > 400)
    //        return 0;

    return distance;
}

float Median_Filter(uint8_t id)
{
    float buf[3];

    for (int i = 0; i < 3; i++)
    {
        buf[i] = Get_Distance(id);
        osDelay(5);
    }

    // 排序
    for (int i = 0; i < 2; i++)
    {
        for (int j = i + 1; j < 3; j++)
        {
            if (buf[i] > buf[j])
            {
                float temp = buf[i];
                buf[i] = buf[j];
                buf[j] = temp;
            }
        }
    }

    return buf[2]; // 返回中值
}

float Jump_Filter(uint8_t id, float new_value)
{
    if (dist[id] == 0)
    {
        last_dist[id] = new_value;
        return new_value;
    }

    if (fabs(new_value - last_dist[id]) > 200) // 50cm跳变
    {
        return last_dist[id];
    }

    last_dist[id] = new_value;
    return new_value;
}

void HCSR04_Get_Value_Task(void *argument);
osThreadId_t HCSR04_Get_Value_TaskHandle;

const osThreadAttr_t HCSR04_Get_Value_Task_attributes = {
    .name = "HCSR04_Get_Value_Task",
    .stack_size = 512,
    .priority = (osPriority_t)osPriorityNormal1,
};

void HCSR04_Get_Value_Task_Init(void)
{
    HCSR04_Get_Value_TaskHandle = osThreadNew(HCSR04_Get_Value_Task, NULL, &HCSR04_Get_Value_Task_attributes);
    HCSR04_Init();
}

uint8_t id = 0;
void HCSR04_GetValue()
{
}
void HCSR04_Get_Value_Task(void *argument)
{
    for (;;)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            float distance;
            // 中值滤波
            distance = Jump_Filter(i, 50);
            distance = Median_Filter(i);
            dist[i] = distance;
            osDelay(5);
        }
    }
}
