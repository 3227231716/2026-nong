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

#define HCSR04_LPF_ALPHA 0.650f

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
        uint32_t timeout = 0;

        while (HAL_GPIO_ReadPin(ECHO_PORTS[id], ECHO_PINS[id]) == GPIO_PIN_RESET)
        {
                if (timeout++ > 60000)  // 约60ms（自己调）
                        break;
}

    // 清零计数器
    __HAL_TIM_SET_COUNTER(&htim5, 0);

    // 启动定时器
    HAL_TIM_Base_Start(&htim5);

        timeout = 0;

        while (HAL_GPIO_ReadPin(ECHO_PORTS[id], ECHO_PINS[id]) == GPIO_PIN_SET)
        {
                if (timeout++ > 60000)  // 约60ms（自己调）
                        break;
        }

    // 读取计数值
    pulse_width = __HAL_TIM_GET_COUNTER(&htim5);

    // 停止定时器
    HAL_TIM_Base_Stop(&htim5);

    // 计算距离
    float distance = pulse_width * 0.017f;

    //        if(distance > 400 || distance <= 0)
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

    return buf[1]; // 返回中值
}



//
float Jump_Filter(uint8_t id, float new)
{
    static float last[4] = {0};

    if (new == 0)
        return last[id];

    if (fabs(new - last[id]) > 200) // 超过100cm直接丢弃
        return last[id];

    last[id] = new;
    return new;
}

float LowPass_Filter(uint8_t id, float input)
{
    static float y[4] = {0};
    static uint8_t initialized[4] = {0};

    // 首次赋值直接跟随输入，避免上电初始阶段被 0 拉低。
    if (!initialized[id])
    {
        y[id] = input;
        initialized[id] = 1;
        return y[id];
    }

    y[id] = HCSR04_LPF_ALPHA * input + (1.0f - HCSR04_LPF_ALPHA) * y[id];
    return y[id];
}
//
float Kalman_Filter(Kalman_t *k, float measurement)
{
    // 预测
    k->p = k->p + k->q;

    // 更新
    k->k = k->p / (k->p + k->r);
    k->x = k->x + k->k * (measurement - k->x);
    k->p = (1 - k->k) * k->p;

    return k->x;
}

Kalman_t kalman[4];

void Kalman_Init()
{
    for (int i = 0; i < 4; i++)
    {
        kalman[i].x = 0;
        kalman[i].p = 1;
        kalman[i].q = 5.5; // 调大更灵敏
        kalman[i].r = 100;  // 调大更平滑
    }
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
        Kalman_Init();
}

uint8_t id = 0;
void HCSR04_GetValue()
{
}
void HCSR04_Get_Value_Task(void *argument)
{
    for (;;)
    {
        for (int i = 0; i < 4; i++)
        {
            float d = Get_Distance(i);

//            d = Jump_Filter(i, d);            // ① 去异常
            d = LowPass_Filter(i, d);         // ② 低通平滑
//            d = Kalman_Filter(&kalman[i], d); // ② 平滑   	
            dist[i] = d;
            osDelay(10);
        }
    }
}
