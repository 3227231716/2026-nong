#include "hcsr04.h"
#include "tim.h"
#include "freertos.h"
#include "cmsis_os.h"
#include "math.h"

GPIO_TypeDef *TRIG_PORTS[5] = {GPIOF, GPIOE, GPIOE, GPIOC, GPIOB};
uint16_t TRIG_PINS[5] = {GPIO_PIN_1, GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_2, GPIO_PIN_1};

GPIO_TypeDef *ECHO_PORTS[5] = {GPIOF, GPIOE, GPIOE, GPIOB, GPIOC};
uint16_t ECHO_PINS[5] = {GPIO_PIN_0, GPIO_PIN_4, GPIO_PIN_12, GPIO_PIN_0, GPIO_PIN_3};

/* 通用距离输出：给贴墙、稳定判定等需要更平滑输入的模块使用 */
float dist[5];
/* 入垄检测专用距离输出：响应更快，仅供 Update_Ridge/Update_Ridge_Backward 使用 */
float ridge_dist[5];


float last_dist[5];

/* 一阶IIR低通系数: 越大越跟随新值，越小越平滑但响应更慢 */
#define HCSR04_LPF_ALPHA_RIDGE 0.800f
#define HCSR04_LPF_ALPHA_SMOOTH 0.600f

void Delay_us(uint16_t us)
{
    __HAL_TIM_SET_COUNTER(&htim4, 0);

    while (__HAL_TIM_GET_COUNTER(&htim4) < us);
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
    static float last[5] = {0};

    if (new == 0)
        return last[id];

    if (fabs(new - last[id]) > 200) // 超过100cm直接丢弃
        return last[id];

    last[id] = new;
    return new;
}

static float LowPass_Filter_With_State(uint8_t id, float input, float alpha, float *state, uint8_t *initialized)
{
    /* 可复用一阶低通核心：通过独立 state 实现“同一输入、不同滤波特性”并行输出 */
    // 首次赋值直接跟随输入，避免上电初始阶段被 0 拉低。
    if (!initialized[id])
    {
        state[id] = input;
        initialized[id] = 1;
        return state[id];
    }

    /* 一阶低通: y(k)=a*x(k)+(1-a)*y(k-1)，按通道选择 a 兼顾灵敏与平滑 */
    state[id] = alpha * input + (1.0f - alpha) * state[id];
    return state[id];
}

float LowPass_Filter(uint8_t id, float input)
{
    static float smooth_state[5] = {0};
    static uint8_t smooth_initialized[5] = {0};

    return LowPass_Filter_With_State(id, input,
                                     HCSR04_LPF_ALPHA_SMOOTH,
                                     smooth_state,
                                     smooth_initialized);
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

void HCSR04_Get_Value_Task(void *argument)
{
    /* 入垄专用滤波状态与通用滤波状态分离，防止相互影响 */
    static float ridge_state[5] = {0};
    static uint8_t ridge_initialized[5] = {0};

    for (;;)
    {
        for (int i = 0; i < 5; i++)
        {
            float d = Get_Distance(i);
            float d_smooth = LowPass_Filter((uint8_t)i, d);

            /* 默认输出走平滑通道，供贴墙/稳定判定等通用控制使用 */
            dist[i] = d_smooth;

            /* Update_Ridge 使用灵敏通道，仅对 0/1 提高响应，其他维持平滑值 */
            if ((i == 0) || (i == 1))
            {
                ridge_dist[i] = LowPass_Filter_With_State((uint8_t)i, d,
                                                          HCSR04_LPF_ALPHA_RIDGE,
                                                          ridge_state,
                                                          ridge_initialized);
            }
            else
            {
                ridge_dist[i] = d_smooth;
            }
            osDelay(5);
        }
    }
}
