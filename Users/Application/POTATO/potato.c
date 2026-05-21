#include "potato.h"
#include "dm_motor.h"
#include "DS3235.h"
#include "can_motor_user.h"
#include "Chassis.h"
#include "freertos.h"
#include "cmsis_os.h"

uint16_t claw_motor_time = 0;
uint8_t claw_switch_flag = 0;
/* 仅在转向状态生效: 1 表示转向电机速度降为 1/5 */
uint8_t turn_slow_flag = 0;

float claw_angle ;

#define CLAW_GRAB_COOLDOWN_MS 1500U

static uint32_t last_grab_finish_tick = 0;
static uint8_t grab_cooldown_armed = 0;

static uint8_t Is_Turn_Mode(Chassis_Mode mode)
{
    return ((mode == MODE_TURN_RIGHT) || (mode == MODE_TURN_LEFT));
}

static uint8_t Grab_Cooldown_Ready(void)
{
    if (grab_cooldown_armed == 0U)
    {
        return 1U;
    }

    return ((HAL_GetTick() - last_grab_finish_tick) >= CLAW_GRAB_COOLDOWN_MS);
}

static void Claw_Grab(void)
{
    /* 机械臂前伸到抓取位 */
		can_motor_set_rel_angle(&m_0x201_can2,claw_angle);
    can_motor_set_rel_angle(&m_0x202_can2, 10500);
    osDelay(1500);

    /* 舵机闭合夹爪 */
    DS3235_SetServo5Angle(50);
    osDelay(1500);

    /* 收回抓取机构并抬升/搬运 */
    can_motor_set_rel_angle(&m_0x202_can2, -10500);
		osDelay(500);
    can_motor_set_rel_angle(&m_0x201_can2, 28500 - claw_angle);
    osDelay(2000);

    /* 完成抓取后的夹持角度 */
    DS3235_SetServo5Angle(150);
}

static void Claw_Return(void)
{
    /* 给机械结构留缓冲时间后回零 */
    osDelay(500);
    can_motor_set_rel_angle(&m_0x201_can2, -28500);
    osDelay(1500);

    /* 夹爪回到待机角度 */
    DS3235_SetServo5Angle(120);
		osDelay(500);

    /* 动作结束后停止电机输出 */
    can_motor_stop(&m_0x202_can2);
    can_motor_stop(&m_0x201_can2);
}

void Claw_Grab_And_Return(void)
{
    Claw_Grab();
    Claw_Return();
}

void Potato_Get_Value(void)
{
    Chassis_Mode mode_now = Chassis_GetMode();
    uint8_t allow_grab_by_mode = Is_Turn_Mode(mode_now);

    /* openmv_data 非 0 且 >250 时，进入转向减速模式 */
    if ((openmv_xdata != 0U) && (openmv_xdata > 250U))
    {
        turn_slow_flag = 1;
    }
    else
    {
        turn_slow_flag = 0;
    }

    /* 仅在左右转状态下，且 x 在 150~200 才允许触发抓取流程 */
    if (allow_grab_by_mode && (openmv_xdata > 150) && (openmv_xdata < 200))
    {
        claw_switch_flag = 2;
    }
    else
    {
        claw_switch_flag = 0;
    }
}

void Claw_Control(void)
{
    /* 保存抓取前模式，用于抓取后恢复右转/左转流程 */
    Chassis_Mode prev_mode = Chassis_GetMode();
    uint8_t is_turning = Is_Turn_Mode(prev_mode);

    /* 非左右转状态下禁止抓取，避免前进/后退阶段误触发 */
    if (!is_turning)
    {
        claw_switch_flag = 0;
        return;
    }

    /* 抓取完成后需要经历一段底盘运行时间，才允许下一次抓取 */
    if (!Grab_Cooldown_Ready())
    {
        claw_switch_flag = 0;
        return;
    }

    /* 任一识别区间触发同一套抓取并返回流程 */
    switch (claw_switch_flag)
    {
    case 2:
        /* 抓取动作期间先停车，避免底盘与机械臂并行动作冲突 */
        DM_2325_Stop();
				
				if (openmv_xdata > 150 && openmv_xdata < 200)
				{
					Potato_Get_Value_y();
					Claw_Grab_And_Return();
                    last_grab_finish_tick = HAL_GetTick();
                    grab_cooldown_armed = 1U;
				}

        /* 抓取完成后回到抓取前的转向模式继续执行 */
        Chassis_SetMode(prev_mode);

        claw_switch_flag = 0;
        break;
    default:
        break;
    }
}



void Potato_Get_Value_y(void)
{

    if (openmv_ydata > 110 && openmv_ydata < 120)
    {
				claw_switch_flag = 1;
				claw_angle = 2000;
    }

    else if (openmv_ydata > 120 && openmv_ydata < 130)
    {
        claw_switch_flag = 2;
				claw_angle = 1000;
    }
    else
    {
        claw_switch_flag = 0;
				claw_angle = 0;
    }
}

