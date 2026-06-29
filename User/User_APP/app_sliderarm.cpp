#include "app_sliderarm.h"

// 标志位
uint8_t flag_arm_state = 0; // 抓取动作状态
//========================================================================
//=========================== 以下是滑轨臂控制相关 =============================
//========================================================================
void Class_SliderArm::TIM_Task_PeriodElapsedCallback()
{
    Arm_Ready();
    while (!flag_arm_state)
    {
        vTaskDelay(10);
    }
    switch (flag_arm_state)
    {
    case 1:
        {
            Arm_Catch_DEG200();
            break;
        }
    case 2:
        {
            Arm_Catch_0();
            break;
        }
    case 3:
        {
            Arm_Catch_200();
            break;
        }
    case 4:
        {
            Arm_Catch_400();
            break;
        }
    }
    Arm_Receive_KFS();
}

void Class_SliderArm::Arm_Ready()
{
    CubicPlanner_8009.Set_Target_t(0.0f, 0.0f, 1.0f);
    CubicPlanner_4310.Set_Target_t(0.0f, 0.0f, 2.0f);
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_DEG200()
{
    CubicPlanner_8009.Set_Target_t(2.0f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(-32.0f, 0.0f, 2.0f);
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_0()
{
    CubicPlanner_8009.Set_Target_t(1.5f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(-34.0f, 0.0f, 2.0f);
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_200()
{
    CubicPlanner_8009.Set_Target_t(1.0f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(-36.0f, 0.0f, 2.0f);
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_400()
{
    CubicPlanner_8009.Set_Target_t(0.5f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(-36.0f, 0.0f, 2.0f);
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Receive_KFS()
{
    CubicPlanner_8009.Set_Target_t(0.0f, 0.0f, 1.0f);
    vTaskDelay(1000);
    if (KFS_Count == 2)
    {
        CubicPlanner_4310.Set_Target_t(-34.0f, 0.0f, 0.5f);
        return;
    }
    else if (KFS_Count == 0)
    {
        CubicPlanner_4310.Set_Target_t(0.0f, 0.0f, 2.0f);
    }
    else if (KFS_Count == 1)
    {
        CubicPlanner_4310.Set_Target_t(-10.0f, 0.0f, 2.0f);
    }

    if (If_Received)
    {
        KFS_Count++;
    }
}

//========================================================================
//=========================== 以下是滑轨臂硬件相关 =============================
//========================================================================
/**
 * @brief 初始化
 */
void Class_SliderArm::Init()
{
    // 大疆2006初始化
    motor_2006_clamp.Init(&hfdcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_ANGLE, 36.0f, 4.4f);
    motor_2006_clamp.PID_Omega.Init(5.0f, 0.05f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);
    motor_2006_clamp.PID_Angle.Init(9.0f, 0.0f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);

    // 达妙4310 8009初始化
    motor_4310.Init(&hfdcan2, 0x01, 0x11, Motor_DM_Control_Method_NORMAL_MIT, 40.0f, 30.0f, 10.0f, 10.261194f);
    motor_8009.Init(&hfdcan2, 0x02, 0x12, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 45.0f, 54.0f, 41.044777);
    motor_4310.Set_K_P(20.0f);
    motor_4310.Set_K_D(1.0f);
    motor_8009.Set_K_P(100.0f);
    motor_8009.Set_K_D(40.0f);

    // 上电保存零点
    motor_4310.FDCAN_Send_Enter();
    HAL_Delay(200);
    CubicPlanner_4310.CubicPlanner_Reset(motor_4310.Get_Now_Angle());
    motor_8009.FDCAN_Send_Enter();
    HAL_Delay(200);
    CubicPlanner_8009.CubicPlanner_Reset(motor_8009.Get_Now_Angle());
}

/**
 * @brief 定时器中断回调函数
 */
void Class_SliderArm::TIM_5ms_PeriodElapsedCallback()
{
    CubicPlanner_clamp.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_4310.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_8009.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);

    motor_2006_clamp.Set_Target_Angle(CubicPlanner_clamp.Get_Out_Pos());
    motor_4310.Set_Control_Angle(CubicPlanner_4310.Get_Out_Pos());
    motor_4310.Set_Control_Omega(CubicPlanner_4310.Get_Out_Vel());
    motor_8009.Set_Control_Angle(CubicPlanner_8009.Get_Out_Pos());
    motor_8009.Set_Control_Omega(CubicPlanner_8009.Get_Out_Vel());
}

/**
 * @brief 定时器中断回调函数
 */
void Class_SliderArm::TIM_1ms_PeriodElapsedCallback()
{
    motor_2006_clamp.TIM_Calculate_PeriodElapsedCallback();
    motor_4310.TIM_Send_PeriodElapsedCallback();
    vTaskDelay(1);
    motor_8009.TIM_Send_PeriodElapsedCallback();
    vTaskDelay(1);
}
