#include "app_sliderarm.h"

// 标志位
uint8_t flag_arm_state = 0; // 抓取动作状态
//========================================================================
//=========================== 以下是滑轨臂控制相关 =============================
//========================================================================
void Class_SliderArm::TIM_Task_PeriodElapsedCallback()
{
    while (!flag_sliderarm_start)
    {
        vTaskDelay(10);
    }
    if (KFS_Count < 3)
    {
        Arm_Ready();
    }
    while (!flag_arm_state)
    {
        vTaskDelay(10);
    }
    switch (flag_arm_state)
    {
    case 1:
        {
            flag_arm_state = 0;
            Arm_Catch_DEG200();
            Arm_Receive_KFS();
            break;
        }
    case 2:
        {
            flag_arm_state = 0;
            Arm_Catch_0();
            Arm_Receive_KFS();
            break;
        }
    case 3:
        {
            flag_arm_state = 0;
            Arm_Catch_200();
            Arm_Receive_KFS();
            break;
        }
    case 4:
        {
            flag_arm_state = 0;
            Arm_Catch_400();
            Arm_Receive_KFS();
            break;
        }
    case 5:
        {
            flag_arm_state = 0;
            Arm_Get_Received();
            Arm_Put_200();
            break;
        }
    }
}

void Class_SliderArm::Arm_Ready()
{
    CubicPlanner_8009.Set_Target_t(0.f, 0.0f, 3.0f);
    CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 3.0f);
    Arm_Ready_Catch;
    vTaskDelay(3000);
}

void Class_SliderArm::Arm_Catch_DEG200()
{
    CubicPlanner_8009.Set_Target_t(2.0f, 0.0f, 1.0f);
    CubicPlanner_4310.Set_Target_t(5.85f, 0.0f, 1.0f);
    vTaskDelay(1000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_0()
{
    CubicPlanner_8009.Set_Target_t(1.7f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(5.45f, 0.0f, 2.0f);
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_200()
{
    CubicPlanner_8009.Set_Target_t(1.4f, 0.0f, 1.0f);
    CubicPlanner_4310.Set_Target_t(4.5f, 0.0f, 1.0f);
    vTaskDelay(1000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_400()
{
    CubicPlanner_8009.Set_Target_t(1.7f, 0.0f, 1.0f);
    CubicPlanner_4310.Set_Target_t(5.45f, 0.0f, 1.0f);
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Receive_KFS()
{
    CubicPlanner_8009.Set_Target_t(0.0f, 0.0f, 1.5f);
    vTaskDelay(1500);
    if (KFS_Count == 2)
    {
        CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 0.5f);
        vTaskDelay(500);
        return;
    }
    else if (KFS_Count == 0)
    {
        CubicPlanner_4310.Set_Target_t(10.0f, 10.0f, 1.0f);
        vTaskDelay(1000);
        CubicPlanner_4310.Set_Target_t(35.0f, 0.0f, 2.0f);
        vTaskDelay(2000);
    }
    else if (KFS_Count == 1)
    {
        CubicPlanner_4310.Set_Target_t(21.0f, 0.0f, 1.0f);
        vTaskDelay(1000);
    }

    if (If_Received)
    {
        KFS_Count++;
    }
    Arm_Release;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Put_200()
{
    // // 归位准备加速
    // CubicPlanner_8009.Set_Target_t(1.4f, 0.0f, 3.0f);
    // CubicPlanner_4310.Set_Target_t(38.0f, 0.0f, 3.0f);
    // vTaskDelay(3500);
    // // 加速冲击
    // CubicPlanner_4310.Set_Target_t(15.0f, -23.0f, 1.2f);
    // vTaskDelay(1200);
    // // 松开夹爪
    // Arm_Release;
    // // 减速停下
    // CubicPlanner_4310.Set_Target_t(12.0f, 0.0f, 0.3f);
    // vTaskDelay(2000);

    CubicPlanner_8009.Set_Target_t(0.3f, 0.0f, 1.5f);
    vTaskDelay(1500);
    Arm_Release;
    KFS_Count--;
    vTaskDelay(1500);
}

void Class_SliderArm::Arm_Get_Received()
{
    if (KFS_Count == 3)
    {
        return;
    }
    else if (KFS_Count == 1)
    {
        CubicPlanner_4310.Set_Target_t(33.0f, 0.0f, 2.5f);
        vTaskDelay(2500);
    }
    else if (KFS_Count == 2)
    {
        CubicPlanner_4310.Set_Target_t(21.0f, 0.0f, 1.0f);
        vTaskDelay(1000);
    }
    Arm_Catch;
    vTaskDelay(1000);
    CubicPlanner_4310.Set_Target_t(6.5f, -10.0f, 1.0f);
    vTaskDelay(1000);
    CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 2.0f);
    vTaskDelay(2000);
    CubicPlanner_8009.Set_Target_t(-0.3f, 0.0f, 0.8f);
    vTaskDelay(800);
    CubicPlanner_4310.Set_Target_t(1.5f, 0.0f, 2.5f);
    vTaskDelay(2500);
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
    motor_2006_clamp.Init(&hfdcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_ANGLE, 36.0f, 4.5f);
    motor_2006_clamp.PID_Omega.Init(5.0f, 0.05f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);
    motor_2006_clamp.PID_Angle.Init(9.0f, 0.0f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);

    // 达妙4310 8009初始化
    motor_4310.Init(&hfdcan2, 0x01, 0x11, Motor_DM_Control_Method_NORMAL_MIT, 40.0f, 30.0f, 10.0f, 10.261194f);
    motor_8009.Init(&hfdcan2, 0x02, 0x12, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 45.0f, 54.0f, 41.044777);
    motor_4310.Set_K_P(50.0f);
    motor_4310.Set_K_D(1.5f);
    motor_8009.Set_K_P(300.0f);
    motor_8009.Set_K_D(100.0f);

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
    // motor_4310.Set_Control_Torque(CubicPlanner_4310.Get_Out_Acc());
    motor_8009.Set_Control_Angle(CubicPlanner_8009.Get_Out_Pos());
    motor_8009.Set_Control_Omega(CubicPlanner_8009.Get_Out_Vel());
}

/**
 * @brief 定时器中断回调函数
 */
void Class_SliderArm::TIM_1ms_PeriodElapsedCallback()
{
    motor_2006_clamp.TIM_Calculate_PeriodElapsedCallback();
}
