#include "app_sliderarm.h"

// 标志位
uint8_t flag_catch_state = 0; // 抓取动作状态
uint8_t flag_put_state = 0; // 放置动作状态
//========================================================================
//=========================== 以下是滑轨臂控制相关 =============================
//========================================================================
void Class_SliderArm::TIM_Task_PeriodElapsedCallback()
{
    // 取KFS调用
    if (flag_catch_state && KFS_Count < 2)
    {
        switch (flag_catch_state)
        {
        // -200
        case 1:
            {
                Arm_Catch_DEG200();
                break;
            }
        // 0
        case 2:
            {
                Arm_Catch_0();
                break;
            }
        // 200
        case 3:
            {
                Arm_Catch_200();
                break;
            }
        // 400
        case 4:
            {
                Arm_Catch_400();
                break;
            }
        }

        // 给底盘发送动作完成
        uint8_t buffer[3] = {CHASSIS_TX_HEADER, 0x05,CHASSIS_TX_TAIL};
        HAL_UART_Transmit(&huart10, buffer, 3, 0xff);
        ring_flag = 1;

        Arm_Receive_KFS();
        flag_catch_state = 0;
    }
    if (flag_put_state && KFS_Count > 0)
    {
        Arm_Get_Received();
        Arm_Put_200();

        // 给底盘发送存放完成
        uint8_t buffer [3] = {CHASSIS_TX_HEADER, 0x07,CHASSIS_TX_TAIL};
        HAL_UART_Transmit(&huart10, buffer, 3, 0xff);

        // 清空标志位
        flag_put_state = 0;
    }
}

void Class_SliderArm::Arm_Catch_DEG200()
{
    CubicPlanner_8009.Set_Target_t(2.0f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(5.85f, 0.0f, 2.0f);
    Arm_Ready_Catch;
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_0()
{
    CubicPlanner_8009.Set_Target_t(1.7f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(5.45f, 0.0f, 2.0f);
    Arm_Ready_Catch;
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_200()
{
    CubicPlanner_8009.Set_Target_t(1.4f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(4.5f, 0.0f, 2.0f);
    Arm_Ready_Catch;
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Catch_400()
{
    CubicPlanner_8009.Set_Target_t(1.4f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(4.5f, 0.0f, 2.0f);
    Arm_Ready_Catch;
    vTaskDelay(2000);
    Arm_Catch;
    vTaskDelay(1000);
}

void Class_SliderArm::Arm_Receive_KFS()
{
    // 机械臂竖起
    CubicPlanner_8009.Set_Target_t(0.0f, 0.0f, 2.0f);
    vTaskDelay(1500);

    // 存满了手持
    if (KFS_Count == 1)
    {
        CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 1.0f);
        vTaskDelay(1000);
        if (If_Received)
        {
            KFS_Count++;
        }
    }

    // 空的时候存下面
    else if (KFS_Count == 0)
    {
        // 放置到位
        CubicPlanner_4310.Set_Target_t(10.0f, 5.0f, 1.5f);
        vTaskDelay(1500);
        CubicPlanner_4310.Set_Target_t(33.0f, 0.0f, 2.0f);
        vTaskDelay(2000);

        // 松夹爪
        if (If_Received)
        {
            KFS_Count++;
        }
        Arm_Release;
        vTaskDelay(1000);

        // 恢复准备状态
        CubicPlanner_4310.Set_Target_t(10.0f, -5.0f, 2.0f);
        vTaskDelay(2000);
        CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 1.5f);
        vTaskDelay(1500);
    }
}

void Class_SliderArm::Arm_Put_200()
{
    CubicPlanner_8009.Set_Target_t(0.3f, 0.0f, 1.5f);
    vTaskDelay(1500);
    Arm_Release;
    KFS_Count--;
    vTaskDelay(1800);
    CubicPlanner_8009.Set_Target_t(0.0f, 0.0f, 2.0f);
    CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 2.0f);
    vTaskDelay(2000);

}

void Class_SliderArm::Arm_Get_Received()
{
    // 手上有不用取 直接放
    if (KFS_Count == 2)
    {
        CubicPlanner_8009.Set_Target_t(-0.1f, 0.0f, 0.8f);
        vTaskDelay(800);
        CubicPlanner_4310.Set_Target_t(1.5f, 0.0f, 2.5f);
        vTaskDelay(2500);
    }
    else if (KFS_Count == 1)
    {
        // 爪子张开
        Arm_Release;
        vTaskDelay(500);
        CubicPlanner_4310.Set_Target_t(10.0f, 5.0f, 1.5f);
        vTaskDelay(1500);
        CubicPlanner_4310.Set_Target_t(33.0f, 0.0f, 2.0f);
        vTaskDelay(2000);
        Arm_Catch;
        vTaskDelay(1000);
        CubicPlanner_4310.Set_Target_t(10.0f, 0.0f, 2.0f);
        vTaskDelay(2000);
        CubicPlanner_8009.Set_Target_t(-0.1f, 0.0f, 0.8f);
        vTaskDelay(800);
        CubicPlanner_4310.Set_Target_t(1.5f, 0.0f, 2.5f);
        vTaskDelay(2500);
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
