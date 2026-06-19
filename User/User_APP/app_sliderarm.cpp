#include "app_sliderarm.h"

void Class_SliderArm::Init()
{
    motor_2006_clamp.Init(&hfdcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_ANGLE, 36.0f, 4.4f);
    motor_2006_clamp.PID_Omega.Init(5.0f, 0.05f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);
    motor_2006_clamp.PID_Angle.Init(9.0f, 0.0f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);
}

void Class_SliderArm::TIM_5ms_PeriodElapsedCallback()
{
    CubicPlanner_clamp.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    motor_2006_clamp.Set_Target_Angle(CubicPlanner_clamp.Get_Out_Pos());
}

void Class_SliderArm::TIM_1ms_PeriodElapsedCallback()
{
    motor_2006_clamp.TIM_Calculate_PeriodElapsedCallback();
}
