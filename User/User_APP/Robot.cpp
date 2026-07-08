/**
 * @file robot.cpp
 * @brief 人机交互控制逻辑
 */

/* Includes ------------------------------------------------------------------*/
#include "Robot.h"

// 启动标志位
uint8_t flag_weaponhead_start = 0;
uint8_t flag_sliderarm_start = 1;

/**
 * @brief 控制交互端初始化
 */
void Class_Robot::Init()
{
    // 取头初始化
    WeaponHead.Init();

    // 滑轨臂初始化
    SliderArm.Init();
}

void Class_Robot::WeapponHead_SliderArm_Init_Pos()
{
    // 滑轨臂初始化
    SliderArm.CubicPlanner_4310.Set_Target_t(5.1f, 0.0f, 2.0f);
    SliderArm.CubicPlanner_8009.Set_Target_t(-0.5f, 0.0f, 2.0f);

    // 取头初始化
    Gripper_Release;
    WeaponHead.CubicPlanner_x.Set_Target_t(GRIPPER_READY_ANGLE_X, 0.0f, 2.0f);
    WeaponHead.CubicPlanner_z.Set_Target_t(GRIPPER_READY_ANGLE_Z, 0.0f, 2.0f);
    WeaponHead.CubicPlanner_dm.Set_Target_t(0.0f, 0.0f, 2.0f);
}

/**
 * @brief TIM定时器中断定期检测模块是否存活
 *
 */
void Class_Robot::Task_100ms_Alive_PeriodElapsedCallback()
{

}

