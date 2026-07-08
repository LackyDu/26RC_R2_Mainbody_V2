#ifndef __APP_SLIDERARM_H
#define __APP_SLIDERARM_H

#include "dvc_motor_dm_h7.h"
#include "dvc_motor_dji_h7.h"
#include "chassis_communication.h"
#include "alg_CubicPlanner.h"
#include "cmsis_os.h"

#define Arm_Ready_Catch CubicPlanner_clamp.Set_Target_t(0.0f, 0.0f, 1.0f)
#define Arm_Catch CubicPlanner_clamp.Set_Target_t(3.5f, 0.0f, 1.0f)
#define Arm_Release CubicPlanner_clamp.Set_Target_t(2.3f, 0.0f, 1.0f)
#define If_Received  motor_2006_clamp.Get_Now_Current() > 4.0f ? true : false

extern uint8_t flag_catch_state;
extern uint8_t flag_put_state;
extern uint8_t flag_sliderarm_start;
extern volatile bool ring_flag;

class Class_SliderArm
{
public:
    Class_Motor_DJI_C610 motor_2006_clamp;
    Class_Motor_DM_Normal motor_4310;
    Class_Motor_DM_Normal motor_8009;
    Class_CubicPlanner CubicPlanner_clamp;
    Class_CubicPlanner CubicPlanner_4310;
    Class_CubicPlanner CubicPlanner_8009;

    void TIM_Task_PeriodElapsedCallback();
    void Arm_Ready();
    void Arm_Catch_DEG200();
    void Arm_Catch_0();
    void Arm_Catch_200();
    void Arm_Catch_400();
    void Arm_Receive_KFS();
    void Arm_Get_Received();
    void Arm_Put_200();
    void Init();
    void TIM_1ms_PeriodElapsedCallback();
    void TIM_5ms_PeriodElapsedCallback();

//private:
    uint8_t KFS_Count = 0;
};

#endif
