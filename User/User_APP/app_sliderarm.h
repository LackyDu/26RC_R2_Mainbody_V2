#ifndef __APP_SLIDERARM_H
#define __APP_SLIDERARM_H

#include "dvc_motor_dm_h7.h"
#include "dvc_motor_dji_h7.h"
#include "alg_CubicPlanner.h"

class Class_SliderArm
{
public:
    Class_Motor_DJI_C610 motor_2006_clamp;
    Class_Motor_DM_Normal motor_4310;
    Class_Motor_DM_Normal motor_8006;
    Class_CubicPlanner CubicPlanner_clamp;
    Class_CubicPlanner CubicPlanner_4310;
    Class_CubicPlanner CubicPlanner_8006;

    void Init();
    void TIM_1ms_PeriodElapsedCallback();
    void TIM_5ms_PeriodElapsedCallback();
};

#endif
