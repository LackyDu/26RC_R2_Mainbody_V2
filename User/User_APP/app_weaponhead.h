#ifndef __APP_WEAPONHEAD_H
#define __APP_WEAPONHEAD_H

#include "tsk_config_and_callback.h"
#include "dvc_motor_dji_h7.h"
#include "dvc_motor_dm_h7.h"
#include "alg_CubicPlanner.h"
#include "usart.h"
#include "chassis_communication.h"
#include "cmsis_os.h"

#define Gripper_Catch HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
#define Gripper_Release HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET);
#define GRIPPER_READY_ANGLE_X 50.0f
#define GRIPPER_READY_ANGLE_Z 32.0f
#define GRIPPER_READY_ANGLE_DM -1.5f
#define GRIPPER_CATCH_ANGLE_DM -1.61f
#define GRIPPER_ASSEMBLE_ANGLE_X 35.0f
#define GRIPPER_ASSEMBLE_ANGLE_Z 3.0f
#define GRIPPER_ASSEMBLE_ANGLE_DM -0.02f
#define DIS_TO_RAG (2 * PI / 4.0f)

extern uint8_t flag_weaponhead_start;

class Class_WeaponHead
{
public:
    Class_Motor_DJI_C610 motor_2006_x;
    Class_Motor_DJI_C610 motor_2006_z;
    Class_Motor_DM_Normal motor_dm;

    Class_Briter_CAN_Encoder briter_x;
    Class_Briter_CAN_Encoder briter_z;

    Class_CubicPlanner CubicPlanner_x;
    Class_CubicPlanner CubicPlanner_z;
    Class_CubicPlanner CubicPlanner_dm;

    void Init();
    void TIM_5ms_PeriodElapsedCallback();
    void TIM_1ms_PeriodElapsedCallback();
    void TIM_Task_PeriodElapsedCallback();
};

#endif
