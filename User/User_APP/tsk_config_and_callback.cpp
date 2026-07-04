/**
 * @file tsk_config_and_callback.cpp
 * @brief 用来存放初始化个人定义的回调函数
 *
 */
/* Includes start ------------------------------------------------------------------*/
// .Cpp file:
#include "tsk_config_and_callback.h"         // 包含自定义的头文件

// 添加 .cpp 的头文件
#include "drv_tim_h7.h"
#include "dvc_motor_dji_h7.h"
#include "drv_fdcan_h7.h"
#include "Robot.h"
#include "app_weaponhead.h"
#include "app_sliderarm.h"

// .C file:
extern "C" {
// 使用 C 语言链接方式
#include "UART_DMA_h7.h"
#include "vofa.h"
#include "vofa_setting.h"
#include "stdint.h"
#include "cmsis_os.h"
}

/* Includes end ------------------------------------------------------------------*/

/* 全局初始化完成标志位 ---------------------------------------------------------*/
volatile bool init_finished = false;
volatile bool music_flag = 0;
volatile bool init_flag = 0;
volatile bool ring_flag = 0;
/* 全局共享变量 ---------------------------------------------------------*/

//机器人战车 ———— R2！
Class_Robot R2;
/**
 * @brief FDCAN1 回调函数
 * @param FDCAN_RxMessage FDCAN1 收到的消息
 */
void Device_FDCAN1_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    // FDCAN: 标准帧 = FDCAN_STANDARD_ID，扩展帧 = FDCAN_EXTENDED_ID
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID) //判断是否为标准帧
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x201):
            {
                R2.WeaponHead.motor_2006_x.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x202):
            {
                R2.WeaponHead.motor_2006_z.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x203):
            {
                R2.SliderArm.motor_2006_clamp.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
    else if (FDCAN_RxMessage->Header.IdType == FDCAN_EXTENDED_ID) //判断是否为扩展帧（VESC）
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        default:
            break;
        }
    }
}

/**
 * @brief FDCAN2 回调函数
 * @param FDCAN_RxMessage FDCAN2 收到的消息
 */
void Device_FDCAN2_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    // FDCAN: 标准帧 = FDCAN_STANDARD_ID，扩展帧 = FDCAN_EXTENDED_ID
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID) //判断是否为标准帧 —— RM2006/3508/6020,DM电机
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x01):
            {
                R2.SliderArm.motor_4310.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x02):
            {
                R2.SliderArm.motor_8009.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case(0x04):
            {
                R2.WeaponHead.motor_dm.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
    else if (FDCAN_RxMessage->Header.IdType == FDCAN_EXTENDED_ID) //判断是否为扩展帧（VESC）
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        default:
            break;
        }
    }
}

void Device_FDCAN3_Callback(Struct_FDCAN_Rx_Buffer* FDCAN_RxMessage)
{
    // FDCAN: 标准帧 = FDCAN_STANDARD_ID，扩展帧 = FDCAN_EXTENDED_ID
    if (FDCAN_RxMessage->Header.IdType == FDCAN_STANDARD_ID) //判断是否为标准帧 —— RM2006/3508/6020,DM电机
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        case (0x01):
            {
                R2.WeaponHead.briter_x.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        case (0x02):
            {
                R2.WeaponHead.briter_z.FDCAN_RxCpltCallback(FDCAN_RxMessage->Data);
                break;
            }
        default:
            break;
        }
    }
    else if (FDCAN_RxMessage->Header.IdType == FDCAN_EXTENDED_ID) //判断是否为扩展帧（VESC）
    {
        switch (FDCAN_RxMessage->Header.Identifier)
        {
        default:
            break;
        }
    }
}

/**
 * @brief 初始化任务
 */
void Task_Init()
{
    HAL_Delay(2000);

    // FDCAN 总线初始化
    FDCAN_Init(&hfdcan1, Device_FDCAN1_Callback);
    FDCAN_Init(&hfdcan2, Device_FDCAN2_Callback);
    FDCAN_Init(&hfdcan3, Device_FDCAN3_Callback);

    // UART DMA初始化
    UART_DMA_Receive_init(&huart1, buffer_receive_1, buffer_receive_length_1); //配置串口1接收VOFA+
    UART_DMA_Receive_init(&huart2, buffer_receive_2, buffer_receive_length_2); //485发射端
    UART_DMA_Receive_init(&huart7, buffer_receive_7, buffer_receive_length_7); //取头臂视觉
    UART_DMA_Receive_init(&huart10, buffer_receive_10, buffer_receive_length_10); //机械臂视觉

    // 使能调度时钟
    HAL_TIM_Base_Start_IT(&htim5);

    // PWM初始化
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);

    // 机器人战车!初始化
    R2.Init();

    // 初始化上电位置
    R2.WeapponHead_SliderArm_Init_Pos();

    init_finished = true;
    init_flag = true;
    music_flag = true;
}

/**
 * @brief 存活检测函数10Hz
 */
void Alive_Detect_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        /*--------------------------code begin--------------------------*/
        if (init_finished)
        {
            R2.Task_100ms_Alive_PeriodElapsedCallback();
        }
        /*--------------------------code end--------------------------*/
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    }
}

/**
 * @brief Vofa串口数据发送任务 50Hz
 */
void Vofa_Transmit_Task(void* argument)
{
    /* 初始化为当前系统时间 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        tempFloat[0] = R2.SliderArm.motor_4310.Get_Now_Angle();
        tempFloat[1] = R2.SliderArm.CubicPlanner_4310.Get_Out_Pos();
        tempFloat[2] = R2.SliderArm.motor_2006_clamp.Get_Now_Current();
        tempFloat[3] = R2.WeaponHead.briter_x.Get_Now_Angle();
        tempFloat[4] = R2.WeaponHead.briter_z.Get_Now_Angle();
        tempFloat[5] = flag_pick_begin;
        tempFloat[6] = flag_assemble_begin;
        tempFloat[7] = flag_vision_receive;
        tempFloat[8] = flag_assemble_over;

        Vofa_Transmit(&huart1, 9);

        //光通信模块发送
        // R2.Optical_Module.Transmit();
        // UART_DMA_Receive_init(&huart2, buffer_receive_2, buffer_receive_length_2);//485发射端

        /*--------------------------code end--------------------------*/
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
    }
}

/**
 * @VOFA控制 10Hz
 */
void Vofa_Control_Task(void* argument)
{
    while (1)
    {
        // R2.SliderArm.CubicPlanner_clamp.Set_Target_v(Vofa_Slider1, 0.0f, 12.0f);
        // R2.SliderArm.CubicPlanner_4310.Set_Target_v(Vofa_Slider2, 0.0f, 12.0f);
        flag_catch_state = Vofa_Slider3;
        flag_put_state = Vofa_Slider4;
        // if (VofaData[16])//按键2
        // {
        //     R2.WeaponHead.briter_x.Set_Angle_Zero();
        //     R2.WeaponHead.briter_z.Set_Angle_Zero();
        // }
        vTaskDelay(100);
    }
}

/**
 * @取头逻辑 200Hz
 */
void Get_WeaponHead_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        R2.WeaponHead.TIM_Task_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * 滑轨臂 200Hz
 */
void SliderArm_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        R2.SliderArm.TIM_Task_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @brief 蜂鸣器任务,阴乐任务
 */
void Buzzer_Task(void* argument)
{
    while (1)
    {
        if (init_flag)
        {
            R2.Buzzer.After_Initialization();
            init_flag = 0;
        }
        if (music_flag)
        {
            R2.Buzzer.See_You_Again();
            music_flag = 0;
        }
        if (ring_flag)
        {
            R2.Buzzer.Ring_once();
            ring_flag = 0;
        }
        vTaskDelay(50);
    }
}

/**
 * @轨迹规划 200Hz
 */
void Planner_Calculate_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        R2.WeaponHead.TIM_5ms_PeriodElapsedCallback();
        R2.SliderArm.TIM_5ms_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/**
 * @brief 大疆PID计算及CAN发送任务,1000Hz
 */
void PID_DJ_Calculate_Task(void* argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        R2.WeaponHead.TIM_1ms_PeriodElapsedCallback();
        R2.SliderArm.TIM_1ms_PeriodElapsedCallback();
        TIM_1ms_FDCAN_PeriodElapsedCallback();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

/**
 * @brief 达妙CAN发送任务
 */
void PID_DM_Calculate_Task(void* argument)
{
    while (1)
    {
        R2.WeaponHead.motor_dm.TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        R2.SliderArm.motor_4310.TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
        R2.SliderArm.motor_8009.TIM_Send_PeriodElapsedCallback();
        vTaskDelay(1);
    }
}

//C++ 接口————.c内执行.cpp的接口函数，勿删
void cpp_H7_HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    H7_HAL_TIM_PeriodElapsedCallback(htim);
}

//C++ 接口————.c内执行.cpp的接口函数，勿删
void cpp_get_optical_module_data(uint8_t* buffer, uint8_t length)
{
    R2.Optical_Module.Receive(buffer, length);
}
