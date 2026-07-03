#include "app_weaponhead.h"

//========================================================================
//=========================== 以下是夹爪控制相关 =============================
//========================================================================

// 标志位
uint8_t flag_pick_begin = 0; // 开始抓取
uint8_t flag_assemble_begin = 0; // 开始对接
uint8_t flag_assemble_over = 0; // 对接完成
uint8_t flag_vision_receive = 0; // 收到视觉坐标数据
// 视觉坐标
float vision_pos_x = 0;

void Class_WeaponHead::TIM_Task_PeriodElapsedCallback()
{
    while (!flag_weaponhead_start)
    {
        vTaskDelay(10);
    }
    // 准备状态
    Gripper_Release;
    CubicPlanner_x.Set_Target_t(GRIPPER_READY_ANGLE_X, 0.0f, 0.6f);
    CubicPlanner_z.Set_Target_t(GRIPPER_READY_ANGLE_Z, 0.0f, 0.6f);
    CubicPlanner_dm.Set_Target_t(GRIPPER_READY_ANGLE_DM, 0.0f, 0.6f);
    // 等待抓取指令
    while (!(flag_pick_begin && Math_Abs(briter_x.Get_Now_Angle() - GRIPPER_READY_ANGLE_X) < 5.0f && Math_Abs(briter_z.Get_Now_Angle() - GRIPPER_READY_ANGLE_Z) < 5.0f && Math_Abs(motor_dm.Get_Now_Angle() - GRIPPER_READY_ANGLE_DM) < 0.5f))
    {
        vTaskDelay(10);
    }
    flag_pick_begin = 0;
    // 开始抓取
    CubicPlanner_dm.Set_Target_t(GRIPPER_CATCH_ANGLE_DM, 0.0f, 0.1f);
    vTaskDelay(100);
    Gripper_Catch;
    vTaskDelay(400);
    CubicPlanner_dm.Set_Target_t(GRIPPER_ASSEMBLE_ANGLE_DM, 0.0f, 0.3f);
    vTaskDelay(300);
    // 给底盘发送取头完成信号
    uint8_t buffer1[3] = {CHASSIS_TX_HEADER, 0x01,CHASSIS_TX_TAIL};
    HAL_UART_Transmit(&huart10, buffer1, 3, 0xff);
    // 移动到对接位置
    CubicPlanner_x.Set_Target_t(GRIPPER_ASSEMBLE_ANGLE_X, 0.0f, 0.5f);
    CubicPlanner_z.Set_Target_t(GRIPPER_ASSEMBLE_ANGLE_Z, 0.0f, 0.5f);
    // 等待重抓或对接完成
    while (1)
    {
        if (flag_pick_begin)
        {
            break;
        }
        // 手动逻辑
        if (flag_assemble_over)
        {
            flag_assemble_over = 0;
            Gripper_Release;
            vTaskDelay(500);
            uint8_t buffer3[3] = {CHASSIS_TX_HEADER, 0x03,CHASSIS_TX_TAIL};
            HAL_UART_Transmit(&huart10, buffer3, 3, 0xff);
            vTaskDelay(2000);
            break;
        }
        if (flag_assemble_begin)
        {
            flag_assemble_begin = 0;
            // 向视觉发送坐标请求
            uint8_t buffer[3] = {VISION_TX_HEADER, 0x01,VISION_TX_TAIL};
            HAL_UART_Transmit(&huart7, buffer, 3, 0xff);
            // 等待视觉坐标
            while (!flag_vision_receive)
            {
                vTaskDelay(10);
            }
            // 根据视觉坐标调整横向
            float target_pos_x = vision_pos_x * DIS_TO_RAG + briter_x.Get_Now_Angle();
            Math_Constrain(&target_pos_x, 10.0f, 50.0f);
            CubicPlanner_x.Set_Target_t(target_pos_x, 0.0f, 0.5f);
            vTaskDelay(600);
            // 给底盘发送开始对接信号
            uint8_t buffer2[3] = {CHASSIS_TX_HEADER, 0x02,CHASSIS_TX_TAIL};
            HAL_UART_Transmit(&huart10, buffer2, 3, 0xff);
            // 等待对接完成
            while (!flag_assemble_over)
            {
                vTaskDelay(10);
            }
            flag_assemble_over = 0;
            Gripper_Release;
            vTaskDelay(500);
            uint8_t buffer3[3] = {CHASSIS_TX_HEADER, 0x03,CHASSIS_TX_TAIL};
            HAL_UART_Transmit(&huart10, buffer3, 3, 0xff);
            vTaskDelay(2000);
            break;
        }
        vTaskDelay(10);
    }
}

//========================================================================
//=========================== 以下是夹爪硬件相关 =============================
//========================================================================
/**
 * @brief 初始化
 */
void Class_WeaponHead::Init()
{
    // 达妙4310初始化
    motor_dm.Init(&hfdcan2, 0x04, 0x14, Motor_DM_Control_Method_NORMAL_MIT, 12.5f, 30.0f, 10.0f, 10.261194f);
    motor_dm.Set_K_P(100.0f);
    motor_dm.Set_K_D(0.9f);

    // 大疆2006初始化
    motor_2006_x.Init(&hfdcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_Briter_ANGLE);
    motor_2006_x.PID_Omega.Init(5.0f, 0.05f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);
    motor_2006_x.PID_Briter.Init(15.0f, 0.0f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01f);

    motor_2006_z.Init(&hfdcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_Briter_ANGLE);
    motor_2006_z.PID_Omega.Init(5.0f, 0.05f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01);
    motor_2006_z.PID_Briter.Init(15.0f, 0.0f, 0.000f, 0.0f, 10.0f * PI, 10.0f * PI, 0.001f, 0.01);

    // 编码器初始化
    briter_x.Init(&hfdcan3, 0x01);
    briter_z.Init(&hfdcan3, 0x02);

    // 上电保存零点
    motor_dm.FDCAN_Send_Enter();
    HAL_Delay(200);
    CubicPlanner_x.CubicPlanner_Reset(briter_x.Get_Now_Angle());
    CubicPlanner_z.CubicPlanner_Reset(briter_z.Get_Now_Angle());
    CubicPlanner_dm.CubicPlanner_Reset(motor_dm.Get_Now_Angle());
}

/**
 * @brief 定时器中断回调函数
 */
void Class_WeaponHead::TIM_5ms_PeriodElapsedCallback()
{
    // 三次多项式规划
    CubicPlanner_x.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_z.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);
    CubicPlanner_dm.TIM_CubicPlanner_PeriodElapsedCallback(0.005f);

    // 更新目标值
    motor_2006_x.Set_Target_Angle(CubicPlanner_x.Get_Out_Pos());
    motor_2006_z.Set_Target_Angle(CubicPlanner_z.Get_Out_Pos());
    motor_dm.Set_Control_Angle(CubicPlanner_dm.Get_Out_Pos());
}

/**
 * @brief 定时器中断回调函数
 */
void Class_WeaponHead::TIM_1ms_PeriodElapsedCallback()
{
    // 同步编码器值到真实值
    motor_2006_x.Set_Briter_Angle(briter_x.Get_Now_Angle());
    motor_2006_z.Set_Briter_Angle(briter_z.Get_Now_Angle());

    // 大疆PID计算
    motor_2006_x.TIM_Calculate_PeriodElapsedCallback();
    motor_2006_z.TIM_Calculate_PeriodElapsedCallback();
}
