#include "dvc_briter_can_encoder.h"


void Class_Briter_CAN_Encoder::Init(FDCAN_HandleTypeDef* hfdcan, uint8_t _FDCAN_ID)
{
    // 选择对应的管理对象指针
    if (hfdcan->Instance == FDCAN1)
    {
        FDCAN_Manage_Object = &FDCAN1_Manage_Object;
    }
    else if (hfdcan->Instance == FDCAN2)
    {
        FDCAN_Manage_Object = &FDCAN2_Manage_Object;
    }
    else if (hfdcan->Instance == FDCAN3)
    {
        FDCAN_Manage_Object = &FDCAN3_Manage_Object;
    }
    FDCAN_ID = _FDCAN_ID;

    // 内部变量初始化
    Now_Angle = 0.0f;
    Pre_Encoder = 0;
    Total_Encoder = 0;
    Total_Round = 0;
}

void Class_Briter_CAN_Encoder::FDCAN_RxCpltCallback(uint8_t* Rx_Data)
{
    // 过滤ID
    if (Rx_Data[1] != FDCAN_ID) return;

    if (Rx_Data[0] == 0x07)
    {
        // 四位拼接合成原始数据 低字节在前
        uint32_t tmp_encoder = (uint32_t)Rx_Data[3] | (uint32_t)Rx_Data[4] << 8 | (uint32_t)Rx_Data[5] << 16 | (uint32_t)Rx_Data[6] << 24;

        // 计算圈数与总编码器值
        int32_t delta_encoder = tmp_encoder - Pre_Encoder;
        if (delta_encoder < -Encoder_Num_Per_Round / 2)
        {
            // 正方向转过了一圈
            Total_Round++;
        }
        else if (delta_encoder > Encoder_Num_Per_Round / 2)
        {
            // 反方向转过了一圈
            Total_Round--;
        }
        Total_Encoder = Total_Round * Encoder_Num_Per_Round + tmp_encoder;

        // 计算实际角度
        Now_Angle = (float)Total_Encoder / (float)Encoder_Num_Per_Round * 2.0f * PI;

        // 存储预备信息
        Pre_Encoder = tmp_encoder;
    }
    // 捕捉硬件归零确认帧
    else if (Rx_Data[0] == 0x04 && Rx_Data[2] == 0x06 && Rx_Data[3] == 0x00)
    {
        Pre_Encoder = 0;
        Total_Round = 0;
        Total_Encoder = 0;
        Now_Angle = 0.0f;
    }
}

void Class_Briter_CAN_Encoder::Set_Angle_Zero()
{
    uint8_t Encoder_FDCAN_Message_Save_Zero[8] = {0x04, FDCAN_ID, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00};
    FDCAN_Send_Data(FDCAN_Manage_Object->FDCAN_Handler, FDCAN_ID, Encoder_FDCAN_Message_Save_Zero, 8,FDCAN_STANDARD_ID, FDCAN_DATA_TYPE);
}
