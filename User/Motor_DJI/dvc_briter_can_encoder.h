#ifndef __DVC_BRITER_CAN_ENCODER_H
#define __DVC_BRITER_CAN_ENCODER_H

#include "tsk_config_and_callback.h"
#include "arm_math.h"
#include "drv_fdcan_h7.h"

class Class_Briter_CAN_Encoder
{
public:
    Struct_FDCAN_Manage_Object *FDCAN_Manage_Object;
    uint8_t FDCAN_ID;

    int32_t Encoder_Num_Per_Round = 32768;
    float Now_Angle;
    uint32_t Pre_Encoder;
    int32_t Total_Encoder;
    int32_t Total_Round;

    void Init(FDCAN_HandleTypeDef *hfdcan, uint8_t _FDCAN_ID);
    void FDCAN_RxCpltCallback(uint8_t* Rx_Data);
    void Set_Angle_Zero();
    inline float Get_Now_Angle();
};

/**
 *
 * @return 返回编码器角度值
 */
inline float Class_Briter_CAN_Encoder::Get_Now_Angle()
{
    return Now_Angle;
}

#endif
