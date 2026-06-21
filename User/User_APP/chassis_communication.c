#include "chassis_communication.h"

uint8_t chassis_cmd;

void get_chassis_data(uint8_t* buffer, uint8_t length)
{
    if (length != 3) return; // 视觉数据帧固定长度为 3
    if (buffer[0] == RX_HEADER && buffer[2] == RX_TAIL) //帧头帧尾判断
    {
        if (buffer[1] == 0x01)
        {
            flag_pick_begin = 1;
        }
        if (buffer[1] == 0x02)
        {
            flag_assemble_over = 1;
        }
    }
}
