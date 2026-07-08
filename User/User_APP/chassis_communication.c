#include "chassis_communication.h"

typedef struct
{
    uint8_t buf[3];
    uint8_t cnt;
} UART10_Frame_t;

typedef struct
{
    uint8_t buf[6];
    uint8_t cnt;
} UART7_Frame_t;

static UART10_Frame_t uart10_frame = {0};
static UART7_Frame_t uart7_frame = {0};

// 底盘解包处理
void Vision_UART10_Parse(uint8_t* data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        if (uart10_frame.cnt == 0)
        {
            if (byte == CHASSIS_RX_HEADER)
            {
                uart10_frame.buf[0] = byte;
                uart10_frame.cnt = 1;
            }
            continue;
        }

        uart10_frame.buf[uart10_frame.cnt++] = byte;

        if (uart10_frame.cnt == 3)
        {
            if (uart10_frame.buf[2] == CHASSIS_RX_TAIL)
            {
                get_chassis_data(uart10_frame.buf, 3);
            }
            uart10_frame.cnt = 0;
        }

        if (uart10_frame.cnt > 3)
            uart10_frame.cnt = 0;
    }
}

// 视觉解包处理
void Vision_UART7_Parse(uint8_t* data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        if (uart7_frame.cnt == 0)
        {
            if (byte == VISION_RX_HEADER)
            {
                uart7_frame.buf[0] = byte;
                uart7_frame.cnt = 1;
            }
            continue;
        }

        uart7_frame.buf[uart7_frame.cnt++] = byte;

        if (uart7_frame.cnt == 6)
        {
            if (uart7_frame.buf[5] == VISION_RX_TAIL)
            {
                get_vision_data(uart7_frame.buf, 6);
            }
            uart7_frame.cnt = 0;
        }

        if (uart7_frame.cnt > 6)
            uart7_frame.cnt = 0;
    }
}

void get_chassis_data(uint8_t* buffer, uint8_t length)
{
    if (length != 3) return; // 底盘数据帧固定长度为 3
    if (buffer[0] == CHASSIS_RX_HEADER && buffer[2] == CHASSIS_RX_TAIL) //帧头帧尾判断
    {
        if (buffer[1] == 0x01)
        {
            flag_pick_begin = 1;
        }
        if (buffer[1] == 0x02)
        {
            flag_assemble_begin = 1;
        }
        if (buffer[1] == 0x03)
        {
            flag_assemble_over = 1;
        }
        if (buffer[1] == 0x04)
        {
            flag_catch_state = 1;
        }
        if (buffer[1] == 0x06)
        {
            flag_catch_state = 3;
        }
        if (buffer[1] == 0x07)
        {
            flag_put_state = 1;
        }
        if (buffer[1] == 0x08)
        {
            flag_weaponhead_start = 1;
        }
    }
}

void get_vision_data(uint8_t* buffer, uint8_t length)
{
    if (length != 6) return; // 视觉数据帧固定长度为 6
    if (buffer[0] == VISION_RX_HEADER && buffer[5] == VISION_RX_TAIL) //帧头帧尾判断
    {
        flag_vision_receive = 1;
        memcpy(&vision_pos_x, buffer + 1, 4);
    }
}
