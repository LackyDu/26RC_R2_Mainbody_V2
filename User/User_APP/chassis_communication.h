#ifndef CHASSIS_COMMUNICATION_H
#define CHASSIS_COMMUNICATION_H

#include "usart.h"
#include "tsk_config_and_callback.h"

// 接收底盘帧头帧尾
#define RX_HEADER 0x5A
#define RX_TAIL   0xA5
// 发送底盘帧头帧尾
#define TX_HEADER 0x55
#define TX_TAIL   0xAA

// 标志位
extern uint8_t flag_pick_begin;    // 开始抓取
extern uint8_t flag_assemble_over; // 对接完成

void get_chassis_data(uint8_t* buffer, uint8_t length); //视觉数据解码函数

#endif
