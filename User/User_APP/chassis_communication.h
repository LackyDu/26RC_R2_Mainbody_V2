#ifndef CHASSIS_COMMUNICATION_H
#define CHASSIS_COMMUNICATION_H

#include "usart.h"
#include "string.h"
#include "tsk_config_and_callback.h"

// 接收底盘帧头帧尾
#define CHASSIS_RX_HEADER 0x5A
#define CHASSIS_RX_TAIL   0xA5
// 发送底盘帧头帧尾
#define CHASSIS_TX_HEADER 0x55
#define CHASSIS_TX_TAIL   0xAA
// 发送视觉帧头帧尾
#define VISION_TX_HEADER 0x66
#define VISION_TX_TAIL   0x99
// 接搜视觉帧头帧尾
#define VISION_RX_HEADER 0x69
#define VISION_RX_TAIL   0x96

extern uint8_t ddd;

// 标志位
extern uint8_t flag_pick_begin; // 开始抓取
extern uint8_t flag_assemble_begin; // 对接完成
extern uint8_t flag_assemble_over; // 对接完成
extern uint8_t flag_vision_receive; // 收到视觉坐标数据
extern uint8_t flag_catch_state;
extern uint8_t flag_put_state;
// 视觉坐标
extern float vision_pos_x;
extern uint8_t flag_weaponhead_start;

void get_chassis_data(uint8_t* buffer, uint8_t length); //底盘数据解码函数
void get_vision_data(uint8_t* buffer, uint8_t length); //视觉数据解码函数
void Vision_UART10_Parse(uint8_t* data, uint16_t len);
void Vision_UART7_Parse(uint8_t* data, uint16_t len);

#endif
