#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdint.h>

#define SBUS_CH_COUNT 10U

typedef struct
{
    uint16_t raw[SBUS_CH_COUNT];     // 10 个通道的原始值
    int16_t centered[SBUS_CH_COUNT]; // 各通道原始值减去 1024
    uint8_t frame_lost;             // 接收机报告的丢帧标志
    uint8_t failsafe;               // 接收机报告的失控保护标志
    uint8_t resynced;               // 首帧或重新收到有效数据
    uint8_t online;                 // 1 表示在线，0 表示离线
    uint16_t last_size;             // 最近一次接收的字节数
    uint32_t good_frames;           // 成功解析的帧数
    uint32_t bad_frames;            // 长度或格式错误的帧数
    uint32_t uart_errors;           // 串口或 DMA 错误次数
    uint32_t last_good_ms;          // 最近一次成功解析时的毫秒计数
} RC_ctrl_t;

extern volatile RC_ctrl_t rc_data;

void RemoteControlInit(void);
void RemoteControlUpdate(void);

#endif

