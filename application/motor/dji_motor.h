#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include <stdint.h>

#define FEEDBACK_TIMEOUT_MS 20U
#define CURRENT_LIMIT 1500  // C620 协议原始值，限制首次调试的输出

typedef struct {
    uint16_t ecd, last_ecd;
    int32_t total_round;
    float angle_single_round, total_angle;  // 转子角度，单位 °
    int16_t speed_rpm, real_current;
    float speed_aps;                        // 转子角速度，单位 °/s
    uint8_t temperature;
} DJI_Motor_Measure_s;

extern volatile DJI_Motor_Measure_s motor1_measure;
extern volatile uint32_t can_rx_count, motor_last_rx_ms, can_tx_errors;
extern volatile uint8_t motor_online, motor_resynced;
extern volatile int16_t current_cmd;

void MotorInit(void);
uint8_t MotorCurrentSend(int16_t command);
#endif
