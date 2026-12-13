#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "pid.h"

typedef enum {
    STOP, SPEED_STICK, SPEED_SQUARE, ANGLE_STICK, ANGLE_SQUARE
} ControlMode;

extern PIDInstance speed_PID, angle_PID;
extern volatile ControlMode control_mode;
extern volatile float target_speed, actual_speed, target_angle, actual_angle;

void MotorControlInit(void);
void MotorControlTask(void);

#endif
