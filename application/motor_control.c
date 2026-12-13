#include "motor_control.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "tim.h"
#include <math.h>

#define ENABLE_POSITION 0
#define DT_S            0.001f
#define SPEED_MAX       3000.0f
#define ANGLE_STEP      180.0f
#define ANGLE_RATE      360.0f
#define HALF_CYCLE      5000U
#define SWITCH_MIN      300
#define STICK_DEADBAND  35

PIDInstance speed_PID, angle_PID;
volatile ControlMode control_mode;
volatile float target_speed, actual_speed, target_angle, actual_angle;
volatile uint8_t armed;  // 接收和反馈均正常后，须先看到 SWA 失能档
static uint32_t phase;
static float origin;

void MotorControlInit(void)
{
    // 初始参数。速度 PI 输出电流原始值，位置 PD 输出转子角速度。
    PID_Init_Config_s speed = {
        .Kp = 0.6f, .Ki = 5.0f, .Kd = 0.0f,
        .MaxOut = CURRENT_LIMIT, .IntegralLimit = 600.0f
    };
    PID_Init_Config_s angle = {
        .Kp = 10.0f, .Ki = 0.0f, .Kd = 0.10f,
        .MaxOut = SPEED_MAX, .IntegralLimit = 0.0f
    };
    PIDInit(&speed_PID, &speed, DT_S);
    PIDInit(&angle_PID, &angle, DT_S);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK) {
        Error_Handler();
    }
}

static float RightStick(void)
{
    int16_t value = rc_data.centered[1];   // CH2
    if (value >= -STICK_DEADBAND && value <= STICK_DEADBAND) return 0.0f;
    if (value > 784) value = 784;
    if (value < -784) value = -784;
    return value / 784.0f;
}

static ControlMode SelectMode(void)
{
    int16_t swa = rc_data.centered[4], swb = rc_data.centered[5];
    int16_t swc = rc_data.centered[6];
    if (rc_data.resynced || motor_resynced) {
        armed = 0U;
        rc_data.resynced = 0U;
        motor_resynced = 0U;
    }
    if (!rc_data.online || !motor_online) {
        armed = 0U;
        return STOP;
    }
    if (swa < -SWITCH_MIN) armed = 1U;
    if (!armed || swa <= SWITCH_MIN) return STOP;

    if (swb > SWITCH_MIN) {
        if (swc > SWITCH_MIN) return SPEED_STICK;
        if (swc < -SWITCH_MIN) return SPEED_SQUARE;
    }
    if (ENABLE_POSITION && swb < -SWITCH_MIN) {
        if (swc > SWITCH_MIN) return ANGLE_STICK;
        if (swc < -SWITCH_MIN) return ANGLE_SQUARE;
    }
    return STOP;
}

static void ResetLoops(ControlMode next)
{
    PIDClear(&speed_PID);
    PIDClear(&angle_PID);
    phase = 0;
    origin = actual_angle;
    target_angle = origin;
    target_speed = 0.0f;
    angle_PID.Last_Measure = actual_angle;
    speed_PID.Last_Measure = actual_speed;
    control_mode = next;
}

// TIM6、CAN1 RX1、USART3 和 DMA 使用相同抢占优先级，回调之间不会互相打断。
void MotorControlTask(void)
{
    RemoteControlUpdate();
    if (HAL_GetTick() - motor_last_rx_ms >= FEEDBACK_TIMEOUT_MS) {
        motor_online = 0U;
    }
    actual_speed = motor1_measure.speed_aps;
    actual_angle = motor1_measure.total_angle;
    ControlMode next = SelectMode();
    if (next != control_mode || next == STOP) ResetLoops(next);

    int16_t command = 0;
    if (next != STOP) {
        float sign = phase < HALF_CYCLE ? 1.0f : -1.0f;
        if (++phase == 2U * HALF_CYCLE) phase = 0U;

        if (next == SPEED_STICK || next == SPEED_SQUARE) {
            target_speed = SPEED_MAX * (next == SPEED_STICK ? RightStick() : sign);
        } else {
            if (next == ANGLE_SQUARE) {
                // 切换时就地取零，避免从多圈位置突然回到上电时的原点。
                target_angle = origin + sign * ANGLE_STEP;
            } else {
                // 松手后不再累加目标。限制堵转时积累的跟踪误差。
                float step = RightStick() * ANGLE_RATE * DT_S;
                if ((target_angle - actual_angle) * step <= 0.0f ||
                    fabsf(target_angle - actual_angle) < ANGLE_STEP) {
                    target_angle += step;
                }
            }
            target_speed = PIDCalculate(&angle_PID, actual_angle, target_angle);
        }
        float out = PIDCalculate(&speed_PID, actual_speed, target_speed);
        if (isfinite(out) && fabsf(out) <= CURRENT_LIMIT) {
            command = (int16_t)out;
        } else {
            armed = 0U;
            ResetLoops(STOP);
        }
    }
    if (!MotorCurrentSend(command)) {
        armed = 0U;
        ResetLoops(STOP);
    }
}
