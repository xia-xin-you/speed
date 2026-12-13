#include "dji_motor.h"
#include "can.h"

volatile DJI_Motor_Measure_s motor1_measure;
volatile int16_t current_cmd;
volatile uint32_t can_rx_count, motor_last_rx_ms, can_tx_errors;
volatile uint8_t motor_online, motor_resynced;

static void CAN1_Filter_Init(void)
{
    CAN_FilterTypeDef filter = {0};
    uint16_t filter_id = 0x201U << 5;

    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;

    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_16BIT;

    filter.FilterIdHigh     = filter_id;
    filter.FilterIdLow      = filter_id;
    filter.FilterMaskIdHigh = filter_id;
    filter.FilterMaskIdLow  = filter_id;

    filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    filter.FilterActivation = ENABLE;

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        Error_Handler();
    }
}
void MotorInit(void)
{
    CAN1_Filter_Init();

    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t data[8];

    if (hcan->Instance != CAN1) {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO1) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1,
                                 &rx_header, data) != HAL_OK) {
            return;
        }

        if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
            rx_header.StdId != 0x201U || rx_header.DLC != 8U) {
            continue;
        }

        uint16_t ecd = ((uint16_t)data[0] << 8) | data[1];
        if (ecd > 8191U) {
            motor_online = 0U;
            continue;
        }
        uint32_t now = HAL_GetTick();
        if (!motor_online || now - motor_last_rx_ms >= FEEDBACK_TIMEOUT_MS) {
            // 首帧没有上一圈信息，断线后也不能推算丢失的圈数。
            motor_resynced = 1U;
            motor1_measure.ecd = ecd;
            motor1_measure.total_round = 0;
            motor1_measure.speed_aps = 0.0f;
        }
        motor1_measure.last_ecd = motor1_measure.ecd;
        motor1_measure.ecd = ecd;
        int32_t delta = (int32_t)ecd - motor1_measure.last_ecd;
        if (delta > 4096) {
            --motor1_measure.total_round;
        } else if (delta < -4096) {
            ++motor1_measure.total_round;
        }
        motor1_measure.angle_single_round = ecd * (360.0f / 8192.0f);
        motor1_measure.total_angle = motor1_measure.total_round * 360.0f
                                   + motor1_measure.angle_single_round;
        motor1_measure.speed_rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
        motor1_measure.speed_aps = 0.15f * motor1_measure.speed_aps
                                 + 0.85f * 6.0f * motor1_measure.speed_rpm;
        motor1_measure.real_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
        motor1_measure.temperature = data[6];
        motor_last_rx_ms = now;
        ++can_rx_count;
        motor_online = 1U;
    }
}

// 每毫秒只允许一帧。上次命令仍在等待时撤销它，避免恢复后重放。
uint8_t MotorCurrentSend(int16_t command)
{
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 3U) {
        HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        ++can_tx_errors;
        return 0U;
    }
    if (command > CURRENT_LIMIT) command = CURRENT_LIMIT;
    if (command < -CURRENT_LIMIT) command = -CURRENT_LIMIT;
    uint16_t raw = (uint16_t)command;
    uint8_t data[8] = {(uint8_t)(raw >> 8), (uint8_t)raw, 0, 0, 0, 0, 0, 0};
    CAN_TxHeaderTypeDef tx = {
        .StdId = 0x200, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8
    };
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(&hcan1, &tx, data, &mailbox) != HAL_OK) {
        ++can_tx_errors;
        return 0U;
    }
    current_cmd = command;
    return 1U;
}
