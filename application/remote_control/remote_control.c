#include "remote_control.h"
#include "usart.h"

#define SBUS_FRAME_LEN 25U
#define SBUS_DMA_LEN (SBUS_FRAME_LEN + 1U)
#define SBUS_TIMEOUT_MS 100U

volatile RC_ctrl_t rc_data;
static uint8_t sbus_buf[SBUS_DMA_LEN];
static volatile uint8_t sbus_need_start = 1U;

void RemoteControlUpdate(void)
{
    if (HAL_GetTick() - rc_data.last_good_ms >= SBUS_TIMEOUT_MS) {
        rc_data.online = 0U;
    }
    if (!sbus_need_start) {
        return;
    }
    sbus_need_start = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, sbus_buf, SBUS_DMA_LEN) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    } else {
        sbus_need_start = 1U;
    }
}

void RemoteControlInit(void)
{
    RemoteControlUpdate();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance != USART3 || huart->RxState != HAL_UART_STATE_READY) {
        return;
    }
    sbus_need_start = 1U;
    rc_data.last_size = size;
    if (size != SBUS_FRAME_LEN || sbus_buf[0] != 0x0FU || sbus_buf[24] != 0x00U) {
        ++rc_data.bad_frames;
        rc_data.online = 0U;
        return;
    }
    rc_data.frame_lost = (sbus_buf[23] & 0x04U) != 0U;
    rc_data.failsafe = (sbus_buf[23] & 0x08U) != 0U;
    if (rc_data.frame_lost || rc_data.failsafe) {
        rc_data.online = 0U;
        return;
    }
    /* The 22-byte payload packs 16 channels LSB first. We use the first ten. */
    for (unsigned ch = 0; ch < SBUS_CH_COUNT; ++ch) {
        unsigned bit = ch * 11U;
        unsigned byte = 1U + bit / 8U;
        uint32_t packed = (uint32_t)sbus_buf[byte]
                        | ((uint32_t)sbus_buf[byte + 1U] << 8)
                        | ((uint32_t)sbus_buf[byte + 2U] << 16);
        uint16_t raw = (uint16_t)((packed >> (bit % 8U)) & 0x07FFU);
        rc_data.raw[ch] = raw;
        rc_data.centered[ch] = (int16_t)((int32_t)raw - 1024);
    }
    uint32_t now = HAL_GetTick();
    if (!rc_data.online || now - rc_data.last_good_ms >= SBUS_TIMEOUT_MS) {
        rc_data.resynced = 1U;
    }
    rc_data.last_good_ms = now;
    ++rc_data.good_frames;
    rc_data.online = 1U;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        ++rc_data.uart_errors;
        rc_data.online = 0U;
        sbus_need_start = 1U;
    }
}
