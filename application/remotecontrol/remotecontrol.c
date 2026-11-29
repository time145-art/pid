



#include "remotecontrol.h"
#include "usart.h"

volatile RC_control rc_data;
static uint8_t sbus_rx_buf[SBUS_LEN];

void RC_Init(void)
{
    rc_data.last_time = HAL_GetTick();
    rc_data.fail = 0;
    rc_data.loss = 0;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, sbus_rx_buf, SBUS_LEN);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

void RC_CheckTimeout(void)
{
    if (HAL_GetTick() - rc_data.last_time > RC_TIMEOUT_MS)
    {
        rc_data.fail = 1;
        rc_data.loss = 1;
        for (int i = 0; i < 10; i++)
        {
            rc_data.ch[i] = 0;
        }
    }
}

uint8_t RC_IsEnabled(void)
{
    
    if (rc_data.fail || rc_data.loss)
    {
        return 0;
    }
    
    return (rc_data.ch[RC_CH_SWA] > RC_SW_THRESH) ? 1 : 0;
}

float RC_GetTargetAps(void)
{
    static uint32_t square_tick = 0;   
    static float square_sign = 1.0f;   

    
    if (rc_data.ch[RC_CH_SWC] < -RC_SW_THRESH)
    {
        uint32_t now = HAL_GetTick();
        if (now - square_tick >= RC_SQUARE_MS)
        {
            square_sign = -square_sign;
            square_tick = now;
        }
        return square_sign * RC_MAX_APS;
    }

    
    float raw = (float)rc_data.ch[RC_CH_ROCKER];
    if (raw > 30.0f || raw < -30.0f)
    {
        float norm = raw / RC_ROCKER_DIV;
        if (norm > 1.0f)  norm = 1.0f;
        if (norm < -1.0f) norm = -1.0f;
        return norm * RC_MAX_APS;   
    }
    return 0.0f;
}

float RC_GetTargetRpm(void)
{
    return RC_GetTargetAps();
}




uint8_t RC_IsCascade(void)
{
    return (rc_data.ch[RC_CH_SWB] < -RC_SW_THRESH) ? 1 : 0;
}


static float angle_target = 0.0f;      
static float square_center = 0.0f;     
static uint8_t last_square = 0;        

void RC_ResetAngleTarget(float current_angle)
{
    angle_target = current_angle;
    square_center = current_angle;
    last_square = 0;
}

float RC_GetTargetAngle(void)
{
    static uint32_t square_tick = 0;
    static float square_sign = 1.0f;

    uint8_t square = (rc_data.ch[RC_CH_SWC] < -RC_SW_THRESH);

    if (square)
    {
        
        if (!last_square)
        {
            square_center = angle_target;
            square_tick = HAL_GetTick();
            last_square = 1;
        }
        uint32_t now = HAL_GetTick();
        if (now - square_tick >= RC_SQUARE_MS)
        {
            square_sign = -square_sign;
            square_tick = now;
        }
        return square_center + square_sign * RC_ANGLE_SQUARE_DEG;
    }

    
    last_square = 0;
    float raw = (float)rc_data.ch[RC_CH_ROCKER];
    if (raw > 30.0f || raw < -30.0f)
    {
        float norm = raw / RC_ROCKER_DIV;
        if (norm > 1.0f)  norm = 1.0f;
        if (norm < -1.0f) norm = -1.0f;
        angle_target += norm * RC_ANGLE_RATE_MAX * 0.001f;   
    }
    return angle_target;
}


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != USART3)
    {
        return;
    }

    if (Size == SBUS_LEN && sbus_rx_buf[0] == 0x0F)
    {
        rc_data.ch[0] = (((int16_t)sbus_rx_buf[1]       | ((int16_t)sbus_rx_buf[2] << 8)) & 0x07FF) - 1024;
        rc_data.ch[1] = (((int16_t)sbus_rx_buf[2] >> 3  | ((int16_t)sbus_rx_buf[3] << 5)) & 0x07FF) - 1024;
        rc_data.ch[2] = (((int16_t)sbus_rx_buf[3] >> 6  | ((int16_t)sbus_rx_buf[4] << 2) | ((int16_t)sbus_rx_buf[5] << 10)) & 0x07FF) - 1024;
        rc_data.ch[3] = (((int16_t)sbus_rx_buf[5] >> 1  | ((int16_t)sbus_rx_buf[6] << 7)) & 0x07FF) - 1024;
        rc_data.ch[4] = (((int16_t)sbus_rx_buf[6] >> 4  | ((int16_t)sbus_rx_buf[7] << 4)) & 0x07FF) - 1024;
        rc_data.ch[5] = (((int16_t)sbus_rx_buf[7] >> 7  | ((int16_t)sbus_rx_buf[8] << 1) | ((int16_t)sbus_rx_buf[9] << 9)) & 0x07FF) - 1024;
        rc_data.ch[6] = (((int16_t)sbus_rx_buf[9] >> 2  | ((int16_t)sbus_rx_buf[10] << 6)) & 0x07FF) - 1024;
        rc_data.ch[7] = (((int16_t)sbus_rx_buf[10] >> 5 | ((int16_t)sbus_rx_buf[11] << 3)) & 0x07FF) - 1024;
        rc_data.ch[8] = (((int16_t)sbus_rx_buf[12]      | ((int16_t)sbus_rx_buf[13] << 8)) & 0x07FF) - 1024;
        rc_data.ch[9] = (((int16_t)sbus_rx_buf[13] >> 3 | ((int16_t)sbus_rx_buf[14] << 5)) & 0x07FF) - 1024;

        rc_data.fail = (sbus_rx_buf[23] & 0x08) ? 1 : 0;
        rc_data.loss = (sbus_rx_buf[23] & 0x04) ? 1 : 0;
        rc_data.last_time = HAL_GetTick();
    }

    
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, sbus_rx_buf, SBUS_LEN);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}
