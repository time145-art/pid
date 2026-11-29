#include "motor.h"
#include "can.h"

volatile Motor_t motor;


volatile uint16_t debug_rx_id = 0;
volatile uint32_t debug_rx_count = 0;
volatile uint32_t debug_tx_count = 0;
volatile uint32_t debug_can_msr = 0;
volatile uint32_t debug_can_esr = 0;
volatile uint32_t debug_can_state = 0;
volatile uint32_t debug_can_errcode = 0;

static CAN_TxHeaderTypeDef tx_header;
static CAN_RxHeaderTypeDef rx_header;
static uint32_t send_mail_box;
static uint8_t tx_data[8];

void Motor_Init(void)
{
    CAN_FilterTypeDef filter = {0};

    
    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;   
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    filter.FilterActivation = ENABLE;

    HAL_CAN_ConfigFilter(&hcan1, &filter);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);

    tx_header.StdId = 0x200;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;  
    tx_header.DLC = 8;
}

void Motor_SetCurrent(int16_t current)
{
    if (current > 3000)  current = 3000;
    if (current < -3000) current = -3000;

    uint16_t raw = (uint16_t)current;
    tx_data[0] = (uint8_t)(raw >> 8);
    tx_data[1] = (uint8_t)(raw & 0xFF);
    tx_data[2] = 0;
    tx_data[3] = 0;
    tx_data[4] = 0;
    tx_data[5] = 0;
    tx_data[6] = 0;
    tx_data[7] = 0;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0)
    {
        if (HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &send_mail_box) == HAL_OK)
        {
            debug_tx_count++;
        }
    }
}


void Motor_DiagUpdate(void)
{
    debug_can_msr    = hcan1.Instance->MSR;
    debug_can_esr    = hcan1.Instance->ESR;
    debug_can_state  = (uint32_t)hcan1.State;
    debug_can_errcode = hcan1.ErrorCode;
}


void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t rx_data[8];

    if (hcan->Instance != CAN1)
    {
        return;
    }
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data) != HAL_OK)
    {
        return;
    }

    debug_rx_count++;
    debug_rx_id = rx_header.StdId;

    
    
    {
        
        motor.last_ecd = motor.ecd;
        motor.ecd = (uint16_t)(((uint16_t)rx_data[0] << 8) | rx_data[1]);
        motor.angle = (int16_t)motor.ecd;

        motor.speed = (int16_t)((rx_data[2] << 8) | rx_data[3]);
        motor.current = (int16_t)((rx_data[4] << 8) | rx_data[5]);
        motor.temperature = rx_data[6];

        
        motor.speed_aps = 0.15f * motor.speed_aps
                        + 0.85f * 6.0f * (float)motor.speed;

        motor.current1 = (int16_t)(0.9f * motor.current1 + 0.1f * motor.current);

        
        if (!motor.ecd_init)
        {
            motor.ecd_init = 1;   
        }
        else
        {
            int32_t diff = (int32_t)motor.ecd - (int32_t)motor.last_ecd;
            if (diff > 4096)
            {
                motor.total_round--;   
            }
            else if (diff < -4096)
            {
                motor.total_round++;   
            }
        }
        motor.total_angle = (float)motor.total_round * 360.0f
                          + (360.0f / 8192.0f) * (float)motor.ecd;
    }
}
