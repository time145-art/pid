#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_MAX_CURRENT  3000.0f

typedef struct
{
    int16_t angle;
    int16_t speed;
    int16_t current;
    int16_t current1;
    uint8_t temperature;

    
    float speed_aps;

    
    uint16_t ecd;
    uint16_t last_ecd;
    uint8_t  ecd_init;      
    int16_t  total_round;
    float    total_angle;   
} Motor_t;

extern volatile Motor_t motor;


extern volatile uint16_t debug_rx_id;
extern volatile uint32_t debug_rx_count;
extern volatile uint32_t debug_tx_count;
extern volatile uint32_t debug_can_msr;
extern volatile uint32_t debug_can_esr;
extern volatile uint32_t debug_can_state;
extern volatile uint32_t debug_can_errcode;

void Motor_DiagUpdate(void);


void Motor_Init(void);


void Motor_SetCurrent(int16_t current);

#ifdef __cplusplus
}
#endif

#endif
