#ifndef __REMOTECONTROL_H
#define __REMOTECONTROL_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SBUS_LEN        25
#define RC_TIMEOUT_MS   100


#define RC_MAX_APS      3000.0f
#define RC_ROCKER_DIV   784.0f


#define RC_SQUARE_MS    5000U


#define RC_ANGLE_SQUARE_DEG   360.0f
#define RC_ANGLE_RATE_MAX     360.0f


#define RC_CH_SWA       6     
#define RC_CH_SWB       7     
#define RC_CH_SWC       8     
#define RC_CH_ROCKER    0     
#define RC_SW_THRESH    400   

typedef struct
{
    int16_t ch[10];
    uint8_t loss;
    uint8_t fail;
    uint32_t last_time;
} RC_control;

extern volatile RC_control rc_data;


void RC_Init(void);


void RC_CheckTimeout(void);


uint8_t RC_IsEnabled(void);


float RC_GetTargetAps(void);


float RC_GetTargetRpm(void);



uint8_t RC_IsCascade(void);


float RC_GetTargetAngle(void);


void RC_ResetAngleTarget(float current_angle);

#ifdef __cplusplus
}
#endif

#endif
