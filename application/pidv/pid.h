#ifndef _PID_H
#define _PID_H

#include "main.h"


typedef struct
{

    float Kp;
    float Ki;
    float Kd;
    float MaxOut;
    float IntegralLimit;

    float Measure;
    float Last_Measure;
    float Err;
    float Last_Err;
    float Last_ITerm;

    float Pout;
    float Iout;
    float Dout;
    float ITerm;

    float Output;
    float Last_Output;
    float Last_Dout;

    float Ref;

    float dt;

} PIDInstance;


typedef struct
{

    float Kp;
    float Ki;
    float Kd;
    float MaxOut;
    float IntegralLimit;

} PID_Init_Config_s;

void PIDInit(PIDInstance *pid, PID_Init_Config_s *config, float dt);
float PIDCalculate(PIDInstance *pid, float measure, float ref);
void PIDClear(PIDInstance *pid);

#endif
