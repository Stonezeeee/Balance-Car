#ifndef __PID_CORE_H
#define __PID_CORE_H

#include "stm32f10x.h"

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float deltaT;
    float Upper_Limit;
    float Lower_Limit;

    float SetPoint;
    float Err_Last;
    float Err_Int;
} PID_TypeDef;

void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd, uint16_t deltaT);
void PID_Limit_Init(PID_TypeDef *PID, float Upper_Limit, float Lower_Limit);
void PID_Reset(PID_TypeDef *PID);
void PID_Chanege_SetPoint(PID_TypeDef *PID, float Setpoint);
float PID_Proc(PID_TypeDef *PID, float FeedBack);

#endif
