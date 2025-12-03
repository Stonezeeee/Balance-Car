#include "stm32f10x.h"
#include "PID_Core.h"

//Kp Ki Kd 间隔时间，输入单位ms
void PID_Init(PID_TypeDef *PID, float Kp, float Ki, float Kd, uint16_t deltaT)
{
    PID->Kp = Kp;
    PID->Ki = Ki;
    PID->Kd = Kd;
    PID->deltaT = deltaT*1e-3;//单位秒
    PID->SetPoint = 0;
    
    PID->Err_Last = 0;
    PID->Err_Int = 0;
}

void PID_Limit_Init(PID_TypeDef *PID, float Upper_Limit, float Lower_Limit)
{
    PID->Upper_Limit = Upper_Limit;
    PID->Lower_Limit = Lower_Limit;
}

void PID_Reset(PID_TypeDef *PID)
{
    PID->Err_Int = 0;
    PID->Err_Last = 0;
}

void PID_Chanege_SetPoint(PID_TypeDef *PID, float Setpoint)
{
    PID->SetPoint = Setpoint;
}

float PID_Proc(PID_TypeDef *PID, float FeedBack)
{
    float Err = PID->SetPoint - FeedBack;

    float Err_Dev = (Err - PID->Err_Last) / PID->deltaT;
    float Err_Int = PID->Err_Int + (Err + PID->Err_Last) * PID->deltaT * 0.5;

    float COp = PID->Kp * Err;
    float COi = PID->Ki * Err_Int;
    float COd = PID->Kd * Err_Dev;
    float CO = COp + COi + COd;

    //数据更新
    PID->Err_Last = Err;
    PID->Err_Int = Err_Int;

    //积分限幅
    if(COi > PID->Upper_Limit) PID->Err_Int = PID->Upper_Limit / PID->Ki;
    if(COi < PID->Lower_Limit) PID->Err_Int = PID->Lower_Limit / PID->Ki;
    //输出限幅
    if(CO > PID->Upper_Limit) CO = PID->Upper_Limit;
    if(CO < PID->Lower_Limit) CO = PID->Lower_Limit;

    return CO;
}
